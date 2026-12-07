"""Registered outer hull of the current small blue-cap bottle, in the base frame."""
from pathlib import Path
import hashlib
import json
import cv2
import numpy as np
import yaml
from dataclasses import replace
from rebot_line_robot.perception.observe import WristObserver,read_config
from .depth_clearance import DepthClearance,points_in_base,fit_table
from .support_surface import principal_cylinder_mask
from .scene_shape import load_scene_shape


def measure_cap(sample, mask):
    """Measure one registered opaque cap without changing survey quality gates."""
    frame = sample.frame
    hsv = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2HSV)
    blue = mask & (hsv[:,:,0]>=95) & (hsv[:,:,0]<=130) & (hsv[:,:,1]>=100)
    vv, uu = np.nonzero(blue & np.isfinite(frame.depth_m) & (frame.depth_m>.07) & (frame.depth_m<.65))
    zz = frame.depth_m[vv,uu]; K = frame.intrinsics
    pc = np.c_[(uu-K[0,2])*zz/K[0,0], (vv-K[1,2])*zz/K[1,1], zz]
    T = sample.base_from_optical
    world = pc@T[:3,:3].T+T[:3,3]
    if len(world)<120:
        raise ValueError('insufficient opaque cap depth')
    top = world[world[:,2]>=np.percentile(world[:,2],80)-.008]
    from ...perception.blue_cap import find_blue_cap
    # Localize with the robust upper-cluster median, then use the same unique
    # 3 mm depth-connected cap surface as grasp/release verification. Isolated
    # edge speckles must not choose the survey's height percentile.
    center, quality, face = find_blue_cap(sample, np.median(top,axis=0), mask=mask, return_face=True)
    return center, {**quality, 'opaque_depth_points':len(world)}, face


def measure(directory, config, camera, arm, wrc, *, live):
    from .shape_survey import resolve_config
    O, CFG, WRC = directory, config, wrc
    values = read_config(config)
    source = 'live_d405' if live else 'rgbd_replay'
    views = []
    detector = None
    for letter in 'abcd':
        name = 'view-' + letter
        ob = WristObserver(config, replay=directory/(letter+'.npz'), camera_profile=camera, arm_profile=arm)
        if detector is not None:
            ob.detector = detector
        sample = ob.capture_replay()
        detector = ob.detector
        from ...perception.destination_search import detect_with_target_search
        detections, _ = detect_with_target_search(detector, sample.frame.bgr, values, 'water bottle')
        obj, = [d for d in detections if d.label == 'water bottle']
        mask, _ = principal_cylinder_mask(obj.mask)
        if mask is None or sample.base_from_optical is None:
            raise ValueError('missing registered silhouette '+name)
        y,x = np.nonzero(mask)
        h,w = mask.shape
        if min(x.min(), y.min(), w-1-x.max(), h-1-y.max()) < 12:
            raise ValueError('clipped bottle silhouette '+name)
        clearance = DepthClearance(ob,sample,tuple(d.mask for d in detections),wrc,values['scene_clearance'])
        fingers = cv2.dilate(clearance.finger_depth_mask.astype('uint8'),np.ones((11,11),'uint8')).astype(bool)
        # Only foreground components touching the silhouette can occlude a
        # connected bottle. A detached gripper across visible background
        # cannot hide a continuation of that bottle.
        _, components = cv2.connectedComponents(fingers.astype('uint8'))
        contact = np.unique(components[cv2.dilate(mask.astype('uint8'),np.ones((3,3),'uint8')).astype(bool)])
        fingers = np.isin(components,contact[contact!=0])
        excluded = cv2.dilate(mask.astype('uint8'),np.ones((31,31),'uint8')).astype(bool)
        depth=sample.frame.depth_m
        allowed=np.isfinite(depth)&(depth>=.22)&(depth<=.65)&~excluded
        sift=cv2.SIFT_create(nfeatures=3000, contrastThreshold=.005)
        kp,desc=sift.detectAndCompute(sample.frame.bgr,allowed.astype('uint8')*255)
        views.append(dict(name=name,s=sample,ds=detections,ob=ob,mask=mask,carving_mask=mask|fingers,
                          T=sample.base_from_optical.copy(),kp=kp,desc=desc,clearance=clearance,
                          registration={'source':'nominal_urdf_reference','reprojection_p95_px':0.}))
    ref = views[0]
    registrations = []
    for index, view in enumerate(views[1:], 1):
        ref = views[0] if view['name'] == 'view-d' else views[index - 1]
        matches = cv2.BFMatcher(cv2.NORM_L2).knnMatch(ref['desc'], view['desc'], k=2)
        matches = [m for m, n in matches if m.distance < 0.72 * n.distance]
        src = np.array([ref['kp'][m.queryIdx].pt for m in matches])
        dst = np.array([view['kp'][m.trainIdx].pt for m in matches])
        uv = np.rint(src).astype(int)
        z = ref['s'].frame.depth_m[uv[:, 1], uv[:, 0]]
        K = ref['s'].frame.intrinsics
        cam = np.c_[(src[:, 0] - K[0, 2]) * z / K[0, 0], (src[:, 1] - K[1, 2]) * z / K[1, 1], z]
        T = ref['T']
        xyz = cam @ T[:3, :3].T + T[:3, 3]
        base_to = np.linalg.inv(view['T'])
        p = xyz @ base_to[:3, :3].T + base_to[:3, 3]
        uv0 = p @ K.T
        uv0 = uv0[:, :2] / uv0[:, 2, None]
        valid = np.linalg.norm(uv0 - dst, axis=1) < 35
        xyz, dst = (xyz[valid].astype('float64'), dst[valid].astype('float64'))
        solutions = []
        for method in (cv2.SOLVEPNP_ITERATIVE, cv2.SOLVEPNP_AP3P, cv2.SOLVEPNP_EPNP):
            rv, _ = cv2.Rodrigues(base_to[:3,:3])
            tv = base_to[:3,3].copy()
            ok, rv, tv, inliers = cv2.solvePnPRansac(
                xyz, dst, K, None, rv, tv, useExtrinsicGuess=True, iterationsCount=1500,
                reprojectionError=2.5, confidence=.999, flags=method)
            if not ok or inliers is None or len(inliers) < 20:
                continue
            idx = inliers.ravel()
            rv, tv = cv2.solvePnPRefineLM(xyz[idx], dst[idx], K, None, rv, tv)
            rot, _ = cv2.Rodrigues(rv)
            optical_from_base = np.eye(4)
            optical_from_base[:3,:3], optical_from_base[:3,3] = rot,tv.ravel()
            new = np.linalg.inv(optical_from_base)
            pred,_ = cv2.projectPoints(xyz[idx], rv,tv,K,None)
            errors = np.linalg.norm(pred.reshape(-1,2)-dst[idx],axis=1)
            translation=np.linalg.norm(new[:3,3]-view['T'][:3,3])
            angle=np.rad2deg(np.arccos(np.clip((np.trace(new[:3,:3].T@view['T'][:3,:3])-1)/2,-1,1)))
            if translation <= .020 and angle <= 3 and np.percentile(errors,95)<=2.5:
                solutions.append((len(idx),new,idx,errors,translation,angle))
        if not solutions:
            raise ValueError("unreliable registration at "+view['name'])
        _,new,idx,errors,translation,angle=max(solutions,key=lambda solution:solution[0])
        view['T'] = new
        view['registration'] = {'parent': ref['name'], 'source': 'opaque_scene_depth_SIFT_PnP', 'inliers': len(idx), 'reprojection_p95_px': float(np.percentile(errors, 95)), 'nominal_translation_delta_m': float(translation), 'nominal_rotation_delta_deg': float(angle)}
        registrations.append(view['registration'])
        print(view['name'], view['registration'], flush=True)
    ref = views[0]
    cap_reports = []
    (O / 'registrations.json').write_text(json.dumps([v['registration'] for v in views], indent=2))
    for view in views:
        registered = replace(view['s'], base_from_optical=view['T'])
        center, quality, face = measure_cap(registered, view['mask'])
        upper = float(np.percentile(face[:,2],99))
        diagnostic = {**quality, 'view':view['name'], 'cap_face_points':len(face),
                      'minimum_face_points':120, 'upper_z_m':upper,
                      'source':'live_capture_reprocessed' if live else 'rgbd_replay'}
        (O / (view['name']+'-cap-quality.json')).write_text(json.dumps(diagnostic, indent=2))
        cap_reports.append(dict(view=view['name'],center=center.tolist(),upper_z=upper,n=len(face)))
    print('CAPS', json.dumps(cap_reports), flush=True)
    np.savez_compressed(O / 'reconstruction-input.npz', poses=np.stack([v['T'] for v in views]), masks=np.stack([v['mask'] for v in views]), K=views[0]['s'].frame.intrinsics, pose_error_px=np.array([v['registration']['reprojection_p95_px'] for v in views]))
    (O / 'registrations.json').write_text(json.dumps([v['registration'] for v in views], indent=2))
    s = ref['s']
    ob = ref['ob']
    ds = ref['ds']
    obj = next((d for d in ds if d.label == 'water bottle'))
    c = ref['clearance']
    p = points_in_base(c.sample, obj.mask, ob.limits)
    upper = float(np.percentile(p[:, 2], 95))
    top = p[p[:, 2] >= upper - 0.012]
    center = np.median(top[:, :2], axis=0)
    table = fit_table(c.background, center, c.nominal_z, c.margin)
    if table is None:
        raise ValueError('reference-view table unavailable for shape reconstruction')
    bottom = float(table.height(center))
    voxel = 0.002
    lo = np.r_[center - 0.1, bottom - 0.012]
    hi = np.r_[center + 0.1, max((v['upper_z'] for v in cap_reports)) + 0.01]
    axes = [np.arange(a + voxel / 2, b, voxel) for a, b in zip(lo, hi)]
    grid = np.stack(np.meshgrid(*axes, indexing='ij'), axis=-1).reshape(-1, 3)
    occupied = np.ones(len(grid), bool)
    for view in views:
        T = view['T']
        pc = (grid - T[:3, 3]) @ T[:3, :3]
        K = view['s'].frame.intrinsics
        uv = pc @ K.T
        uv = np.rint(uv[:, :2] / uv[:, 2, None]).astype(int)
        h, w = view['mask'].shape
        inside = (pc[:, 2] > 0.07) & (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h)
        outside = cv2.distanceTransform((~view['carving_mask']).astype('uint8'), cv2.DIST_L2, 5)
        gap = np.full(len(grid), 1000000.0)
        gap[inside] = outside[uv[inside, 1], uv[inside, 0]]
        pixel_allowance = 3.0 + view['registration']['reprojection_p95_px'] + (registrations[0]['reprojection_p95_px'] if view['name'] == 'view-c' else 0.0) + np.sqrt(3) * voxel / 2 * max(K[0, 0], K[1, 1]) / pc[:, 2]
        occupied &= inside & (gap <= pixel_allowance)
    p = grid[occupied]
    if not len(p) > 1000:
        raise ValueError('empty or small visual hull')
    mn, mx = (p.min(0) - voxel / 2, p.max(0) + voxel / 2)
    print('ROI_BOUND', lo.tolist(), hi.tolist(), 'HULL', mn.tolist(), mx.tolist(), flush=True)
    if not (np.all(mn[:2] > lo[:2] + voxel) and np.all(mx[:2] < hi[:2] - voxel)):
        raise ValueError('unbounded hull at ROI boundary')
    p = p[p[:, 2] >= table.height(p[:, :2]) - table.reserve_m]
    center_xy = (p[:, :2].min(0) + p[:, :2].max(0)) / 2
    radius = float(np.linalg.norm(p[:, :2] - center_xy, axis=1).max() + np.sqrt(2) * voxel / 2 + 0.003)
    report = {'status': 'reconstructed_for_review', 'kind': 'multi_view_silhouette_outer_hull', 'voxel_m': voxel, 'point_count': len(p), 'bounds_m': [mn.tolist(), mx.tolist()], 'center_xy_m': center_xy.tolist(), 'enclosing_radius_with_margin_m': radius, 'lateral_margin_m': 0.003, 'table_coefficients': table.coefficients.tolist(), 'table_center_xy': table.center_xy.tolist(), 'table_reserve_m': table.reserve_m, 'views': [{'name': v['name'], 'source': source, 'frame_t_s': v['s'].frame.frame_t_s, 'base_from_optical': v['T'].tolist(), 'registration': v['registration']} for v in views]}
    np.savez_compressed(O / 'visual-hull.npz', points=p, voxel_m=voxel)
    (O / 'shape-review.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report), flush=True)
    clouds = []
    for view in views:
        sample = view['s']
        original = sample.base_from_optical
        camera_points = (view['clearance'].background - original[:3, 3]) @ original[:3, :3]
        clouds.append(camera_points @ view['T'][:3, :3].T + view['T'][:3, 3])
    centers = np.asarray([r['center'] for r in cap_reports])
    difference = max((np.linalg.norm(a - b) for a in centers for b in centers))
    if not np.isfinite(difference) or difference > 0.006:
        raise ValueError(f'cross-view cap discrepancy {difference:.5f} m')
    table = fit_table(np.vstack(clouds), np.median(centers[:, :2], axis=0), c.nominal_z, c.margin)
    if table is None:
        raise ValueError('fused table unavailable')
    p = p[p[:, 2] >= table.height(p[:, :2]) - table.reserve_m]
    metadata = {'version': 1, 'kind': 'registered_silhouette_outer_hull', 'target': 'water bottle', 'scope': 'unchanged_current_scene_only', 'voxel_m': voxel, 'lateral_margin_m': 0.003, 'reference_lid_center_m': np.median(centers, axis=0).tolist(), 'opaque_cap_upper_z_m': float(mx[2] + 0.001), 'cap_center_max_difference_m': float(difference), 'table': {'center_xy': table.center_xy.tolist(), 'coefficients': table.coefficients.tolist(), 'reserve_m': table.reserve_m}, 'views': report['views'], 'source_recordings': {f.name: hashlib.sha256(f.read_bytes()).hexdigest() for f in (O / (letter + '.npz') for letter in 'abcd')}}
    file = O / 'shape.npz'
    np.savez_compressed(file, points=p, metadata=json.dumps(metadata))
    values = resolve_config(config)
    declaration = values.get('scene_shape', {})
    values['scene_shape'] = {'file': str(file.resolve()), 'sha256': hashlib.sha256(file.read_bytes()).hexdigest()}
    from .scene_shape import KNOWN_WATER_SCOPE
    if declaration.get('scope') == KNOWN_WATER_SCOPE and declaration.get('axisymmetric') is True:
        values['scene_shape'].update(scope=KNOWN_WATER_SCOPE, axisymmetric=True)
    values.pop('shape_survey', None)
    load_scene_shape(values, O / 'measured.yaml', 'water bottle', live=live)
    (O / 'measured.yaml').write_text(yaml.safe_dump(values, sort_keys=False))
