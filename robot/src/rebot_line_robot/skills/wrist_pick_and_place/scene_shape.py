"""Validate fresh vision against a scene survey or a measured bottle profile.

Silhouettes provide the outer body; fresh RGB-D still supplies the lid and
support. A survey never authorizes movement without fresh-frame validation.
"""
from pathlib import Path
import hashlib,json,time
import cv2
import numpy as np


KNOWN_WATER_SCOPE = "known_blue_cap_water_360"
RADIAL_SIDES = 32


def load_scene_shape(values, config_path, target=None, *, live=False):
    settings=values.get('scene_shape')
    if settings is None:return None
    if values.get('placement',{}).get('mode')!='on_top':raise ValueError('scene_shape requires on_top placement')
    path=(Path(config_path).resolve().parent/settings['file']).resolve()
    if hashlib.sha256(path.read_bytes()).hexdigest()!=settings['sha256']:raise ValueError('scene shape file hash changed')
    with np.load(path,allow_pickle=False) as data:
        points=data['points'].copy();meta=json.loads(data['metadata'].item())
    if meta.get('version')!=1 or meta.get('kind')!='registered_silhouette_outer_hull':raise ValueError('unsupported scene shape')
    if target is not None and target!=meta['target']:raise ValueError('scene shape belongs to a different target')
    if (points.ndim!=2 or points.shape[1]!=3 or not 1000<=len(points)<=500000 or
            not np.isfinite(points).all() or not .0005<=meta['voxel_m']<=.003 or
            meta['lateral_margin_m']<values['scene_clearance']['depth_margin_m']):
        raise ValueError('invalid conservative scene shape bounds')
    views=meta['views']
    if len(views)<3 or meta['cap_center_max_difference_m']>.006:raise ValueError('scene shape calibration quality unavailable')
    origins=np.array([np.array(v['base_from_optical'])[:3,3] for v in views])
    if max(np.linalg.norm(a-b) for a in origins for b in origins)<.12:raise ValueError('insufficient survey baseline')
    for v in views[1:]:
        q=v['registration']
        if q['inliers']<20 or q['reprojection_p95_px']>2.5:raise ValueError('unreliable survey registration')
    scope = settings.get("scope", "unchanged_current_scene_only")
    if scope not in {"unchanged_current_scene_only", KNOWN_WATER_SCOPE}:
        raise ValueError("unsupported scene shape scope")
    meta = {**meta, "scope": scope}
    if scope == KNOWN_WATER_SCOPE:
        if meta["target"] != "water bottle" or any(v.get("source") != "live_d405" for v in views):
            raise ValueError("known bottle profile requires a live four-view water bottle measurement")
        if settings.get("axisymmetric") is not True:
            raise ValueError("known bottle profile requires an explicitly axisymmetric bottle")
    elif live:
        if any(view.get("source") == "rgbd_replay" for view in views):
            raise ValueError("offline replay shape cannot be used for motion")
        age=time.monotonic()-max(v['frame_t_s'] for v in views)
        if not 0<=age<=3600:raise ValueError('scene shape survey expired or clock changed')
    return points,meta,settings['sha256']


def expanded_polygon(points, voxel_m, margin):
    polygon=cv2.convexHull(np.asarray(points,dtype=np.float32)).reshape(-1,2)
    angles=np.arange(32)*2*np.pi/32
    ring=margin/np.cos(np.pi/32)*np.c_[np.cos(angles),np.sin(angles)]
    padding=np.vstack([ring+[x,y] for x in [-voxel_m/2,voxel_m/2] for y in [-voxel_m/2,voxel_m/2]])
    return cv2.convexHull((polygon[:,None,:]+padding).reshape(-1,2).astype('float32')).reshape(-1,2)


def common_bottle_height(current_m, current_reserve_m, reference_m, reference_reserve_m):
    """Intersect the height bounds from the fresh and archived table fits."""
    if (not np.isfinite([current_m, current_reserve_m, reference_m, reference_reserve_m]).all()
            or min(current_reserve_m, reference_reserve_m) < 0):
        raise ValueError("invalid cap-to-table height bounds")
    lower = max(current_m - current_reserve_m, reference_m - reference_reserve_m)
    upper = min(current_m + current_reserve_m, reference_m + reference_reserve_m)
    if lower > upper:
        raise ValueError(
            f"cap-to-table height {current_m:.3f} ± {current_reserve_m:.3f} m "
            f"disagrees with the profile {reference_m:.3f} ± {reference_reserve_m:.3f} m"
        )
    return lower, upper


def match_scene_shape(shape, sample, detection, lid_center, *, live, table=None):
    points,meta,digest=shape
    known = meta.get("scope") == KNOWN_WATER_SCOPE
    if live and not known:
        age=time.monotonic()-max(v['frame_t_s'] for v in meta['views'])
        if not 0<=age<=3600:raise ValueError('scene shape survey expired')
    delta=np.asarray(lid_center)-meta['reference_lid_center_m']
    historical_table = meta["table"]
    reference = np.asarray(meta["reference_lid_center_m"])
    reference_height = reference[2] - (
        (reference[:2] - historical_table["center_xy"]) @ np.asarray(historical_table["coefficients"][:2])
        + historical_table["coefficients"][2]
    )
    if known:
        if table is None:
            raise ValueError("known bottle matching requires the current table plane")
        height = float(lid_center[2] - table.height(lid_center[:2]))
        height_bounds = common_bottle_height(
            height, float(table.reserve_m), float(reference_height), float(historical_table["reserve_m"])
        )
        points = radial_envelope(points, reference[:2], meta["voxel_m"]) + delta
    else:
        if np.linalg.norm(delta[:2]) > .005 or abs(delta[2]) > .008:
            raise ValueError("target lid moved relative to the shape survey")
        points = points.copy()
        points[:, :2] += delta[:2]
    projection_points = points
    if known:
        # The opaque cap and table constrain the visible height. The
        # silhouette hull includes unresolved volume above and below them.
        # Keep the full volume in the collision and landing checks.
        projection_points = points.copy()
        cap_padding = (meta["cap_center_max_difference_m"] + meta["lateral_margin_m"] + meta["voxel_m"])
        projection_points[:, 2] = np.clip(
            projection_points[:, 2],
            table.height(projection_points[:, :2]) - table.reserve_m,
            lid_center[2] + cap_padding,
        )
    T = sample.base_from_optical
    pc = (projection_points - T[:3, 3]) @ T[:3, :3]
    uv = pc @ sample.frame.intrinsics.T
    if np.any(pc[:,2]<=.07):raise ValueError('shape behind or too close to the camera')
    uv=uv[:,:2]/uv[:,2,None];h,w=detection.mask.shape
    if np.any(uv.min(0)<1) or np.any(uv.max(0)>[w-2,h-2]):raise ValueError('shape projection clipped')
    canvas = np.zeros((h, w), np.uint8)
    if known:
        # Project each adjacent pair of circular slices. A global convex hull
        # would fill empty space around the shoulder and the neck.
        rings = uv.reshape(-1, RADIAL_SIDES, 2)
        for first, second in zip(rings[:-1], rings[1:]):
            projected = cv2.convexHull(np.vstack((first, second)).astype(np.float32))
            cv2.fillConvexPoly(canvas, np.rint(projected).astype(np.int32), 1)
    else:
        cv2.fillConvexPoly(canvas, cv2.convexHull(uv.astype(np.float32)).astype(np.int32), 1)
    match_mask = cv2.dilate(canvas, np.ones((5, 5), np.uint8)).astype(bool)
    covered_mask = match_mask
    if known:
        focal_length = max(sample.frame.intrinsics[0, 0], sample.frame.intrinsics[1, 1])
        # Include the already measured cross-view spread when measuring how
        # much of the current silhouette this projection covers.
        padding_px = int(np.ceil(focal_length * meta["cap_center_max_difference_m"] / pc[:, 2].min()))
        covered_mask = cv2.dilate(canvas, cv2.getStructuringElement(
            cv2.MORPH_ELLIPSE, (2 * padding_px + 5, 2 * padding_px + 5))).astype(bool)
    coverage = float((covered_mask & detection.mask).sum() / detection.mask.sum())
    iou = float((match_mask & detection.mask).sum() / (match_mask | detection.mask).sum())
    if coverage<.98 or iou<.65:raise ValueError(f'fresh silhouette differs from survey: coverage={coverage:.3f}, IoU={iou:.3f}')
    lateral_margin = meta["lateral_margin_m"]
    if known:
        # The original voxel padding was square in the survey frame. Cover
        # its farthest corner at every rotation around the axis.
        lateral_margin += meta["voxel_m"] * (np.sqrt(2) - 1) / 2
    footprint = expanded_polygon(points[:, :2], meta["voxel_m"], lateral_margin)
    if known:
        floor = table.height(footprint)
        reserve = max(table.reserve_m, historical_table["reserve_m"])
    else:
        coeff=np.asarray(historical_table['coefficients']);origin=np.asarray(historical_table['center_xy'])
        floor=footprint@coeff[:2]-origin@coeff[:2]+coeff[2]
        reserve = historical_table["reserve_m"]
    low = np.r_[footprint.min(0), floor.min() - reserve]
    high = np.r_[footprint.max(0), meta["opaque_cap_upper_z_m"] + (delta[2] if known else 0)]
    if known:
        # The cap and the matched height interval bound the upright bottle
        # itself. Ignore unobserved silhouette volume above the opaque cap
        # and below the lowest base consistent with both height estimates.
        cap_reserve = meta["cap_center_max_difference_m"]
        low[2] = max(low[2], lid_center[2] - height_bounds[1] - cap_reserve)
        high[2] = min(high[2], lid_center[2] + cap_padding)
        points = points[(points[:, 2] >= low[2] - meta["voxel_m"])
                        & (points[:, 2] <= high[2] + meta["voxel_m"])]
    center=(low[:2]+high[:2])/2;radius=float(np.linalg.norm(footprint-center,axis=1).max())
    report={'kind':'registered_silhouette_outer_hull','sha256':digest,'survey_views':len(meta['views']),
            'fresh_mask_coverage':coverage,'fresh_mask_iou':iou,'lid_translation_m':delta.tolist(),
            'center_base_xy_m':center.tolist(),'radius_m':radius,'lateral_margin_m':lateral_margin,
            'footprint_base_xy_m':footprint.tolist(),'bottom_height_uncertainty_m':2*reserve,
            'scope':meta['scope'], 'cap_to_table_height_m':float(reference_height),
            'cap_position_reserve_m':float(meta['cap_center_max_difference_m'])}
    if known:
        report["axisymmetric"] = True
        report["cap_to_table_height_m"] = float(np.mean(height_bounds))
        report["cap_height_bounds_m"] = list(height_bounds)
        report["cap_height_observations"] = {
            "live_m": height,
            "live_table_reserve_m": float(table.reserve_m),
            "profile_m": float(reference_height),
            "profile_table_reserve_m": float(historical_table["reserve_m"]),
        }
    return points,low,high,footprint,report


def radial_envelope(points, center_xy, voxel_m):
    """Bound a centered, axisymmetric cross section from the survey hull.

    Each supporting edge bounds a complete circular cross section. The
    closest edge is therefore the tightest upper bound on its radius. Height
    bins preserve all surveyed points at that level. Sparse bins use their
    full observed radius.
    """
    angles = np.arange(RADIAL_SIDES) * (2 * np.pi / RADIAL_SIDES)
    circumscribed_ring = np.c_[np.cos(angles), np.sin(angles)] / np.cos(np.pi / RADIAL_SIDES)
    relative_radius = np.linalg.norm(points[:, :2] - center_xy, axis=1)
    heights = points[:, 2]
    bands = np.floor((heights - heights.min()) / voxel_m).astype(int)
    layers = []
    for band in np.unique(bands):
        mask = bands == band
        xy = points[mask, :2] - center_xy
        hull = cv2.convexHull(xy.astype(np.float32)).reshape(-1, 2)
        radius = float(relative_radius[mask].max())
        if len(hull) >= 3:
            edge_distance = cv2.pointPolygonTest(hull, (0., 0.), True)
            if edge_distance > 0:
                radius = edge_distance
        outer = center_xy + circumscribed_ring * radius
        layer_heights = heights[mask]
        for height in (layer_heights.min(), layer_heights.max()):
            layers.append(np.c_[outer, np.full(len(outer), height)])
    return np.concatenate(layers)


def convex_layers(points, low, high, voxel, margin, height_margin):
    edges=np.linspace(low[2],high[2],int(np.ceil((high[2]-low[2])/.010))+1)
    full=expanded_polygon(points[:,:2],voxel,margin);layers=[]
    for z0,z1 in zip(edges[:-1],edges[1:]):
        p=points[(points[:,2]>=z0-height_margin)&(points[:,2]<=z1+height_margin)]
        poly=expanded_polygon(p[:,:2],voxel,margin) if len(p)>=30 else full
        layers.append({'z_min':float(z0),'z_max':float(z1),'polygon':poly})
    return layers


def transform_layers(layers, grasp, release, low_shift, high_shift):
    rotation=release[:3,:3]@grasp[:3,:3].T
    if not np.allclose(rotation[2],[0,0,1],atol=1e-6):raise ValueError('shape transfer must preserve upright attitude')
    translation=release[:3,3]-rotation@grasp[:3,3]
    return [{'z_min':p['z_min']+low_shift,'z_max':p['z_max']+high_shift,
             'polygon':p['polygon']@rotation[:2,:2].T+translation[:2]} for p in layers]


def convex_layer_gap(part_lo,part_hi,layers):
    """Conservative separating-axis lower bound, including every layer."""
    minimum=float('inf')
    for layer in layers:
        vertical=np.maximum(layer['z_min']-part_hi[:,2],part_lo[:,2]-layer['z_max'])
        # Avoid projecting remote parts; their vertical separation already proves safety.
        near=vertical<.003
        minimum=min(minimum,float(vertical[~near].min()) if (~near).any() else float('inf'))
        if not near.any():continue
        poly=layer['polygon'];edges=np.roll(poly,-1,axis=0)-poly
        axes=np.vstack((np.eye(2),np.c_[-edges[:,1],edges[:,0]]));norm=np.linalg.norm(axes,axis=1);axes=axes[norm>1e-9]/norm[norm>1e-9,None]
        projected=poly@axes.T;positive=np.maximum(axes,0);negative=np.minimum(axes,0)
        lo=part_lo[near,:2]@positive.T+part_hi[near,:2]@negative.T
        hi=part_hi[near,:2]@positive.T+part_lo[near,:2]@negative.T
        xy=np.maximum(projected.min(0)-hi,lo-projected.max(0)).max(1)
        minimum=min(minimum,float(np.maximum(xy,vertical[near]).min()))
    return minimum


def oriented_convex_layer_gap(parts, layers, *, pad_m=0., required_gap_m=.003):
    """Certify separation of rotated finger boxes from every bottle prism.

    Unit-axis projection gaps are lower bounds on Euclidean distance. Box
    face normals, prism face normals and edge cross products avoid the empty
    corners introduced by an axis-aligned box. Subtract the motion radius
    from each certificate to cover the entire swept uncertainty ball.
    """
    parts = np.asarray(parts, dtype=float)
    if (parts.ndim != 3 or parts.shape[1:] != (8, 3) or not len(parts)
            or not np.isfinite(parts).all() or not layers
            or not np.isfinite([pad_m, required_gap_m]).all()
            or pad_m < 0 or required_gap_m <= 0):
        raise ValueError('invalid oriented finger/layer clearance bounds')
    lo, hi = parts.min(axis=1), parts.max(axis=1)
    minimum = float('inf')
    for layer in layers:
        poly = np.asarray(layer['polygon'], dtype=float)
        z0, z1 = float(layer['z_min']), float(layer['z_max'])
        if (poly.ndim != 2 or poly.shape[1] != 2 or len(poly) < 3
                or not np.isfinite(poly).all() or not np.isfinite([z0,z1]).all() or z0 > z1):
            raise ValueError('invalid convex bottle prism')
        # Remote AABBs already give a sufficient certificate. Refine only
        # nearby pairs; the threshold chooses work, never grants clearance.
        prism_lo, prism_hi = np.r_[poly.min(0), z0], np.r_[poly.max(0), z1]
        coarse = np.maximum(prism_lo-hi, lo-prism_hi).max(axis=1)-pad_m
        remote = coarse >= required_gap_m
        if remote.any():
            minimum = min(minimum, float(coarse[remote].min()))
        if remote.all():
            continue
        xy_edges = np.roll(poly,-1,axis=0)-poly
        prism_edges = np.vstack((np.c_[xy_edges,np.zeros(len(poly))], [0.,0.,1.]))
        prism_normals = np.vstack((np.c_[-xy_edges[:,1],xy_edges[:,0],np.zeros(len(poly))],
                                   [0.,0.,1.]))
        for box in parts[~remote]:
            # _corners product order is preserved by rigid transforms.
            edges = box[[4,2,1]]-box[0]
            faces = np.cross(edges[[1,2,0]], edges[[2,0,1]])
            axes = np.vstack((np.eye(3), faces, prism_normals,
                np.cross(edges[:,None,:],prism_edges[None,:,:]).reshape(-1,3)))
            norms = np.linalg.norm(axes,axis=1)
            axes = axes[norms>1e-12]/norms[norms>1e-12,None]
            finger = box@axes.T
            planar = poly@axes[:,:2].T
            lower_z, upper_z = z0*axes[:,2], z1*axes[:,2]
            bottom = planar.min(0)+np.minimum(lower_z,upper_z)
            top = planar.max(0)+np.maximum(lower_z,upper_z)
            gaps = np.maximum(bottom-finger.max(0), finger.min(0)-top)
            minimum = min(minimum, float(gaps.max())-pad_m-1e-10)
    return minimum
