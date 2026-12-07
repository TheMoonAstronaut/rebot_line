"""Fixed-base trial: top RGB tabletop XY and an independently measured table Z.

No depth value from the top camera determines the release position. The RGB
empty-sheet check is reported separately from the wrist depth collision checks.
"""

import json
import time
from pathlib import Path

import cv2
import numpy as np

from ...perception.observe import read_config
from ...perception.rgbd import load_replay, save_frame
from ...perception.yolo import YoloConfig, YoloDetector
from ...perception.destination_search import detect_with_destination_search
from .support_surface import SupportTop


def project_destination(frame, detections, region, registration, table_z, settings, *, board_corners):
    if (registration.get('purpose') != 'supervised_fixed_base_trial'
            or registration.get('slide_stationary') is not True
            or registration.get('coordinate_frame') != 'base_link'):
        raise ValueError('top placement requires an explicit fixed-base trial registration')
    measured_z = registration.get('table_z_m')
    if (not isinstance(measured_z, (int, float)) or not np.isfinite(measured_z)
            or not np.isfinite(table_z) or abs(table_z - measured_z) > 1e-6):
        raise ValueError('placement height differs from the registered physical table height')
    if (frame.camera_model != registration['camera_model'] or frame.serial != registration['serial']
            or frame.optical_frame != registration['optical_frame']
            or list(frame.bgr.shape[1::-1]) != registration['image_wh']
            or not np.allclose(frame.intrinsics, registration['K'], atol=1e-5)):
        raise ValueError('top destination camera identity/grid mismatch')
    H = np.asarray(registration['H_base_xy_m_from_top_pixel'], dtype=float)
    reference = np.asarray(registration['reference_board_uv'], dtype=float)
    corners = np.asarray(board_corners, dtype=float)
    if (H.shape != (3, 3) or not np.isfinite(H).all() or abs(np.linalg.det(H)) < 1e-12
            or corners.shape != (24, 2) or reference.shape != (24, 2)
            or not np.isfinite(corners).all() or not np.isfinite(reference).all()):
        raise ValueError('invalid top registration or incomplete six-marker board')
    shift = float(np.linalg.norm(corners - reference, axis=1).max())
    if shift > 2.:
        raise ValueError(f'top reference board moved: {shift:.3f} px')
    h, w = frame.depth_m.shape
    bounds = np.asarray(region['roi_normalized_xyxy']) * [w, h, w, h]
    eligible = []
    for d in detections:
        if d.label != region['label']:
            continue
        v, u = np.nonzero(d.mask)
        if len(u) and np.mean((u >= bounds[0]) & (u <= bounds[2]) &
                             (v >= bounds[1]) & (v <= bounds[3])) >= region['minimum_mask_fraction_inside']:
            eligible.append(d)
    if len(eligible) != 1:
        raise ValueError(f'top destination must be unique; found {len(eligible)}')
    d, = eligible
    if d.mask.shape != (h, w) or d.mask[0].any() or d.mask[-1].any() or d.mask[:, 0].any() or d.mask[:, -1].any():
        raise ValueError('top white sheet is clipped by the frame')
    # Reserve ten original top-camera pixels at each detected edge. This
    # excludes uncertain segmentation/antialiasing without relaxing occupancy.
    mask = cv2.erode(d.mask.astype(np.uint8), np.ones((21, 21), np.uint8))
    v, u = np.nonzero(mask)
    if len(u) < 120:
        raise ValueError('top white sheet has insufficient interior')
    hull = cv2.convexHull(np.c_[u, v].astype(np.float32)).reshape(-1, 2)
    filled = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(filled, np.rint(hull).astype(np.int32), 1)
    reference_color = np.median(frame.bgr[filled > 0], axis=0)
    if reference_color.min() < 60 or reference_color.max() < 140:
        raise ValueError('top blank sheet is too dark for an RGB emptiness check')
    # Cancel a uniform lighting/white-balance cast using the sheet's median.
    # Local cables and colored intrusions still differ from this reference.
    balanced = np.clip(frame.bgr.astype(float) / reference_color * 200, 0, 255).astype(np.uint8)
    hsv = cv2.cvtColor(balanced, cv2.COLOR_BGR2HSV)
    nonwhite = (filled > 0) & ((hsv[:, :, 1] > 45) | (hsv[:, :, 2] < 140))
    # A cable/object crossing the sheet must not be filled over by its hull.
    if np.count_nonzero(nonwhite) >= 12:
        raise ValueError(f'top sheet has {np.count_nonzero(nonwhite)} nonwhite/occluded interior pixels')
    for other in detections:
        if other is not d and np.any(other.mask & (filled > 0)):
            raise ValueError(f'top destination overlaps detected {other.label}')
    mapped = cv2.perspectiveTransform(hull[None], H)[0].astype(np.float32)
    if (not np.isfinite(mapped).all() or np.any(np.ptp(mapped, axis=0) < settings['surface_min_span_m'])
            or cv2.contourArea(mapped) < settings['surface_min_span_m'] ** 2 or not np.isfinite(table_z)):
        raise ValueError('top tabletop destination has invalid metric extent')
    origin, _, angle = cv2.minAreaRect(mapped)
    angle = np.deg2rad(angle)
    axes = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    local = (mapped - origin) @ axes
    reserve = float(registration['table_height_reserve_m'])
    if not settings['surface_depth_margin_m'] <= reserve <= .01:
        raise ValueError('invalid independent table-height reserve')
    surface = SupportTop(mapped, np.array(origin), axes, local.min(0), local.max(0),
                         np.array([0., 0., table_z]), reserve, 0,
                         settings['surface_depth_margin_m'], use_local_plane=True)
    return surface, {'source': 'top_RGB_table_XY_and_measured_table_Z',
                     'coordinate_frame': 'base_link', 'frame_t_s': frame.frame_t_s,
                     'confidence': d.confidence, 'maximum_reference_shift_px': shift,
                     'empty_region_check': 'RGB_blank_sheet_no_detected_overlap',
                     'nonwhite_interior_pixels': int(nonwhite.sum()),
                     'RGB_sheet_reference_bgr': reference_color.tolist(),
                     'top_depth_used_for_position': False, 'depth_occupancy_evaluated': False,
                     'table_z_m': table_z, 'table_height_source': registration['table_height_source'],
                     'calibration_status': 'nominal_working_pose_supervised_trial',
                     'registration_evidence': registration['evidence']}


def board_corners(frame, registration):
    uv = np.asarray(registration['reference_board_uv'])
    lo = np.maximum(np.floor(uv.min(0)).astype(int) - 40, [0, 0])
    hi = np.minimum(np.ceil(uv.max(0)).astype(int) + 40, frame.bgr.shape[1::-1])
    gray = cv2.cvtColor(frame.bgr[lo[1]:hi[1], lo[0]:hi[0]], cv2.COLOR_BGR2GRAY)
    p = cv2.aruco.DetectorParameters()
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    p.cornerRefinementWinSize = 3
    p.adaptiveThreshWinSizeMax = 73
    detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), p)
    # Small top markers can shrink ArUco's internal refinement window to
    # roughly one original pixel. Seed at 2x, then refine on the ORIGINAL
    # gray grid with the explicit 3-pixel window used by board calibration.
    # Neither the historical reference nor the metric homography is changed.
    corners, ids, _ = detector.detectMarkers(cv2.resize(gray,None,fx=2.,fy=2.,interpolation=cv2.INTER_LINEAR))
    found = {}
    for c, i in zip([] if corners is None else corners, [] if ids is None else ids.ravel()):
        if int(i) not in range(6):
            continue
        if int(i) in found:
            raise ValueError('duplicate top reference board ID')
        native=(c.reshape(4,2)/2.).astype(np.float32)
        cv2.cornerSubPix(gray,native,(3,3),(-1,-1),
            (cv2.TERM_CRITERIA_EPS+cv2.TERM_CRITERIA_MAX_ITER,40,.001))
        found[int(i)] = native.astype(float)+lo
    if set(found) != set(range(6)):
        raise ValueError(f'top reference board incomplete: {sorted(found)}')
    return np.concatenate([found[i] for i in range(6)])


def destination_detector(config_path, setting):
    scene_path = (config_path.resolve().parent / setting['scene_config']).resolve()
    return YoloDetector(YoloConfig.load(scene_path))


def observe_top_destination(config_path, setting, placement, wrc, *, replay, save_capture=None, detector=None):
    root = config_path.resolve().parent
    registration = json.loads((root / setting['registration']).read_text())
    scene_path = (root / setting['scene_config']).resolve()
    if replay:
        if 'replay' not in setting:
            raise ValueError('offline top destination requires an explicit replay')
        frame, _ = load_replay(root / setting['replay'])
        source = 'rgbd_replay'
    else:
        if 'live_stream' in setting:
            from ...perception.top_stream import read_live_stream
            frame = read_live_stream(root / setting['live_stream'])
        else:
            from ...perception.orbbec import open_gemini305
            with open_gemini305(read_config(root / setting['camera_profile'])) as capture:
                frame = capture()
        if frame.frame_t_s is None or not 0 <= time.monotonic() - frame.frame_t_s < 5:
            raise ValueError('top destination frame expired')
        source = 'live_gemini305'
    scene = read_config(scene_path)
    if detector is None:
        detector = destination_detector(config_path, setting)
    detections, search = detect_with_destination_search(detector, frame.bgr, scene)
    if save_capture is not None:
        parent = Path(save_capture).parent
        parent.mkdir(parents=True, exist_ok=True)
        save_frame(parent / 'top-destination.npz', frame)
        cv2.imwrite(str(parent / 'top-destination.jpg'), frame.bgr)
        for index, detection in enumerate(detections):
            cv2.imwrite(str(parent / f'top-mask-{index}.png'), detection.mask.astype(np.uint8) * 255)
    surface, report = project_destination(frame, detections, scene['destination_region'], registration,
        float(read_config(wrc)['safety']['table_z']), placement, board_corners=board_corners(frame, registration))
    report.update(capture_source=source, search=search)
    if save_capture is not None:
        parent = Path(save_capture).parent
        parent.mkdir(parents=True, exist_ok=True)
        save_frame(parent / 'top-destination.npz', frame)
        cv2.imwrite(str(parent / 'top-destination.jpg'), frame.bgr)
        (parent / 'top-destination.json').write_text(json.dumps(report, indent=2) + '\n')
    return surface, report


def validate_live_top_ready(config_path, setting):
    """Fail before arm enable rather than discovering a cold/missing camera in motion."""
    if not isinstance(setting.get('live_stream'), str) or not setting['live_stream']:
        raise ValueError('live top destination requires a prewarmed live_stream before arm enable')
    from ...perception.top_stream import read_live_stream
    frame = read_live_stream(config_path.resolve().parent / setting['live_stream'])
    registration = json.loads((config_path.resolve().parent / setting['registration']).read_text())
    if frame.serial != registration['serial'] or frame.optical_frame != registration['optical_frame']:
        raise ValueError('prewarmed top stream identity mismatch')


def independently_measured_table(config_path, wrc, center_xy):
    """Explicit site measurement for entry only when local table depth is hidden."""
    setting = read_config(config_path).get('placement', {}).get('top_destination')
    if not setting:
        return None
    registration = json.loads((config_path.resolve().parent / setting['registration']).read_text())
    if (registration.get('purpose') != 'supervised_fixed_base_trial'
            or registration.get('slide_stationary') is not True
            or registration.get('coordinate_frame') != 'base_link'
            or not registration.get('table_height_source')):
        raise ValueError('independent table height lacks fixed-base site evidence')
    z = registration.get('table_z_m')
    reserve = registration.get('table_height_reserve_m')
    if (not isinstance(z, (int, float)) or not np.isfinite(z)
            or not isinstance(reserve, (int, float)) or not .003 <= reserve <= .01
            or abs(float(read_config(wrc)['safety']['table_z']) - z) > 1e-6):
        raise ValueError('independent table height must match this site safety profile')
    from .depth_clearance import TablePlane
    return TablePlane(np.asarray(center_xy), np.array([0., 0., z]), reserve, 0, 0)


def region_occupancy(inside, top_report=None):
    """Keep legacy wrist-depth checking; top trials use their explicit RGB check.

    The latter requires a known, independently measured tabletop and a visible
    blank sheet. It does not claim depth-based obstacle-height measurement.
    """
    if top_report is None:
        return {'occupied_depth_points': int(inside)}, inside < 12
    accepted = (top_report.get('source') == 'top_RGB_table_XY_and_measured_table_Z'
                and top_report.get('empty_region_check') == 'RGB_blank_sheet_no_detected_overlap'
                and top_report.get('capture_source') in {'live_gemini305', 'rgbd_replay'}
                and type(top_report.get('nonwhite_interior_pixels')) is int
                and 0 <= top_report['nonwhite_interior_pixels'] < 12)
    return {'occupancy_source': 'top_RGB_visible_blank_sheet_on_known_table',
            'occupied_depth_points': None, 'wrist_depth_above_region_points_diagnostic_only': int(inside),
            'depth_occupancy_evaluated': False}, accepted
