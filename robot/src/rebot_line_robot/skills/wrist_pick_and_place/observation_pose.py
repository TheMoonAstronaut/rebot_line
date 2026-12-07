"""Plan a checked wrist observation and its mechanical-zero return."""

from pathlib import Path

import cv2
import numpy as np

from ...geometry import fixed_transform
from ...perception.observe import LiveWristFrame, WristObserver, read_config
from ...perception.yolo import Detection
from .depth_clearance import DepthClearance, points_in_base
from .grasp_preview import estimate_box_floor_and_rim
from .pick_place_preflight import estimate_box_drop, plan_sdk_legs


def projected_visibility(points, base_from_optical, intrinsics, distance_to_mask) -> dict:
    optical = (points - base_from_optical[:3, 3]) @ base_from_optical[:3, :3]
    front = optical[:, 2] > 0
    uvz = optical[front] @ intrinsics.T
    u, v = np.rint(uvz[:, :2] / uvz[:, 2, None]).astype(int).T
    h, w = distance_to_mask.shape
    inside = (u >= 0) & (v >= 0) & (u < w) & (v < h)
    gaps = np.zeros(len(points), dtype=float)
    gaps[np.flatnonzero(front)[inside]] = distance_to_mask[v[inside], u[inside]]
    return {
        "visible_fraction": float((gaps > 0).mean()),
        "distance_p10_px": float(np.percentile(gaps, 10)),
    }


def plan_observation_pose(
    observer: WristObserver, target: str, config: Path, wrc_config: Path, *, held_q=None, save_capture=None,
    sample: LiveWristFrame | None = None, detections: list[Detection] | None = None, pitch_offset_deg=None,
) -> tuple:
    if observer.arm_profile is None:
        raise ValueError("observation pose planning requires an arm profile")
    replay = observer.replay is not None
    if sample is None:
        sample = observer.capture_replay() if replay else observer.capture_live()
    if save_capture is not None:
        observer.save_live_capture(save_capture, sample)
    result = {"source": "rgbd_replay" if replay else "live_d405", "frame_t_s": sample.frame.frame_t_s}
    if sample.joints_rad is None or sample.base_from_optical is None:
        return {**result, "status": "static_rgbd_pose_unavailable", "cause": sample.base_status}, {}
    start_q = sample.joints_rad if replay and held_q is None else held_q
    if start_q is None or np.max(np.abs(sample.joints_rad - start_q)) > 0.015:
        return {**result, "status": "live_pose_differs_from_arm_hold"}, {}
    if detections is None:
        detections = observer.detector.detect(sample.frame.bgr)
    objects = [d for d in detections if d.label.casefold() == target.strip().casefold()]
    boxes = [d for d in detections if d.label.casefold() == "box"]
    if len(objects) != 1 or len(boxes) != 1:
        return {**result, "status": "unique_target_and_box_required", "target_matches": len(objects), "box_matches": len(boxes)}, {}

    settings = read_config(config)
    scene = settings["scene_clearance"]
    fallback = settings["observation_fallback"]
    pitch_deg = float(fallback["pitch_offset_deg"] if pitch_offset_deg is None else pitch_offset_deg)
    duration = float(fallback["move_duration_s"])
    if not np.isfinite([pitch_deg, duration]).all() or pitch_deg == 0 or duration <= 0:
        raise ValueError("the backup observation requires a finite nonzero pitch and a positive duration")

    masks = (objects[0].mask, boxes[0].mask)
    clearance = DepthClearance(observer, sample, masks, wrc_config, scene)
    sample = clearance.sample
    target_points, box_points = (points_in_base(sample, mask, observer.limits) for mask in masks)
    if len(target_points) < observer.limits.minimum_pixels:
        return {**result, "status": "target_depth_unavailable"}, {}
    floor_and_rim = estimate_box_floor_and_rim(
        sample, masks[1], observer.limits, float(observer.box_place_preview_config["max_rim_height_m"]),
    )
    if floor_and_rim is None:
        return {**result, "status": "box_depth_unavailable"}, {}
    floor, rim = floor_and_rim
    drop = estimate_box_drop(
        box_points, floor[2], rim, float(settings["pick_place_preflight"]["box_rim_margin_m"]), clearance.margin,
    )
    if drop is None:
        return {**result, "status": "box_interior_depth_unavailable"}, {}

    import pinocchio as pin

    ready = clearance.pose.fk(sample.joints_rad)
    goal = ready.copy()
    goal[:3, :3] = pin.rpy.rpyToMatrix(0.0, np.deg2rad(pitch_deg), 0.0) @ ready[:3, :3]
    stages, legs = plan_sdk_legs(observer.arm_profile, wrc_config, start_q, (("backup_observation", goal, duration),))
    result.update(pitch_offset_deg=pitch_deg, stages=stages)
    if stages[-1]["status"] != "passed":
        return {**result, "status": "observation_path_rejected"}, {}
    target_position = ready.copy()
    target_position[:3, 3] = np.median(target_points, axis=0)
    check = clearance.check(legs, target_position, drop=drop)
    result["clearance"] = check
    if check["status"] != "passed":
        return {**result, "status": "observation_clearance_rejected"}, {}

    camera = read_config(observer.camera_profile)
    wrist_from_optical = fixed_transform(
        observer.camera_profile.parent / camera["wrist_urdf"], clearance.arm["wrist_frame"], camera["optical_frame"],
    )
    allowed = (~clearance.finger_depth_mask).astype(np.uint8)
    border = max(1, int(observer.grasp_preview_config["image_border_px"]))
    allowed[:border] = allowed[-border:] = 0
    allowed[:, :border] = allowed[:, -border:] = 0
    distances = cv2.distanceTransform(allowed, cv2.DIST_L2, 5)
    backup = clearance.pose.fk(legs["backup_observation"].path.points[-1]) @ wrist_from_optical
    return {
        **result, "status": "observation_pose_preview_passed",
        "projected_visibility": {
            name: {
                "recorded": projected_visibility(points, sample.base_from_optical, sample.frame.intrinsics, distances),
                "backup": projected_visibility(points, backup, sample.frame.intrinsics, distances),
            }
            for name, points in (("target", target_points), ("box", box_points))
        },
    }, legs
