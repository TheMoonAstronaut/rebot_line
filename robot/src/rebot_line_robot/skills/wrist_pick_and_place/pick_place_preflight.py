"""Plan and check the SDK waypoints for wrist pick and place."""

from dataclasses import dataclass, replace
from itertools import product
from pathlib import Path

import cv2
import numpy as np

from .depth_clearance import DepthClearance, _corners, points_in_base
from .grasp_contact import pose_strategies
from .grasp_preview import (box_release_geometry, grasp_sections, preview_grasp_instance,
                            preview_wrist_pick_and_place, ready_tool_pose)
from .lift_sequence import EMPTY_RETURN_STAGES, LiftLeg
from ...perception.observe import LiveWristFrame, WristObserver, read_config
from ...perception.yolo import Detection
from ...ready_motion import JointPath, return_home_path
from ...sdk_trajectory_preview import capture_sdk_example_path


@dataclass(frozen=True)
class BoxDrop:
    origin: np.ndarray
    axes: np.ndarray
    outer_lo: np.ndarray
    outer_hi: np.ndarray
    floor_polygon: np.ndarray
    rim_z: float
    rim_margin: float
    lateral_margin: float

    def rim_gap(self, vertices: np.ndarray) -> float:
        parts = vertices.reshape(-1, 8, 3)
        XY = (parts[:, :, :2] - self.origin) @ self.axes
        lo, hi = XY.min(axis=1), XY.max(axis=1)
        horizontal = np.maximum(self.outer_lo - hi, lo - self.outer_hi).max(axis=1) - self.lateral_margin
        vertical = parts[:, :, 2].min(axis=1) - self.rim_z - self.rim_margin
        return float(np.maximum(horizontal, vertical).min())

    def landing_margin(self, vertices: np.ndarray) -> float:
        return min(cv2.pointPolygonTest(self.floor_polygon, tuple(map(float, point)), True) for point in vertices[:, :2])


def estimate_box_drop(points, floor_z, rim_z, margin, lateral_margin) -> BoxDrop | None:
    floor_points = points[np.abs(points[:, 2] - floor_z) <= 0.010]
    box_points = points[points[:, 2] < rim_z + 0.025]
    if len(floor_points) < 60 or len(box_points) < 60:
        return None
    xy = np.ascontiguousarray(floor_points[:, :2], dtype=np.float32)
    center, _, orientation = cv2.minAreaRect(xy)
    angle = np.deg2rad(orientation)
    axes = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    low, high = np.percentile((xy - center) @ axes, [1, 99], axis=0)
    if np.any(high - low < 0.035):
        return None
    rectangle = np.array([[low[0], low[1]], [high[0], low[1]], [high[0], high[1]], [low[0], high[1]]])
    floor = np.ascontiguousarray(rectangle @ axes.T + center, dtype=np.float32)
    outer_lo, outer_hi = np.percentile((box_points[:, :2] - center) @ axes, [1, 99], axis=0)
    return BoxDrop(np.asarray(center), axes, outer_lo, outer_hi, floor, rim_z, margin, lateral_margin)


def _centered_release(release, payload, drop, yaw_deg) -> tuple[np.ndarray, float]:
    angle = np.deg2rad(yaw_deg)
    turn = np.array([[np.cos(angle), -np.sin(angle), 0.0], [np.sin(angle), np.cos(angle), 0.0],
                     [0.0, 0.0, 1.0]])
    candidate = release.copy()
    candidate[:3, :3] = turn @ release[:3, :3]
    rotated = payload @ candidate[:3, :3].T
    center = (rotated[:, :2].min(axis=0) + rotated[:, :2].max(axis=0)) / 2
    candidate[:2, 3] = drop.floor_polygon.mean(axis=0) - center
    return candidate, drop.landing_margin(rotated + candidate[:3, 3])


def _center_release(release, payload, drop, timing) -> tuple[np.ndarray, float]:
    best = release.copy(), -float("inf")
    for yaw in timing["release_yaw_offsets_deg"]:
        candidate, landing = _centered_release(release, payload, drop, yaw)
        if landing >= float(timing["landing_margin_m"]):
            return candidate, landing
        if landing > best[1]:
            best = candidate, landing
    return best


def prepare_pick_and_place(
    observer: WristObserver, target: str, config: Path, wrc_config: Path, *, held_q=None, save_capture: Path | None = None,
    sample: LiveWristFrame | None = None, detections: list[Detection] | None = None, transport_pick=False,
) -> tuple:
    """Plan a shallow-box drop and mechanical zero from a single synchronized wrist observation."""
    from .support_surface import validate_placement
    config_values = read_config(config)
    validate_placement(config_values, target, config_path=config)
    if config_values.get("placement", {}).get("mode", "inside_box") == "on_top":
        if transport_pick:
            raise ValueError("transport pickup requires the open-box task")
        from .surface_place import prepare_surface_place
        return prepare_surface_place(observer, target, config, wrc_config, held_q=held_q,
                                     save_capture=save_capture, sample=sample, detections=detections)
    replay = observer.replay is not None
    if sample is None:
        sample = observer.capture_replay() if replay else observer.capture_live()
    if save_capture is not None:
        observer.save_live_capture(save_capture, sample)
    result = {"source": "rgbd_replay" if replay else "live_d405", "frame_t_s": sample.frame.frame_t_s,
              "skill": "wrist_pick_and_place", "target": target, "stages": [], "observation_fallback": {"eligible": False}}
    if config_values.get("task_profile") is not None:
        from ...wrist_task_profile import task_runtime_evidence
        result["effective_config"] = task_runtime_evidence(observer, config, wrc_config, target)
    if sample.joints_rad is None or sample.base_from_optical is None:
        return {**result, "status": "static_rgbd_pose_unavailable", "cause": sample.base_status}, {}
    start_q = sample.joints_rad if replay and held_q is None else held_q
    if start_q is None or np.max(np.abs(sample.joints_rad - start_q)) > 0.015:
        return {**result, "status": "live_pose_differs_from_arm_hold"}, {}

    if detections is None:
        detections = observer.detector.detect(sample.frame.bgr)
    boxes = [d for d in detections if d.label.casefold() == "box"]
    objects = [d for d in detections if d.label.casefold() == target.strip().casefold()]
    if len(objects) != 1 or len(boxes) > 1 or (not transport_pick and len(boxes) != 1):
        return {**result, "status": "unique_target_and_box_required", "target_matches": len(objects),
                "box_matches": len(boxes)}, {}
    settings = config_values.get("scene_clearance", {})
    timing = config_values["pick_place_preflight"]
    pickup_lift = float(timing.get("transport_pickup_lift_m", timing["pickup_lift_m"])
                        if transport_pick else timing["pickup_lift_m"])
    if not np.isfinite(pickup_lift) or pickup_lift <= 0:
        raise ValueError("pickup lift must be positive and finite")
    object_mask = objects[0].mask
    box_mask = boxes[0].mask if boxes else None
    clearance = DepthClearance(observer, sample, [d.mask for d in (*objects, *boxes)], wrc_config, settings)
    sample = clearance.sample
    finger_depth = clearance.finger_depth_mask
    result["finger_depth_exclusion"] = {
        "removed_pixels": int(np.count_nonzero(finger_depth)),
        "target_overlap_pixels": int(np.count_nonzero(finger_depth & object_mask)),
        "box_overlap_pixels": int(np.count_nonzero(finger_depth & box_mask)) if boxes else 0,
    }
    object_points = points_in_base(sample, object_mask, observer.limits)
    bin_points = points_in_base(sample, box_mask, observer.limits) if boxes else None
    if transport_pick:
        transport_ready = ready_tool_pose(observer.arm_profile)
        pick_obstacle = None
        if boxes:
            status, geometry = box_release_geometry(observer, sample, box_mask)
            if geometry is None:
                return {**result, "status": status}, {}
            floor, rim_z, *_ = geometry
            pick_obstacle = estimate_box_drop(bin_points, floor[2], rim_z, float(timing["box_rim_margin_m"]),
                                             float(settings["depth_margin_m"]))
            if pick_obstacle is None:
                return {**result, "status": "box_interior_depth_unavailable"}, {}
    failures = []
    depth_failures = []
    perception_only = True
    strategies = pose_strategies(config_values.get("grasp_preview", {}))
    for strategy, section in product(strategies, grasp_sections(observer, objects[0])):
        for insertion in settings["insertion_candidates_m"]:
            grasp_options = dict(insertion_m=float(insertion), approach_tilt_ratio=float(timing["approach_tilt_ratio"]),
                                 finger_depth_mask=finger_depth, section=section, pose_strategy=strategy)
            if transport_pick:
                grasp_preview = preview_grasp_instance(observer, sample, objects[0],
                                                       pregrasp_offset_m=timing.get("transport_pregrasp_offset_m"),
                                                       **grasp_options)
                preview = {"grasp": grasp_preview, "status": ("endpoint_preview_ready" if
                           grasp_preview["status"] == "ik_preview_ready" else "grasp_preview_failed")}
            else:
                preview = preview_wrist_pick_and_place(observer, target, sample=sample, detections=detections,
                                                       **grasp_options)
            attempt = {"candidate": section.describe(), "insertion_m": insertion,
                       "pose_strategy": strategy, "status": preview["status"]}
            failures.append(attempt)
            if preview["status"] == "grasp_preview_failed":
                grasp_failure = preview["grasp"]
                attempt["grasp_status"] = grasp_failure["status"]
                if grasp_failure["status"] == "insufficient_grasp_width_depth":
                    visible = grasp_failure["jaw_width_depth_pixels"]
                    occluded = grasp_failure["occluded_grasp_band_pixels"]
                    minimum = observer.limits.minimum_pixels
                    depth_failures.append({
                        "eligible": visible < minimum <= visible + occluded,
                        "visible_grasp_band_pixels": visible,
                        "occluded_grasp_band_pixels": occluded,
                        "minimum_grasp_band_pixels": minimum, "candidate": section.describe(),
                    })
                    break  # Changing insertion cannot restore this section's depth.
                perception_only = False
                if grasp_failure["status"] == "ik_unreachable":
                    continue  # A different insertion can restore endpoint reachability.
                break
            perception_only = False
            if preview["status"] not in {"endpoint_preview_ready", "place_preview_failed", "release_at_or_below_observed_rim"}:
                continue
            grasp = np.asarray(preview["grasp"]["grasp_base_matrix"])
            payload_tcp = (object_points - grasp[:3, 3]) @ grasp[:3, :3]
            low, high = np.percentile(payload_tcp, [1, 99], axis=0)
            # Expand along the view axis for the unseen underside of the object.
            pad = float(timing["carried_object_padding_m"])
            payload = _corners(low, high + np.array([pad, 0.0, 0.0]))
            ready = transport_ready if transport_pick else np.asarray(preview["place"]["lift_to_ready_base_matrix"])
            lift = grasp.copy()
            lift[2, 3] += pickup_lift
            goals = (
                ("pregrasp", preview["grasp"]["pregrasp_base_matrix"], timing["pregrasp_duration_s"]),
                ("grasp", grasp, timing["grasp_duration_s"]),
                ("lift", lift, timing["pickup_lift_duration_s"]),
                ("transfer", ready, timing["lift_to_ready_duration_s"]),
            )
            release_result = {}
            if transport_pick:
                drop = pick_obstacle
            else:
                place = preview["place"]
                release = np.asarray(place["release_base_matrix"])
                drop = estimate_box_drop(bin_points, place["box_floor_base_xyz_m"][2], place["observed_rim_z_m"],
                                         float(timing["box_rim_margin_m"]), float(settings["depth_margin_m"]))
                if drop is None:
                    attempt["status"] = "box_interior_depth_unavailable"
                    continue
                release, landing = _center_release(release, payload, drop, timing)
                bottom = min((payload @ release[2, :3]).min(), (clearance.fingers @ release[2, :3]).min())
                release[2, 3] = max(release[2, 3], drop.rim_z + drop.rim_margin + 0.010 - bottom)
                attempt["landing_margin_m"] = landing
                if landing < float(timing["landing_margin_m"]):
                    attempt["status"] = "target_footprint_outside_box"
                    continue
                goals += (("lower", release, timing["release_duration_s"]), ("retreat", ready, timing["return_to_ready_duration_s"]))
                release_result = {"release_base_matrix": release.tolist(), "landing_margin_m": landing}
            extra = {"park_after": False} if transport_pick else {}
            checks, legs = plan_sdk_legs(observer.arm_profile, wrc_config, start_q, goals, empty_return=True, **extra)
            stages = checks[:len(goals) + (not transport_pick)]
            result.update(preview=preview, stages=stages)
            if checks[-1]["status"] != "passed":
                attempt.update(status="trajectory_preflight_rejected", last_stage=checks[-1])
                continue
            check = clearance.check(legs, grasp, drop=drop, carried_vertices=payload,
                                    opening_m=preview["grasp"]["required_jaw_opening_m"])
            attempt.update(status=check["status"], clearance=check)
            if check["status"] == "passed":
                return {**result, **release_result, "status": "trajectory_preflight_passed", "grasp": preview["grasp"],
                        "clearance_candidates": failures,
                        "carried_vertices_tcp_m": payload.tolist(),
                        "empty_return_stages": checks[len(stages):],
                        "planned_motion_s": sum(s["planned_motion_s"] for s in stages)}, legs
    if perception_only and depth_failures:
        fallback = next((failure for failure in depth_failures if failure["eligible"]), depth_failures[0])
        result["observation_fallback"] = {**fallback, "candidate_failures": depth_failures}
    elif transport_pick and failures and all(
        attempt.get("grasp_status") == "target_near_image_edge" for attempt in failures
    ):
        result["observation_fallback"] = {"eligible": True, "cause": "target_near_image_edge"}
    return {**result, "status": "no_pick_and_place_with_verified_clearance", "clearance_candidates": failures}, {}


def prepare_transport_release(observer, target, config, wrc_config, held_q, payload, *, save_capture=None):
    """Plan only the drop and exit with the picked object retained in TCP coordinates."""
    import pinocchio as pin
    from ...wrist_task_profile import task_runtime_evidence

    payload = np.asarray(payload, dtype=float)
    if payload.shape != (8, 3) or not np.isfinite(payload).all():
        raise ValueError("missing checked carried-object envelope")
    config_values = read_config(config)
    if config_values.get("placement", {}).get("mode", "inside_box") != "inside_box":
        raise ValueError("transport drop requires an open box task")
    replay = observer.replay is not None
    sample = observer.capture_replay() if replay else observer.capture_live()
    if save_capture is not None:
        observer.save_live_capture(save_capture, sample)
    result = {"source": "rgbd_replay" if replay else "live_d405", "frame_t_s": sample.frame.frame_t_s,
              "target": target, "effective_config": task_runtime_evidence(observer, config, wrc_config, target)}
    if (sample.base_from_optical is None or sample.joints_rad is None
            or np.max(np.abs(sample.joints_rad - held_q)) > 0.015):
        return {**result, "status": "live_pose_differs_from_arm_hold"}, {}

    detections = observer.detector.detect(sample.frame.bgr)
    boxes = [d for d in detections if d.label.casefold() == "box"]
    if len(boxes) != 1:
        return {**result, "status": "unique_box_required", "box_matches": len(boxes)}, {}
    settings = config_values["scene_clearance"]
    timing = config_values["pick_place_preflight"]
    clearance = DepthClearance(observer, sample, [d.mask for d in detections], wrc_config, settings)
    sample = clearance.sample
    mask = boxes[0].mask
    status, geometry = box_release_geometry(observer, sample, mask)
    if geometry is None:
        return {**result, "status": status}, {}
    floor, rim_z, _, release, ready = geometry
    points = points_in_base(sample, mask, observer.limits)
    drop = estimate_box_drop(points, floor[2], rim_z, float(timing["box_rim_margin_m"]),
                             float(settings["depth_margin_m"]))
    if drop is None:
        return {**result, "status": "box_interior_depth_unavailable"}, {}
    attempts = []
    nominal_rpy = pin.rpy.matrixToRpy(release[:3, :3])
    pitch_offsets = timing.get("transport_release_pitch_offsets_deg", [0])
    for yaw, pitch in product(timing["release_yaw_offsets_deg"], pitch_offsets):
        tilted = release.copy()
        tilted[:3, :3] = pin.rpy.rpyToMatrix(nominal_rpy + np.deg2rad([0, pitch, 0]))
        candidate, landing = _centered_release(tilted, payload, drop, yaw)
        attempt = {"yaw_offset_deg": yaw, "pitch_offset_deg": pitch, "landing_margin_m": landing,
                   "status": "target_footprint_outside_box"}
        attempts.append(attempt)
        if landing < float(timing["landing_margin_m"]):
            continue
        bottom = min((payload @ candidate[2, :3]).min(), (clearance.fingers @ candidate[2, :3]).min())
        candidate[2, 3] = max(candidate[2, 3], rim_z + drop.rim_margin + 0.010 - bottom)
        checks, legs = plan_sdk_legs(observer.arm_profile, wrc_config, held_q,
                                    (("lower", candidate, timing["release_duration_s"]),
                                     ("retreat", ready, timing["return_to_ready_duration_s"])))
        attempt.update(status="trajectory_preflight_rejected", stages=checks)
        if checks[-1]["status"] != "passed":
            continue
        # Include observable table outside the box when fitting the local surface.
        box_radius = float(np.max(np.linalg.norm(points[:, :2] - candidate[:2, 3], axis=1)))
        gap = clearance.check(legs, candidate, drop=drop, carried_vertices=payload,
                              table_radius_m=max(0.105, box_radius + 0.07))
        attempt.update(status=gap["status"], clearance=gap)
        if gap["status"] == "passed":
            return {**result, "status": "transport_release_preflight_passed", "candidate": attempt,
                    "release_candidates": attempts, "stages": checks, "clearance": gap,
                    "landing_margin_m": landing, "release_base_matrix": candidate.tolist()}, legs
    diagnostic = next((a for a in attempts if "clearance" in a),
                      next((a for a in attempts if "stages" in a), {}))
    return {**result, "status": "target_footprint_outside_box", **diagnostic, "release_candidates": attempts}, {}


def plan_sdk_legs(arm_profile, wrc_config, start_q, goals, *, empty_return=False, park_after=True):
    from ...operating_limits import OperatingLimits
    # The endpoint preview imports the project's SDK before WRC loads its adapter.
    import pinocchio as pin
    from wrc_demo.config import Cfg
    from wrc_demo.safety.harness import SafetyHarness, SafetyLimits

    arm = read_config(arm_profile)
    root = arm_profile.parent
    sdk_root = (root / arm["hardware_config"]).resolve().parent.parent
    urdf = (root / arm["urdf"]).resolve()
    speed = float(arm["ready_pose"]["commissioning_max_joint_velocity_rad_s"])
    limits = SafetyLimits.from_config(Cfg(read_config(wrc_config)["safety"]))
    stages = []
    legs = {}
    for stage, matrix, duration in goals:
        pose = np.asarray(matrix, dtype=float)
        raw, kin = capture_sdk_example_path(
            start_q, pose[:3, 3].tolist(), pin.rpy.matrixToRpy(pose[:3, :3]).tolist(),
            float(duration), sdk_root=sdk_root, urdf=urdf,
            base_frame=arm["base_frame"], wrist_frame=arm["wrist_frame"],
            operating_limits=OperatingLimits(arm),
        )
        if raw is None:
            stages.append({"stage": stage, "status": "sdk_path_unavailable"})
            return stages, legs

        dwell, path = raw.split_initial_dwell()
        path = path.limit_speed(speed)
        guard = SafetyHarness(limits, kin)
        check = check_stage(stage, path, guard)
        check["initial_sdk_dwell_s"] = dwell
        actual = kin.fk(path.points[-1])
        check["nominal_endpoint_error_m"] = float(np.linalg.norm(actual[:3, 3] - pose[:3, 3]))
        check["nominal_endpoint_error_rad"] = float(np.linalg.norm(pin.log3(pose[:3, :3].T @ actual[:3, :3])))
        check["nominal_endpoint_xyz_m"] = actual[:3, 3].tolist()
        stages.append(check)
        if check["status"] != "passed":
            return stages, legs
        legs[stage] = LiftLeg(path, guard)
        start_q = path.points[-1]

    # The parked zero pose uses the URDF hard limits rather than the working margin.
    guard = SafetyHarness(replace(limits, joint_margin=0.0), kin)
    if park_after:
        home = return_home_path(start_q, min(speed, 0.5))
        check = check_stage("return_to_mechanical_zero", home, guard)
        stages.append(check)
        if check["status"] != "passed":
            return stages, legs
        legs["return_to_mechanical_zero"] = LiftLeg(home, guard)

    if empty_return:
        grasp, pregrasp = legs["grasp"], legs["pregrasp"]
        ready = pregrasp.path.points[0]
        paths = (
            LiftLeg(JointPath(grasp.path.points[::-1], grasp.path.period_s), grasp.guard),
            LiftLeg(JointPath(pregrasp.path.points[::-1], pregrasp.path.period_s), pregrasp.guard),
            LiftLeg(return_home_path(ready, min(speed, 0.5)), guard),
        )
        for name, leg in zip(EMPTY_RETURN_STAGES, paths, strict=True):
            stages.append(check_stage(name, leg.path, leg.guard))
            if stages[-1]["status"] != "passed":
                break
            legs[name] = leg
    return stages, legs


def check_stage(name, path, guard) -> dict:
    guard.begin_motion()
    try:
        rejected = path.first_rejected(guard.approve)
    finally:
        guard.end_motion()
    result = {
        "stage": name, "status": "passed" if rejected is None else "waypoint_rejected",
        "waypoints": len(path.points) - 1, "planned_motion_s": (len(path.points) - 1) * path.period_s,
    }
    if rejected is not None:
        result.update(rejected_waypoint=rejected, cause=guard.violations[-1])
    return result
