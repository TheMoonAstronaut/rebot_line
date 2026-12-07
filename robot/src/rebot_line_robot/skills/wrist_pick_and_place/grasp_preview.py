"""Static wrist grasp candidate and endpoint IK preview. No motion control."""

from itertools import product
from pathlib import Path
import math

import cv2
import numpy as np

from ...gripper_cycle import GripperSettings
from ...perception.localization import DepthWindow, mask_surface_points
from ...perception.observe import LiveWristFrame, WristObserver, read_config
from ...perception.yolo import Detection
from .grasp_contact import contact_x, pose_settings, pose_strategies
from .obb_grasp import ObbSection, obb_sections


def grasp_sections(observer, detection) -> list[ObbSection]:
    config = observer.grasp_preview_config
    return obb_sections(detection.mask, config.get("section_fractions", (0.5, 0.35, 0.65)),
                        float(config.get("near_square_ratio", 0.85)))


def preview_wrist_grasp(observer: WristObserver, target: str, *, sample: LiveWristFrame | None = None) -> dict:
    target = target.strip().casefold()
    if target not in {label.casefold() for label in observer.yolo.classes}:
        raise ValueError("target must be an exact configured detector label")
    if observer.arm_profile is None:
        return {"status": "arm_observation_required"}
    if sample is None:
        sample = observer.capture_live() if observer.replay is None else observer.capture_replay()
    if sample.base_from_optical is None or sample.joints_rad is None:
        return {"status": "base_pose_unavailable", "reason": sample.base_status}
    detections = [d for d in observer.detector.detect(sample.frame.bgr) if d.label.casefold() == target]
    if len(detections) != 1:
        return {"status": "no_match" if not detections else "ambiguous", "matching_instances": len(detections)}
    attempts = []
    for strategy, section in product(pose_strategies(observer.grasp_preview_config), grasp_sections(observer, detections[0])):
        result = preview_grasp_instance(observer, sample, detections[0], section=section, pose_strategy=strategy)
        attempts.append(result)
        if result["status"] == "ik_preview_ready":
            return {**result, "candidate_attempts": attempts}
    return {"status": "no_feasible_obb_grasp", "candidate_attempts": attempts}


def preview_grasp_instance(
    observer: WristObserver, sample: LiveWristFrame, detection: Detection, *,
    insertion_m: float | None = None, approach_tilt_ratio: float | None = None, finger_depth_mask: np.ndarray | None = None,
    section: ObbSection | None = None, pose_strategy: str | None = None, pregrasp_offset_m: float | None = None,
) -> dict:
    config = observer.grasp_preview_config
    strategy, depth_reference = pose_settings(config)
    if pose_strategy is not None:
        strategy = pose_strategy
    elif strategy == "auto":
        strategy = "mask_vertical"
    rows, cols = np.nonzero(detection.mask)
    if not len(rows):
        return {"status": "degenerate_target_shape"}
    height, width = sample.frame.bgr.shape[:2]
    border = int(config["image_border_px"])
    x0, y0, x1, y1 = detection.bbox_xyxy
    if min(x0, y0, width - x1, height - y1) <= border or min(
        cols.min(), rows.min(), width - 1 - cols.max(), height - 1 - rows.max(),
    ) <= border:
        return {"status": "target_near_image_edge", "bbox_xyxy": detection.bbox_xyxy}

    surface = mask_surface_points(sample.frame, detection.mask, observer.limits)
    if len(surface) < observer.limits.minimum_pixels:
        return {"status": "insufficient_depth", "valid_depth_pixels": len(surface)}
    quantile = float(config.get("depth_quantile", 0.5))
    local = surface if section is None else mask_surface_points(sample.frame, section.mask, observer.limits)
    enough_local_depth = len(local) >= observer.limits.minimum_pixels
    depth_points = local if depth_reference == "section" and enough_local_depth else surface
    depth = float(np.quantile(depth_points[:, 2], quantile))
    insertion = float(config["insertion_depth_m"]) if insertion_m is None else insertion_m
    vertical = strategy == "mask_vertical"
    offset = 0.0 if vertical or approach_tilt_ratio is not None else insertion
    camera_grasp = (grasp_pose(detection.mask, depth, sample.frame.intrinsics, offset) if section is None
                    else section.pose(depth, sample.frame.intrinsics, offset))
    if camera_grasp is None:
        return {"status": "degenerate_target_shape"}
    camera_from_wrist, silhouette_width = camera_grasp
    target_offset = np.asarray(config.get("target_offsets_camera_m", {}).get(detection.label, [0, 0, 0]), dtype=float)
    if target_offset.shape != (3,) or not np.isfinite(target_offset).all():
        raise ValueError("target camera offset must contain three finite meter values")
    camera_from_wrist = camera_from_wrist.copy()
    camera_from_wrist[:3, 3] += target_offset
    if vertical:
        base_rotation = sample.base_from_optical[:3, :3]
        camera_from_wrist[:3, :3] = base_rotation.T @ vertical_rotation(base_rotation @ camera_from_wrist[:3, :3])
        camera_from_wrist[:3, 3] += insertion * camera_from_wrist[:3, 0]
        approach_tilt_ratio = None
    jaw_band = float(config.get("jaw_contact_half_span_m", 0.020))
    clearance = float(config["opening_clearance_m"])
    if not 0 < jaw_band < math.inf or not 0 <= clearance < math.inf:
        raise ValueError("jaw contact span and opening clearance must be finite")
    gripper = GripperSettings(float(config["max_jaw_width_m"]), **observer.gripper_rs_config)
    opening = measure_jaw_opening(
        surface, camera_from_wrist, silhouette_width, jaw_band, observer.limits.minimum_pixels,
    )
    if opening is None or not enough_local_depth:
        result = {
            "status": "insufficient_grasp_width_depth", "valid_depth_pixels": len(surface),
            "jaw_width_depth_pixels": min(len(local), len(_jaw_cross_section(surface, camera_from_wrist, jaw_band))),
            "candidate": section.describe() if section is not None else None,
        }
        if finger_depth_mask is not None:
            # Locate the hidden pixels within the target's grasp band in the image.
            # The measured depths at those pixels belong to the fingers.
            interior = cv2.erode(detection.mask.astype(np.uint8), np.ones((3, 3), np.uint8),
                                 borderType=cv2.BORDER_CONSTANT, borderValue=0).astype(bool)
            v, u = np.nonzero(interior & finger_depth_mask & (section.mask if section is not None else True))
            k = sample.frame.intrinsics
            projected = np.column_stack(((u - k[0, 2]) * depth / k[0, 0], (v - k[1, 2]) * depth / k[1, 1], np.full(len(u), depth)))
            result["occluded_grasp_band_pixels"] = len(_jaw_cross_section(projected, camera_from_wrist, jaw_band))
        return result
    grasp_width, centered_span, sample_count = opening
    minimum_opening = float(config.get("minimum_jaw_opening_m", 0.0))
    if not np.isfinite(minimum_opening) or not 0 <= minimum_opening <= gripper.max_commanded_opening_m:
        raise ValueError("minimum jaw opening must be within the gripper soft limit")
    jaw_opening = max(centered_span + clearance, minimum_opening)
    opening_report = {
        "jaw_width_m": grasp_width,
        "jaw_centered_span_m": centered_span,
        "jaw_width_depth_pixels": sample_count,
        "opening_clearance_m": clearance,
        "minimum_jaw_opening_m": minimum_opening,
        "required_jaw_opening_m": jaw_opening,
        "jaw_opening_limit_m": gripper.max_commanded_opening_m,
        "candidate": section.describe() if section is not None else None,
        "candidate_depth_pixels": len(local), "grasp_depth_m": depth,
        "target_offset_camera_m": target_offset.tolist(),
    }
    if jaw_opening > gripper.max_commanded_opening_m:
        return {"status": "target_too_wide", **opening_report}

    grasp = sample.base_from_optical @ camera_from_wrist
    if approach_tilt_ratio is not None:
        if not 0 <= approach_tilt_ratio <= 1:
            raise ValueError("approach tilt ratio must be between zero and one")
        # Keep the observed pinch direction in the tabletop plane and reduce approach tilt for low obstacles.
        forward = approach_tilt_ratio * grasp[:3, 0] + (1 - approach_tilt_ratio) * np.array([0.0, 0.0, -1.0])
        forward /= np.linalg.norm(forward)
        opening = grasp[:3, 1].copy()
        opening[2] = 0.0
        opening -= (opening @ forward) * forward
        if np.linalg.norm(opening) < 1e-6:
            return {"status": "degenerate_tabletop_opening_axis"}
        opening /= np.linalg.norm(opening)
        grasp[:3, :3] = np.column_stack((forward, opening, np.cross(forward, opening)))
        grasp[:3, 3] += insertion * forward
    # rebot_grasp canonicalizes the equivalent parallel-jaw rolls in the base frame.
    if abs(np.arctan2(grasp[2, 1], grasp[2, 2])) > np.pi / 2:
        grasp[:3, 1:3] *= -1
    contact=grasp.copy()
    offset=contact_x({'grasp_preview':config})
    grasp[:3,3]-=grasp[:3,0]*offset
    pregrasp = grasp.copy()
    approach = float(config["pregrasp_offset_m"] if pregrasp_offset_m is None else pregrasp_offset_m)
    if not np.isfinite(approach) or approach <= 0:
        raise ValueError("pregrasp offset must be positive and finite")
    pregrasp[:3, 3] -= pregrasp[:3, 0] * approach
    solution = check_ik(observer.arm_profile, sample.joints_rad, pregrasp, grasp)
    return {
        **solution, "target": detection.label, "confidence": detection.confidence,
        "pose_strategy": strategy, "depth_reference": depth_reference,
        **opening_report, "jaw_opening_angle_rad": gripper.angle_for_opening(jaw_opening),
        "frame_t_s": sample.frame.frame_t_s,
        "pregrasp_base_matrix": pregrasp.tolist(), "grasp_base_matrix": grasp.tolist(),
        "observed_contact_base_matrix": contact.tolist(), "contact_point_tool_x_m": offset,
        "insertion_depth_m": float(insertion), "approach_tilt_ratio": approach_tilt_ratio,
        "tool_advance_from_surface_m": float(insertion - offset),
        "observed_surface_base_xyz_m": (contact[:3, 3] - grasp[:3, 0] * insertion).tolist(),
        "validation": "endpoint_ik_only", "base_transform_status": sample.base_status,
    }


def vertical_rotation(rotation: np.ndarray) -> np.ndarray:
    """Swing tool +X towards base -Z while carrying the measured jaw orientation."""
    forward = rotation[:, 0]
    down = np.array([0., 0., -1.])
    axis = np.cross(forward, down)
    sine = np.linalg.norm(axis)
    cosine = forward @ down
    if sine > 1e-12:
        correction, _ = cv2.Rodrigues(axis * (np.arctan2(sine, cosine) / sine))
        return correction @ rotation
    if cosine < 0:
        # The 180-degree case has no unique swing axis. Preserve the opening axis.
        return rotation @ np.diag([-1., 1., -1.])
    return rotation


def _jaw_cross_section(surface: np.ndarray, camera_from_wrist: np.ndarray, half_span_m: float) -> np.ndarray:
    finger_axes = camera_from_wrist[:3, 1:3]
    across, along = ((surface - camera_from_wrist[:3, 3]) @ finger_axes).T
    return across[np.abs(along) <= half_span_m]


def measure_jaw_opening(
    surface: np.ndarray, camera_from_wrist: np.ndarray, silhouette_width: float, half_span_m: float, minimum_pixels: int,
) -> tuple[float, float, int] | None:
    """Estimate the width under the fingers, including any lateral offset from the TCP."""
    cross_section = _jaw_cross_section(surface, camera_from_wrist, half_span_m)
    if len(cross_section) < minimum_pixels:
        return None
    low, high = np.percentile(cross_section, [1, 99])
    measured_width = max(silhouette_width, float(high - low))
    centered_span = max(measured_width, 2 * float(max(abs(low), abs(high))))
    return measured_width, centered_span, len(cross_section)


def preview_wrist_pick_and_place(
    observer: WristObserver, target: str, *, sample: LiveWristFrame | None = None,
    detections: list[Detection] | None = None, insertion_m: float | None = None, approach_tilt_ratio: float | None = None,
    finger_depth_mask: np.ndarray | None = None,
    section: ObbSection | None = None, pose_strategy: str | None = None,
) -> dict:
    """Preview a grasp and release above one shallow open box in the same frame."""
    target = target.strip().casefold()
    if target == "box" or target not in {label.casefold() for label in observer.yolo.classes}:
        raise ValueError("target must be a configured detector label other than box")
    if observer.arm_profile is None:
        return {"status": "arm_observation_required"}
    if sample is None:
        sample = observer.capture_live() if observer.replay is None else observer.capture_replay()
    if sample.base_from_optical is None or sample.joints_rad is None:
        return {"status": "base_pose_unavailable", "reason": sample.base_status}

    if detections is None:
        detections = observer.detector.detect(sample.frame.bgr)
    objects = [d for d in detections if d.label.casefold() == target]
    boxes = [d for d in detections if d.label.casefold() == "box"]
    result = {
        "frame_t_s": sample.frame.frame_t_s, "joint_feedback": sample.feedback,
        "base_transform_status": sample.base_status, "validation": "endpoint_ik_only",
        "target_matches": len(objects), "box_matches": len(boxes),
    }
    if len(objects) != 1 or len(boxes) != 1:
        return {**result, "status": "unique_target_and_box_required"}

    if section is None:
        attempts = []
        strategies = pose_strategies(observer.grasp_preview_config)
        for strategy, candidate in product(strategies, grasp_sections(observer, objects[0])):
            grasp = preview_grasp_instance(observer, sample, objects[0], insertion_m=insertion_m,
                                          approach_tilt_ratio=approach_tilt_ratio,
                                          finger_depth_mask=finger_depth_mask, section=candidate, pose_strategy=strategy)
            attempts.append(grasp)
            if grasp["status"] == "ik_preview_ready":
                break
        else:
            return {**result, "status": "grasp_preview_failed", "grasp": {
                "status": "no_feasible_obb_grasp", "candidate_attempts": attempts,
            }}
    else:
        grasp = preview_grasp_instance(observer, sample, objects[0], insertion_m=insertion_m,
                                      approach_tilt_ratio=approach_tilt_ratio,
                                      finger_depth_mask=finger_depth_mask, section=section, pose_strategy=pose_strategy)
    result["grasp"] = grasp
    if grasp["status"] != "ik_preview_ready":
        return {**result, "status": "grasp_preview_failed"}

    settings = observer.box_place_preview_config
    status, geometry = box_release_geometry(observer, sample, boxes[0].mask)
    if geometry is None:
        return {**result, "status": status}
    floor, rim_z, box_center, release, lift = geometry
    solution = check_ik(observer.arm_profile, np.asarray(grasp["grasp_joints_rad"]), lift, release, allow_parallel_flip=False)
    result["place"] = {
        "status": solution["status"], "confidence": boxes[0].confidence,
        "reference_box_center_base_xyz_m": box_center.tolist(), "box_floor_base_xyz_m": floor.tolist(),
        "observed_rim_z_m": rim_z,
        "reference_release_z_m": float(settings.get("reference_release_z_m", settings["release_z_m"])),
        "lift_to_ready_base_matrix": lift.tolist(), "release_base_matrix": release.tolist(),
        "release_minus_observed_rim_m": float(release[2, 3] - rim_z),
    }
    if solution["status"] != "ik_preview_ready":
        return {**result, "status": "place_preview_failed"}
    result["place"].update(
        lift_to_ready_joints_rad=solution["pregrasp_joints_rad"], release_joints_rad=solution["grasp_joints_rad"],
    )
    status = "endpoint_preview_ready" if release[2, 3] > rim_z else "release_at_or_below_observed_rim"
    return {**result, "status": status}


def box_release_geometry(observer, sample, mask):
    settings = observer.box_place_preview_config
    floor_and_rim = estimate_box_floor_and_rim(sample, mask, observer.limits, float(settings["max_rim_height_m"]))
    if floor_and_rim is None:
        return "box_depth_unavailable", None
    floor, rim_z = floor_and_rim
    points = mask_surface_points(sample.frame, mask, observer.limits)
    box_depth = float(np.quantile(points[:, 2], float(observer.grasp_preview_config.get("depth_quantile", 0.5))))
    box_geometry = grasp_pose(mask, box_depth, sample.frame.intrinsics, 0.0)
    if box_geometry is None:
        return "box_center_unavailable", None
    box_center = (sample.base_from_optical @ box_geometry[0])[:3, 3]
    import pinocchio as pin

    release = np.eye(4)
    release[:3, :3] = pin.rpy.rpyToMatrix(np.asarray(settings["rpy_rad"], dtype=float))
    release[:3, 3] = [box_center[0], box_center[1], float(settings["release_z_m"])]
    lift = ready_tool_pose(observer.arm_profile)
    return "box_geometry_ready", (floor, rim_z, box_center, release, lift)


def ready_tool_pose(arm_profile):
    import pinocchio as pin

    ready = read_config(arm_profile)["ready_pose"]
    pose = np.eye(4)
    pose[:3, :3] = pin.rpy.rpyToMatrix(np.asarray(ready["rpy_rad"], dtype=float))
    pose[:3, 3] = ready["xyz_m"]
    return pose


def estimate_box_floor_and_rim(
    sample: LiveWristFrame, mask: np.ndarray, limits: DepthWindow, max_rim_height_m: float,
) -> tuple[np.ndarray, float] | None:
    """Use the mask center for the floor and a robust upper sample of its visible sides."""
    distance = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5)
    scale = float(distance.max())
    if scale <= 0:
        return None
    floor_points = mask_surface_points(sample.frame, distance >= 0.7 * scale, limits)
    rim_points = mask_surface_points(sample.frame, (distance >= 0.05 * scale) & (distance <= 0.35 * scale), limits)
    if min(len(floor_points), len(rim_points)) < limits.minimum_pixels:
        return None

    rotation = sample.base_from_optical[:3, :3]
    translation = sample.base_from_optical[:3, 3]
    floor = np.median(floor_points @ rotation.T + translation, axis=0)
    rim_z = rim_points @ rotation[2] + translation[2]
    band = rim_z[(rim_z >= floor[2]) & (rim_z <= floor[2] + max_rim_height_m)]
    if len(band) < limits.minimum_pixels:
        return None
    rim = float(np.percentile(band, 95))
    return (floor, rim) if rim > floor[2] + 0.005 else None


def grasp_pose(mask: np.ndarray, depth_m: float, k: np.ndarray, insertion_m: float):
    """Preserve the ordinary central-section preview, also used for box centering."""
    sections = obb_sections(mask, (0.5,), alternate_axes=False)
    return sections[0].pose(depth_m, k, insertion_m) if sections else None


def check_ik(
    arm_profile: Path, current_q: np.ndarray, pregrasp: np.ndarray, grasp: np.ndarray, *, allow_parallel_flip: bool = True,
) -> dict:
    import pinocchio as pin
    from reBotArm_control_py.kinematics import solve_ik

    arm = read_config(arm_profile)
    model = pin.buildModelFromUrdf(str((arm_profile.parent / arm["urdf"]).resolve()))
    from ...operating_limits import apply_operating_limits
    apply_operating_limits(model, arm)
    data = model.createData()
    wrist = model.getFrameId(arm["wrist_frame"])
    base = model.getFrameId(arm["base_frame"])
    if max(wrist, base) >= model.nframes:
        raise ValueError("arm URDF lacks its configured wrist or base frame")
    joint_ids = [model.getJointId(name) for name in arm["joint_names"]]
    if any(not 0 < i < model.njoints for i in joint_ids) or [
        model.joints[i].idx_q for i in joint_ids
    ] != list(range(len(joint_ids))):
        raise ValueError("SDK preview requires the arm joints to be the first URDF coordinates in order")
    pin.framesForwardKinematics(model, data, pin.neutral(model))
    world_from_base = data.oMf[base].copy()

    def solve(matrix, seed):
        target = world_from_base * pin.SE3(matrix[:3, :3], matrix[:3, 3])
        return solve_ik(model, data, wrist, target, seed, controlled_joints=len(joint_ids))

    # Prefer the ordinary-grasp canonical roll. A fixed placement pose has no flip fallback.
    for jaw_flip in ((1, -1) if allow_parallel_flip else (1,)):
        pre = pregrasp.copy()
        final = grasp.copy()
        pre[:3, 1:3] *= jaw_flip
        final[:3, 1:3] *= jaw_flip
        first = solve(pre, current_q)
        if not first.success:
            continue
        second = solve(final, first.q)
        if second.success:
            pregrasp[:] = pre
            grasp[:] = final
            return {"status": "ik_preview_ready", "pregrasp_joints_rad": first.q.tolist(), "grasp_joints_rad": second.q.tolist()}
    return {"status": "ik_unreachable"}
