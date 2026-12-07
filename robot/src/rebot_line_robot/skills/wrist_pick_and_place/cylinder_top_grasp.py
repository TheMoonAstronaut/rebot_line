"""Demonstrated upper-cylinder side grasp: tool XY near-parallel to the lid."""

from dataclasses import dataclass

import cv2
import numpy as np

from ...gripper_cycle import GripperSettings
from .grasp_preview import check_ik, grasp_sections, measure_jaw_opening
from .object_relative_grasp import apply_template, cylinder_lid_frame, load_template
from .support_surface import fit_support_top


def validate_top_grasp(values, *, config_path=None):
    settings = values.get("cylinder_top_grasp")
    if settings is None:
        return
    if values.get("placement", {}).get("mode") != "on_top":
        raise ValueError("cylinder_top_grasp requires on_top placement")
    for key, upper in (("lid_max_tilt_deg", 15), ("maximum_plane_angle_deg", 15),
                       ("lid_depth_band_m", .02),
                       ("lid_fit_tolerance_m", .004), ("lid_min_span_m", .04)):
        value = settings.get(key)
        if value is None or not np.isfinite(value) or not 0 < value <= upper:
            raise ValueError(f"cylinder_top_grasp.{key} must be finite and in (0, {upper}]")
    bands = settings.get("lid_depth_band_by_target_m", {})
    if not isinstance(bands, dict) or any(
        label not in values["yolo"]["classes"] or label == values["placement"].get("destination_label")
        or not isinstance(band, (int, float)) or not np.isfinite(band) or not 0 < band <= .02
        for label, band in bands.items()
    ):
        raise ValueError("lid_depth_band_by_target_m requires configured grasp labels and finite bands in (0, 20] mm")
    angles = settings.get("approach_yaw_offsets_deg", [0])
    if not isinstance(angles, list) or not 1 <= len(angles) <= 5 or any(
        not np.isfinite(a) or abs(a) > 45 for a in angles
    ):
        raise ValueError("side grasp requires one to five approach yaw offsets within 45 degrees")
    if not isinstance(settings.get("template_file"), str) or not settings["template_file"].strip():
        raise ValueError("cylinder_top_grasp.template_file is required")
    offsets = settings.get("axial_offsets_m", [0.0])
    if (not isinstance(offsets, list) or not 1 <= len(offsets) <= 3 or
            any(not np.isfinite(v) or not 0 <= v <= .020 for v in offsets)):
        raise ValueError("axial offsets require one to three values within [0, 20] mm")
    if config_path is not None:
        relative, _ = load_template(settings, config_path)
        if any(not -.050 <= relative[2, 3] + v <= -.005 for v in offsets):
            raise ValueError("adjusted grasp must remain 5–50 mm below the lid")
    insertions = values["scene_clearance"]["insertion_candidates_m"]
    if not insertions or any(not np.isfinite(v) or not 0 <= v <= .01 for v in insertions):
        raise ValueError("template insertion adjustment must be within [0, 10] mm along tool X")


@dataclass(frozen=True)
class LidCandidate:
    center: np.ndarray
    normal: np.ndarray
    rotation: np.ndarray
    plane_angle_deg: float
    approach_yaw_deg: float
    position: np.ndarray
    base_from_object: np.ndarray
    object_from_tcp: np.ndarray
    template: dict
    axial_offset_m: float = 0.0

    def describe(self):
        return {"kind": "object_relative_upper_side", "plane_angle_deg": self.plane_angle_deg,
                "aligned_tool_plane": "XY", "approach_yaw_offset_deg": self.approach_yaw_deg,
                "axial_offset_m": self.axial_offset_m,
                "center_base_xyz_m": self.center.tolist(), "lid_normal_base": self.normal.tolist(),
                "base_from_object": self.base_from_object.tolist(),
                "object_from_tcp": self.object_from_tcp.tolist(), "template": self.template}


def lid_grasp_candidates(observer, sample, detection, points, settings, *, cap_face=None):
    # Restrict the fit to the upper depth band so a visible cylindrical side
    # cannot become the top plane. Missing or steep lids fail closed.
    upper = float(np.percentile(points[:, 2], 95))
    thickness = settings.get("lid_depth_band_by_target_m", {}).get(detection.label, settings["lid_depth_band_m"])
    band = points[points[:, 2] >= upper - thickness] if cap_face is None else cap_face
    region = {"kind": "upper_depth_band" if cap_face is None else "opaque_cap_face",
              "target": detection.label, "depth_band_m": thickness,
              "upper_z_m": upper, "input_points": len(points), "fit_points": len(band)}
    diagnostics = {}
    lid = fit_support_top(band, {
        "surface_fit_tolerance_m": settings["lid_fit_tolerance_m"],
        "surface_depth_margin_m": settings["lid_fit_tolerance_m"],
        "surface_min_span_m": settings["lid_min_span_m"],
        "surface_max_tilt_deg": settings["lid_max_tilt_deg"],
    }, diagnostics=diagnostics)
    if lid is None:
        return [], None, {"status": "can_lid_plane_unavailable", "lid_fit_region": region,
                          "lid_fit_diagnostics": diagnostics}
    normal = np.r_[-lid.coefficients[:2], 1.0]
    normal /= np.linalg.norm(normal)
    moments = cv2.moments(lid.floor_polygon)
    xy = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
    center = np.r_[xy, np.r_[xy, 1.0] @ lid.coefficients]
    sections = grasp_sections(observer, detection)
    if not sections:
        return [], None, {"status": "degenerate_target_obb"}
    try:
        object_frame = cylinder_lid_frame(center, normal)
    except ValueError:
        return [], None, {"status": "degenerate_top_approach_direction"}
    relative, template = load_template(settings, observer.config_path)
    candidates = []
    for offset in settings.get("axial_offsets_m", [0.0]):
        adjusted = relative.copy()
        adjusted[2, 3] += offset
        for yaw in settings.get("approach_yaw_offsets_deg", [0]):
            grasp = apply_template(object_frame, adjusted, yaw)
            angle = float(np.rad2deg(np.arccos(np.clip(grasp[:3, 2] @ normal, -1, 1))))
            candidates.append(LidCandidate(center, normal, grasp[:3, :3], angle, float(yaw),
                                           grasp[:3, 3], object_frame, adjusted, template, float(offset)))
    residual = np.abs(np.c_[points[:, :2], np.ones(len(points))] @ lid.coefficients - points[:, 2])
    lid_points = points[(residual <= settings["lid_fit_tolerance_m"]) &
                        (points[:, 2] >= upper - thickness)]
    report = {"status": "object_relative_grasp_ready", "lid_plane": lid.describe(),
              "lid_fit_region": region, "lid_fit_diagnostics": diagnostics,
              "maximum_plane_angle_deg": settings["maximum_plane_angle_deg"], "lid_depth_pixels": len(lid_points),
              "center_base_xyz_m": center.tolist(), "lid_normal_base": normal.tolist(),
              "aligned_tool_plane": "XY", "reference": "observed_lid_object_frame",
              "template": template, "obb_candidate": sections[0].describe()}
    # Side fingers contact the upper body below the lid. Width must be
    # measured in that band, not just from points on the cap itself.
    return candidates, points, report


def preview_lid_grasp(observer, sample, detection, candidate, grasp_points, insertion, *, lateral_offset_m=0.0):
    config = observer.grasp_preview_config
    grasp = np.eye(4)
    grasp[:3, :3] = candidate.rotation
    grasp[:3, 3] = (candidate.position + insertion * candidate.rotation[:, 0]
                     + lateral_offset_m * candidate.rotation[:, 1])
    opening = measure_jaw_opening(grasp_points, grasp, 0.0, config["jaw_contact_half_span_m"],
                                  observer.limits.minimum_pixels)
    if opening is None:
        return {"status": "insufficient_upper_body_width_depth"}
    width, span, count = opening
    gripper = GripperSettings(float(config["max_jaw_width_m"]), **observer.gripper_rs_config)
    required = max(span + config["opening_clearance_m"], config.get("minimum_jaw_opening_m", 0.0))
    report = {"target": detection.label, "confidence": detection.confidence,
              "candidate": candidate.describe(), "jaw_width_m": width, "jaw_centered_span_m": span,
              "jaw_width_depth_pixels": count, "required_jaw_opening_m": required,
              "jaw_opening_limit_m": gripper.max_commanded_opening_m,
              "template_insertion_adjustment_m": insertion, "lateral_grasp_offset_m": lateral_offset_m,
              "frame_t_s": sample.frame.frame_t_s,
              "contact_depth_below_lid_m": -float((grasp[:3, 3] - candidate.center) @ candidate.normal),
              "aligned_tool_plane": "XY",
              "plane_angle_deg": float(np.rad2deg(np.arctan2(
                  np.linalg.norm(np.cross(grasp[:3, 2], candidate.normal)),
                  abs(grasp[:3, 2] @ candidate.normal)))),
              "validation": "endpoint_ik_only", "base_transform_status": sample.base_status}
    if required > gripper.max_commanded_opening_m:
        return {**report, "status": "target_too_wide"}
    pregrasp = grasp.copy()
    pregrasp[:3, 3] -= grasp[:3, 0] * config["pregrasp_offset_m"]
    solution = check_ik(observer.arm_profile, sample.joints_rad, pregrasp, grasp)
    return {**report, **solution, "jaw_opening_angle_rad": gripper.angle_for_opening(required),
            "effective_object_from_tcp": np.linalg.solve(candidate.base_from_object, grasp).tolist(),
            "equivalent_parallel_jaw_flip": bool(grasp[:3, 2] @ candidate.rotation[:, 2] < 0),
            "grasp_base_matrix": grasp.tolist(), "pregrasp_base_matrix": pregrasp.tolist()}
