"""Observed flat support geometry and an orientation-preserving top release."""

from dataclasses import dataclass, replace
from itertools import combinations

import cv2
import numpy as np


def release_policy(config):
    policy = config.get('placement', {}).get('release_policy', 'on_arrival')
    if policy not in ('on_arrival', 'confirmed'):
        raise ValueError('placement.release_policy must be on_arrival or confirmed')
    return policy


def validate_placement(config, target, *, config_path=None):
    release_policy(config)
    from .grasp_contact import contact_x, pose_settings
    contact_x(config)
    pose_settings(config.get("grasp_preview", {}))
    from ...payload_gravity import validate_payload
    validate_payload(config)
    if config.get('scene_shape') is not None:
        from .scene_shape import load_scene_shape
        if config_path is None:
            raise ValueError('scene_shape validation requires its config path')
        load_scene_shape(config,config_path,target)
    from .cylinder_top_grasp import validate_top_grasp
    validate_top_grasp(config, config_path=config_path)
    settings = config.get("placement", {})
    if (type(settings.get('verify_pickup', False)) is not bool or
            (settings.get('verify_pickup') and (target != 'water bottle' or settings.get('mode') != 'on_top'))):
        raise ValueError('verify_pickup requires an explicit boolean for water bottle on_top')
    mode = settings.get("mode", "inside_box")
    if mode == "inside_box":
        return
    if mode != "on_top":
        raise ValueError("placement.mode must be inside_box or on_top")
    if settings.get("object_geometry") != "upright_cylinder":
        raise ValueError("on_top currently requires upright_cylinder object geometry")
    grasp_settings = config["grasp_preview"]
    minimum_opening = grasp_settings.get("minimum_jaw_opening_m", 0.0)
    soft_limit = grasp_settings["max_jaw_width_m"] * config.get("gripper_rs", {}).get("opening_limit_ratio", .98)
    if not np.isfinite(minimum_opening) or not 0 <= minimum_opening <= soft_limit:
        raise ValueError("minimum jaw opening must be within the gripper soft limit")
    destination = settings.get("destination_label")
    if destination not in config["yolo"]["classes"] or destination.casefold() == target.casefold():
        raise ValueError("on_top requires a separate configured destination_label")
    if settings.get("destination_geometry", "raised_top") not in {"raised_top", "table_region"}:
        raise ValueError("placement.destination_geometry must be raised_top or table_region")
    if 'top_destination' in settings:
        top = settings['top_destination']
        if (settings.get('destination_geometry') != 'table_region' or not isinstance(top, dict)
                or any(not isinstance(top.get(k), str) or not top[k]
                       for k in ('registration', 'scene_config', 'camera_profile'))):
            raise ValueError('top destination requires table_region and explicit registration, scene and camera paths')
    for name in ("surface_fit_tolerance_m", "surface_depth_margin_m", "surface_min_span_m",
                 "landing_margin_m", "release_gap_m", "maximum_release_gap_m"):
        if name not in settings:
            raise ValueError(f"placement.{name} is required")
        value = settings[name]
        if not np.isfinite(value) or value <= 0:
            raise ValueError(f"placement.{name} must be finite and positive")
    release_reserve = settings.get("release_position_reserve_m", 0.0)
    if not np.isfinite(release_reserve) or release_reserve < 0:
        raise ValueError("placement.release_position_reserve_m must be finite and nonnegative")
    if settings.get("automatic_bottle_cycle") is True and (
            target != "water bottle" or (config.get("scene_shape") or {}).get("axisymmetric") is not True
            or release_reserve <= 0):
        raise ValueError("automatic bottle release requires an axisymmetric water profile and a release position reserve")
    displacement = settings.get("retreat_displacement")
    if displacement is not None:
        from .scene_shape import KNOWN_WATER_SCOPE
        vectors = np.asarray(displacement["tool_xy_m"], dtype=float)
        offsets = np.asarray(displacement["pickup_lateral_offsets_m"], dtype=float)
        reserve = displacement["reserve_m"]
        if ((config.get("scene_shape") or {}).get("scope") != KNOWN_WATER_SCOPE
                or vectors.ndim != 2 or vectors.shape[1] != 2 or not np.isfinite(vectors).all()
                or not np.any(np.all(vectors == 0, axis=1))
                or offsets.ndim != 1 or not offsets.size or not np.isfinite(offsets).all()
                or not np.isfinite(reserve) or not 0 < reserve <= .01):
            raise ValueError("retreat displacement requires the known water profile, finite offsets and positive reserve")
    if not 0 < settings["surface_max_tilt_deg"] <= 5:
        raise ValueError("on_top surface tilt must be in (0, 5] degrees")
    minimum_gap = config["scene_clearance"]["minimum_finger_gap_m"]
    if not minimum_gap <= settings["release_gap_m"] <= settings["maximum_release_gap_m"] <= 0.03:
        raise ValueError("on_top release gap must respect clearance and be at most 30 mm")
    extra_gaps = np.asarray(settings.get("release_gap_candidates_m", []), dtype=float)
    if (extra_gaps.ndim != 1 or not np.isfinite(extra_gaps).all()
            or np.any(extra_gaps < settings["release_gap_m"])
            or np.any(extra_gaps > settings["maximum_release_gap_m"])):
        raise ValueError("placement.release_gap_candidates_m must stay within the configured release range")
    yaw = settings.get("release_yaw_deg", 0.0)
    if not np.isfinite(yaw) or abs(yaw) > 180:
        raise ValueError("on_top release yaw must be finite and within 180 degrees")
    if settings.get("retreat_direction", "vertical") not in {"vertical", "approach", "direct"}:
        raise ValueError("on_top retreat direction must be vertical, approach or direct")
    if settings.get("retreat_orientation", "release") not in {"release", "ready"}:
        raise ValueError("on_top retreat orientation must be release or ready")
    orientation = settings.get("transfer_orientation", "ready")
    if orientation not in {"ready", "grasp", "upright_heading"}:
        raise ValueError("on_top transfer orientation must be ready, grasp or upright_heading")
    if "transfer_yaw_deg" in settings:
        heading = settings["transfer_yaw_deg"]
        if orientation != "upright_heading" or not np.isfinite(heading) or abs(heading) > 180:
            raise ValueError("transfer_yaw_deg requires upright_heading and must be finite within 180 degrees")
    if "transfer_xyz_m" in settings:
        xyz = np.asarray(settings["transfer_xyz_m"], dtype=float)
        if xyz.shape != (3,) or not np.isfinite(xyz).all():
            raise ValueError("placement.transfer_xyz_m must contain three finite base-frame coordinates")
    if settings.get("retreat_orientation") == "ready" and settings.get("retreat_direction", "vertical") != "vertical":
        raise ValueError("ready retreat orientation requires vertical withdrawal")


def plan_top_transfer(grasp, ready_pose, settings):
    """Choose a base-frame waypoint; heading changes rotate the held body about world Z."""
    pose = ready_pose.copy()
    if "transfer_xyz_m" in settings:
        pose[:3, 3] = settings["transfer_xyz_m"]
    mode = settings.get("transfer_orientation", "ready")
    if mode in {"grasp", "upright_heading"}:
        pose[:3, :3] = grasp[:3, :3]
    if mode == "upright_heading":
        forward = grasp[:2, 0]
        if np.linalg.norm(forward) < 1e-6:
            raise ValueError("upright transfer heading requires a horizontal tool-X projection")
        turn = np.deg2rad(settings.get("transfer_yaw_deg", 0.0)) - np.arctan2(forward[1], forward[0])
        c, s = np.cos(turn), np.sin(turn)
        pose[:3, :3] = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]]) @ grasp[:3, :3]
    return pose


def observe_upright_target(points, table):
    low, high = np.percentile(points, [1, 99], axis=0)
    center = (low[:2] + high[:2]) / 2
    bottom = float(table.height(center))
    height = float(high[2] - bottom)
    span = float(np.max(high[:2] - low[:2]))
    # On a sloping observed plane, an edge point must be compared with the
    # table at that point, rather than with the table at the object's center.
    local_gaps = points[:, 2] - table.height(points[:, :2])
    contact_gap = float(np.percentile(local_gaps, 1))
    report = {"height_m": height, "horizontal_span_m": span,
              "observed_bottom_above_table_m": contact_gap,
              "center_reference_gap_m": float(low[2] - bottom),
              "table_reference": "per_point_plane"}
    supported = height >= 0.06 and height >= 1.1 * span and abs(contact_gap) <= 0.025
    return low, high, bottom, report, supported


def consistent_target_depth(points, table, minimum_pixels):
    """Reject gross depth inconsistency with the independently fitted solid table.

    Refraction can put target pixels behind the tabletop. Permit only a small
    outlier fraction; never move those points onto the table or synthesize depth.
    The normal supported-object and whole-body checks still run on retained data.
    """
    below = points[:, 2] < table.height(points[:, :2]) - table.reserve_m
    fraction = float(below.mean())
    kept = points[~below]
    accepted = fraction <= .05 and len(kept) >= minimum_pixels
    return (kept if accepted else None), {
        "status": "passed" if accepted else "target_depth_inconsistent_with_table",
        "raw_points": len(points), "below_table_points": int(below.sum()),
        "below_table_fraction": fraction, "maximum_outlier_fraction": .05,
        "table_depth_reserve_m": table.reserve_m, "retained_points": len(kept)}


def upright_cylinder_bounds(points, low, high, bottom, margin):
    center = (low[:2] + high[:2]) / 2
    radial = np.linalg.norm(points[:, :2] - center, axis=1)
    radius = max(float(np.percentile(radial, 99)), float(np.max(high[:2] - low[:2]) / 2)) + margin
    body_low = np.r_[center - radius, bottom - margin]
    body_high = np.r_[center + radius, high[2] + margin]
    report = {"kind": "upright_cylinder", "center_base_xy_m": center.tolist(), "radius_m": radius,
              "observed_radial_coverage": float(np.mean(radial <= radius)), "lateral_margin_m": margin}
    return body_low, body_high, report


def cylinder_radius_profile(points, body, margin, minimum_pixels, *, height_margin=None):
    """Padded horizontal layers of the same observed axisymmetric object.

    Retain the transport cylinder's axis and full radius wherever a layer
    lacks depth. Include neighboring heights in each fit so a shoulder cannot
    disappear at a layer boundary. This only refines finger/object checks;
    transport and landing retain the full enclosing body.
    """
    low, high = body.min(axis=0), body.max(axis=0)
    center = (low[:2] + high[:2]) / 2
    full_radius = float((high[0] - low[0]) / 2)
    height_margin = margin if height_margin is None else max(margin, height_margin)
    edges = np.linspace(low[2], high[2], int(np.ceil((high[2] - low[2]) / .010)) + 1)
    profile = []
    for bottom, top in zip(edges[:-1], edges[1:]):
        layer = points[(points[:, 2] >= bottom - height_margin) & (points[:, 2] <= top + height_margin)]
        radius = full_radius
        # Require evidence across the layer, not just a neighboring cap.
        if (len(layer) >= minimum_pixels and
                layer[:, 2].min() <= bottom + margin and layer[:, 2].max() >= top - margin):
            radius = min(full_radius, float(np.percentile(
                np.linalg.norm(layer[:, :2] - center, axis=1), 99)) + margin)
        profile.append([float(bottom), float(top), radius])
    return np.asarray(profile)


def principal_cylinder_mask(mask):
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8))
    if count <= 1:
        return None, {"raw_pixels": 0, "kept_pixels": 0}
    areas = stats[1:, cv2.CC_STAT_AREA]
    index = int(np.argmax(areas)) + 1
    kept, total = int(areas.max()), int(areas.sum())
    report = {"raw_pixels": total, "kept_pixels": kept, "discarded_pixels": total - kept,
              "dominant_fraction": kept / total}
    # A single solid cylinder must have one dominant visible component. Keep
    # ambiguous substantial fragments as a rejection, not a smaller object.
    return (labels == index if kept / total >= .95 else None), report


def settled_cylinder_envelope(suspended_body, support):
    """Bounds after visual confirmation that the upright can rests on the top.

    Keep the padded transport height and XY bounds. Both ends of the observed
    support height uncertainty are included, rather than treating the release
    gap as part of the standing object's height.
    """
    body = np.asarray(suspended_body).copy()
    low, high = body[:, 2].min(), body[:, 2].max()
    support_lower = float((support.floor_polygon @ support.coefficients[:2] +
                           support.coefficients[2]).min() - support.reserve_m)
    upper = support.rim_z + float(high - low)
    body[:, 2] = np.where(body[:, 2] < (low + high) / 2, support_lower, upper)
    return body, {"reference": "standing_on_observed_support", "requires_visual_placement_check": True,
                  "padded_object_height_m": float(high - low),
                  "lower_base_z_m": support_lower, "upper_top_z_m": upper,
                  "support_depth_reserve_m": support.reserve_m}


@dataclass(frozen=True)
class SupportTop:
    floor_polygon: np.ndarray
    origin: np.ndarray
    axes: np.ndarray
    outer_lo: np.ndarray
    outer_hi: np.ndarray
    coefficients: np.ndarray
    reserve_m: float
    inliers: int
    lateral_margin: float
    rim_margin: float = 0.0
    use_local_plane: bool = False

    @property
    def rim_z(self):
        return float((self.floor_polygon @ self.coefficients[:2] + self.coefficients[2]).max() + self.reserve_m)

    def rim_gap(self, vertices):
        # Same clearance protocol as BoxDrop, representing the entire solid
        # support below its observed top rather than an open container.
        parts = vertices.reshape(-1, 8, 3)
        xy = (parts[:, :, :2] - self.origin) @ self.axes
        lo, hi = xy.min(axis=1), xy.max(axis=1)
        horizontal = np.maximum(self.outer_lo - hi, lo - self.outer_hi).max(axis=1) - self.lateral_margin
        vertical = self.vertical_gap(parts)
        return float(np.maximum(horizontal, vertical).min())

    def vertical_gap(self, vertices):
        points = np.asarray(vertices)
        if self.use_local_plane:
            top = points[..., :2] @ self.coefficients[:2] + self.coefficients[2] + self.reserve_m
            return (points[..., 2] - top).min(axis=-1)
        return points[..., 2].min(axis=-1) - self.rim_z

    def landing_margin(self, vertices):
        return min(cv2.pointPolygonTest(self.floor_polygon, tuple(map(float, p)), True) for p in vertices[:, :2])

    def describe(self):
        return {"polygon_base_xy_m": self.floor_polygon.tolist(), "upper_surface_z_m": self.rim_z,
                "plane_coefficients": self.coefficients.tolist(), "depth_reserve_m": self.reserve_m,
                "inliers": self.inliers, "tilt_deg": float(np.rad2deg(np.arctan(np.linalg.norm(self.coefficients[:2]))))}


def fit_support_top(points, settings, *, diagnostics=None):
    details = {} if diagnostics is None else diagnostics
    points = np.asarray(points, dtype=float)
    points = points[np.isfinite(points).all(axis=1)]
    details.update(depth_points=len(points), maximum_tilt_deg=settings["surface_max_tilt_deg"])
    if len(points) < 120:
        details.update(status="insufficient_surface_depth", required_points=120)
        return None
    rng = np.random.default_rng(29)
    working = points[rng.choice(len(points), min(2400, len(points)), replace=False)]
    center = working[:, :2].mean(axis=0)
    design = np.c_[working[:, :2] - center, np.ones(len(working))]
    tolerance = settings["surface_fit_tolerance_m"]
    slope = np.tan(np.deg2rad(settings["surface_max_tilt_deg"]))
    best = np.zeros(len(working), dtype=bool)
    for _ in range(180):
        indexes = rng.choice(len(working), 3, replace=False)
        if abs(np.linalg.det(design[indexes])) < 0.0001:
            continue
        plane = np.linalg.solve(design[indexes], working[indexes, 2])
        if np.linalg.norm(plane[:2]) > slope:
            continue
        inliers = np.abs(design @ plane - working[:, 2]) <= tolerance
        if inliers.sum() > best.sum():
            best = inliers
    required_inliers = max(100, 0.45 * len(working))
    details.update(sample_points=len(working), inliers=int(best.sum()), required_inliers=required_inliers)
    if best.sum() < required_inliers:
        details["status"] = "insufficient_surface_plane_inliers"
        return None
    plane = np.linalg.lstsq(design[best], working[best, 2], rcond=None)[0]
    details["fitted_tilt_deg"] = float(np.rad2deg(np.arctan(np.linalg.norm(plane[:2]))))
    if np.linalg.norm(plane[:2]) > slope:
        details["status"] = "surface_tilt_exceeded"
        return None
    coefficients = plane.copy()
    coefficients[2] -= center @ plane[:2]
    residual = np.abs(working[:, 2] - design @ plane)
    xy = working[residual <= tolerance, :2]
    lo, hi = np.percentile(xy, [1, 99], axis=0)
    xy = xy[((xy >= lo) & (xy <= hi)).all(axis=1)]
    if len(xy) < 100 or np.any(np.ptp(xy, axis=0) < settings["surface_min_span_m"]):
        details.update(status="insufficient_surface_span", minimum_span_m=settings["surface_min_span_m"])
        return None
    polygon = cv2.convexHull(np.ascontiguousarray(xy, dtype=np.float32)).reshape(-1, 2)
    if cv2.contourArea(polygon) < settings["surface_min_span_m"] ** 2:
        details.update(status="insufficient_surface_area", minimum_area_m2=settings["surface_min_span_m"] ** 2)
        return None
    origin, _, angle = cv2.minAreaRect(polygon)
    angle = np.deg2rad(angle)
    axes = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
    outer = (points[:, :2] - origin) @ axes
    reserve = settings["surface_depth_margin_m"] + float(np.percentile(residual[best], 95))
    details["status"] = "passed"
    return SupportTop(polygon, np.asarray(origin), axes, outer.min(axis=0), outer.max(axis=0),
                      coefficients, reserve, int(best.sum()), settings["surface_depth_margin_m"])


def fit_table_region(mask, frame, base_from_optical, observed, table, settings, diagnostics):
    """Project the visible paper mask onto the independently measured table."""
    depth_error = np.abs(observed[:, 2] - table.height(observed[:, :2]))
    on_table = observed[depth_error <= table.reserve_m + settings["surface_fit_tolerance_m"]]
    diagnostics["coplanar_depth_points"] = len(on_table)
    if len(on_table) < 120 or np.any(np.ptp(on_table[:, :2], axis=0) < settings["surface_min_span_m"]):
        return None
    # Inset the detected boundary and frame edges before back-projection.
    interior = cv2.erode(mask.astype(np.uint8), np.ones((11, 11), np.uint8),
                         borderType=cv2.BORDER_CONSTANT, borderValue=0)
    rows, cols = np.nonzero(interior)
    k = frame.intrinsics
    rays = np.c_[(cols - k[0, 2]) / k[0, 0], (rows - k[1, 2]) / k[1, 1], np.ones(len(rows))]
    directions = rays @ base_from_optical[:3, :3].T
    origin = base_from_optical[:3, 3]
    normal = np.r_[-table.coefficients[:2], 1.]
    cosine = directions @ normal
    facing = cosine < -.05
    distance = (table.height(np.zeros(2)) - origin @ normal) / cosine[facing]
    valid = (distance > .07) & (distance < .65)
    region_points = origin + distance[valid, None] * directions[facing][valid]
    surface = fit_support_top(region_points, settings, diagnostics=diagnostics)
    return replace(surface, reserve_m=max(surface.reserve_m, table.reserve_m),
                   use_local_plane=True) if surface is not None else None


def _maximum_margin_shift(polygon, footprint):
    """Translate a footprint to maximize its minimum distance to a convex top.

    Each inward edge normal gives one linear constraint in dx, dy, margin.
    Enumerate the bounded three-variable program's vertices, then select the
    closest translation on its optimal face. No surface or footprint shrinks.
    """
    polygon = np.asarray(polygon, dtype=float)
    edges = np.roll(polygon, -1, axis=0) - polygon
    lengths = np.linalg.norm(edges, axis=1)
    keep = lengths > 1e-10
    edges, polygon, lengths = edges[keep], polygon[keep], lengths[keep]
    normals = np.c_[-edges[:, 1], edges[:, 0]] / lengths[:, None]
    inward = np.sum(normals * (polygon.mean(axis=0) - polygon), axis=1)
    normals *= np.where(inward >= 0, 1, -1)[:, None]
    gaps = (np.asarray(footprint)[:, :2] @ normals.T).min(axis=0) - np.sum(polygon * normals, axis=1)
    matrix = np.c_[normals, -np.ones(len(normals))]
    triples = np.asarray(list(combinations(range(len(normals)), 3)))
    if not len(triples):
        return np.zeros(2)
    nonsingular = np.abs(np.linalg.det(matrix[triples])) > 1e-10
    triples = triples[nonsingular]
    if not len(triples):
        return np.zeros(2)
    solutions = np.linalg.solve(matrix[triples], -gaps[triples][..., None])[..., 0]
    solutions = solutions[(solutions @ matrix.T >= -gaps - 1e-10).all(axis=1)]
    if not len(solutions):
        return np.zeros(2)
    optimum = solutions[:, 2].max()
    # A nanometre inside the optimal face avoids numerical feasibility noise.
    bounds = optimum - 1e-9 - gaps
    candidates = [np.zeros(2), *solutions[:, :2], *(normals * bounds[:, None])]
    pairs = np.asarray(list(combinations(range(len(normals)), 2)))
    pairs = pairs[np.abs(np.linalg.det(normals[pairs])) > 1e-10]
    if len(pairs):
        candidates.extend(np.linalg.solve(normals[pairs], bounds[pairs][..., None])[..., 0])
    candidates = np.asarray(candidates)
    feasible = candidates[(candidates @ normals.T >= bounds - 1e-10).all(axis=1)]
    return feasible[np.argmin(np.linalg.norm(feasible, axis=1))]


def plan_top_release(grasp, payload, fingers, support, settings, minimum_finger_gap, *,
                     footprint_radius_m=None, footprint_vertices=None, footprint_shifts_xy=None,
                     release_workspace_xy=None):
    release = np.asarray(grasp).copy()
    # A cylinder may turn about world vertical without changing its upright
    # attitude. No extra placement pitch or roll is introduced.
    angle = np.deg2rad(settings.get("release_yaw_deg", 0.0))
    turn = np.array([[np.cos(angle), -np.sin(angle), 0], [np.sin(angle), np.cos(angle), 0], [0, 0, 1]])
    release[:3, :3] = turn @ release[:3, :3]
    rotated = payload @ release[:3, :3].T
    center = (rotated[:, :2].min(axis=0) + rotated[:, :2].max(axis=0)) / 2
    moments = cv2.moments(support.floor_polygon)
    destination = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
    release[:2, 3] = destination - center
    # Optimize the footprint in XY before evaluating the plane at the final
    # location. Z is independent of the XY landing score.
    release[2, 3] = 0.0
    landed = rotated + release[:3, 3]
    centering = None
    displaced_margin = None
    if footprint_vertices is not None:
        landed_footprint = np.asarray(footprint_vertices) @ release[:3,:3].T + release[:3,3]
        margin = support.landing_margin(landed_footprint)
        if support.use_local_plane or margin < settings["landing_margin_m"]:
            shift = _maximum_margin_shift(support.floor_polygon, landed_footprint)
            shifted = landed_footprint.copy()
            shifted[:, :2] += shift
            optimized_margin = support.landing_margin(shifted)
            if optimized_margin > margin:
                centering = {"method": "maximum_minimum_edge_distance", "shift_xy_m": shift.tolist(),
                             "centroid_margin_m": margin, "optimized_margin_m": optimized_margin}
                release[:2, 3] += shift
                landed_footprint = shifted
                margin = optimized_margin
        bias = np.zeros(2)
        if footprint_shifts_xy is not None:
            displaced = (landed_footprint[:, None, :] + np.c_[footprint_shifts_xy,
                         np.zeros(len(footprint_shifts_xy))]).reshape(-1, 3)
            shift = _maximum_margin_shift(support.floor_polygon, displaced)
            # Move toward the best displaced landing while preserving the
            # minimum initial footprint margin.
            lo, hi = 0., 1.
            change = np.r_[shift, 0.]
            for _ in range(14):
                fraction = (lo + hi) / 2
                if support.landing_margin(landed_footprint + fraction * change) >= settings["landing_margin_m"]:
                    lo = fraction
                else:
                    hi = fraction
            bias = lo * shift
            margin = support.landing_margin(landed_footprint + np.r_[bias, 0.])
            displaced_margin = support.landing_margin(displaced + np.r_[bias, 0.])
            release[:2, 3] += bias
            centering = {**(centering or {}), "displacement_bias_xy_m": bias.tolist()}
        if release_workspace_xy is not None:
            bounded = np.clip(release[:2, 3], *release_workspace_xy)
            correction = bounded - release[:2, 3]
            release[:2, 3] = bounded
            translation = np.r_[bias + correction, 0.]
            margin = support.landing_margin(landed_footprint + translation)
            if footprint_shifts_xy is not None:
                displaced_margin = support.landing_margin(displaced + translation)
            centering = {**(centering or {}), "workspace_correction_xy_m": correction.tolist()}
    elif footprint_radius_m is None:
        margin = support.landing_margin(landed)
    else:
        # A circumscribed polygon bounds the circular footprint for any yaw.
        # The enclosing cuboid remains in use for transport collision checks.
        center_xy = (landed[:, :2].min(axis=0) + landed[:, :2].max(axis=0)) / 2
        angles = np.arange(32) * (2 * np.pi / 32)
        ring = center_xy + footprint_radius_m / np.cos(np.pi / 32) * np.c_[np.cos(angles), np.sin(angles)]
        margin = support.landing_margin(np.c_[ring, np.zeros(len(ring))])
    carried = rotated + release[:3, 3]
    finger_points = fingers @ release[:3, :3].T + release[:3, 3]
    release[2, 3] = max(settings["release_gap_m"] - support.vertical_gap(carried),
                        minimum_finger_gap - support.vertical_gap(finger_points))
    gap = float(support.vertical_gap(rotated + release[:3, 3]))
    status = ("target_footprint_outside_support" if margin < settings["landing_margin_m"] else
              "release_too_high_above_support" if gap > settings["maximum_release_gap_m"] + 1e-9 else "passed")
    return release, {"status": status, "landing_margin_m": margin, "release_gap_m": gap,
                     "landing_centering": centering,
                     "displaced_landing_margin_m": displaced_margin,
                     "upright_attitude_preserved": bool(np.allclose(release[2, :3], grasp[2, :3])),
                     "release_yaw_deg": settings.get("release_yaw_deg", 0.0)}
