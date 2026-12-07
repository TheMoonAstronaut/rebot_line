"""Preflight an upright object onto an observed solid box top."""

from dataclasses import replace
from itertools import product
from types import SimpleNamespace

import cv2
import numpy as np

from .depth_clearance import (DepthClearance, _corners, _rs_finger_sweep_vertices, _span_bounds,
                              fit_table, points_in_base)
from .grasp_preview import check_ik, grasp_sections, preview_grasp_instance
from .cylinder_top_grasp import lid_grasp_candidates, preview_lid_grasp
from .support_surface import (consistent_target_depth, cylinder_radius_profile, fit_support_top, fit_table_region, observe_upright_target, plan_top_release, plan_top_transfer, principal_cylinder_mask,
                              settled_cylinder_envelope, upright_cylinder_bounds, validate_placement)
from ...perception.observe import read_config
from ...ready_motion import JointPath
from ...payload_gravity import check_payload_path
from .lift_sequence import LiftLeg
from .scene_shape import (KNOWN_WATER_SCOPE, load_scene_shape, match_scene_shape, convex_layers,
                          transform_layers, convex_layer_gap, oriented_convex_layer_gap)


def open_finger_envelope(clearance, opening_m):
    sweeps = _rs_finger_sweep_vertices(clearance.pose.model, clearance.arm["wrist_frame"],
                                      clearance.urdf, opening_m, ("pla",))
    return np.concatenate([_corners(lo, hi) for side in sweeps
                           for lo, hi in _span_bounds(side[len(side) // 2:])])


def check_carried_upright(kinematics, legs, grasp, maximum_tilt_deg=1.0):
    up_tcp = grasp[:3, :3].T @ np.array([0., 0., 1.])
    maximum, limiting = 0.0, None
    for name in ("lift", "transfer", "lower"):
        for q in legs[name].path.points:
            up = kinematics.fk(q)[:3, :3] @ up_tcp
            tilt = float(np.rad2deg(np.arccos(np.clip(up[2], -1., 1.))))
            if tilt > maximum:
                maximum, limiting = tilt, name
    return {"status": "passed" if maximum <= maximum_tilt_deg else "carried_body_tilt_exceeded",
            "maximum_bottle_tilt_deg": maximum, "allowed_tilt_deg": maximum_tilt_deg,
            "limiting_stage": limiting}


def _body_clearance(clearance, legs, body, envelopes, *, cylinder_radius_m=None, profile=None,
                    convex_profile=None, swept=False):
    lo, hi = body.min(axis=0), body.max(axis=0)
    center = (lo[:2] + hi[:2]) / 2

    def gap_at(q, pad):
        pose = clearance.pose.fk(q)
        parts = (envelope @ pose[:3, :3].T + pose[:3, 3]).reshape(-1, 8, 3)
        part_lo, part_hi = parts.min(axis=1) - pad, parts.max(axis=1) + pad
        if convex_profile is not None:
            coarse = np.maximum(lo - part_hi, part_lo - hi).max(axis=1)
            near = coarse < clearance.margin
            if near.any():
                detail = convex_layer_gap(part_lo[near], part_hi[near], convex_profile)
                if detail < clearance.margin:
                    detail = oriented_convex_layer_gap(parts[near], convex_profile,
                        pad_m=pad, required_gap_m=clearance.margin)
                return min(float(coarse[~near].min(initial=np.inf)), detail)
            return float(coarse.min())
        if cylinder_radius_m is None:
            return float(np.maximum(lo - part_hi, part_lo - hi).max(axis=1).min())
        # The padded cylinder avoids treating the empty rectangular corners as solid.
        delta = np.maximum(np.maximum(part_lo[:, :2] - center, center - part_hi[:, :2]), 0)
        layers = np.asarray([[lo[2], hi[2], cylinder_radius_m]]) if profile is None else profile
        radial_gap = np.linalg.norm(delta, axis=1)[:, None] - layers[:, 2]
        vertical_gap = np.maximum(layers[:, 0] - part_hi[:, 2, None], part_lo[:, 2, None] - layers[:, 1])
        return float(np.maximum(radial_gap, vertical_gap).min())

    def swept_gap(start, end, half_arc):
        midpoint = (start + end) / 2
        gap = gap_at(midpoint, half_arc)
        if gap >= clearance.margin or half_arc <= .000025:
            return gap
        # Tighten the bound on a close segment without changing its motion.
        midpoint_gap = gap_at(midpoint, 0.)
        if midpoint_gap < clearance.margin:
            return midpoint_gap
        left = swept_gap(start, midpoint, half_arc / 2)
        return left if left < clearance.margin else min(left, swept_gap(midpoint, end, half_arc / 2))

    stage_gaps = {}
    for name, envelope in envelopes.items():
        points = legs[name].path.points
        gaps = (gap_at(q, 0.) for q in points)
        if swept:
            # Half the sum of the joint arcs bounds each vertex's distance
            # from its midpoint on this commanded joint segment.
            arcs = np.abs(np.diff(points, axis=0)) @ clearance.pose.wrist_sweep_radii(envelope)
            gaps = (swept_gap(start, end, arc / 2) for start, end, arc in zip(points[:-1], points[1:], arcs, strict=True))
        stage_gaps[name] = min(gaps)
    limiting = min(stage_gaps, key=stage_gaps.get)
    minimum = stage_gaps[limiting]
    return {"status": "passed" if minimum >= clearance.margin else "collision",
            "minimum_gap_m": minimum, "required_gap_m": clearance.margin,
            "limiting_stage": limiting, "stage_gaps_m": stage_gaps}


def placed_body_clearance(clearance, legs, body, open_fingers, *, cylinder_radius_m=None, profile=None,
                          convex_profile=None, swept=False, lift_end=None):
    envelopes = {"retreat": open_fingers, "return_to_mechanical_zero": clearance.fingers}
    if lift_end is not None:
        retreat = legs["retreat"].path
        legs = {**legs, "retreat": LiftLeg(JointPath(retreat.points[:lift_end + 1], retreat.period_s), None),
                "clear_support_to_ready": LiftLeg(JointPath(retreat.points[lift_end:], retreat.period_s), None)}
        envelopes = {"retreat": open_fingers, "clear_support_to_ready": open_fingers,
                     "return_to_mechanical_zero": clearance.fingers}
    check = _body_clearance(clearance, legs, body,
        envelopes,
        cylinder_radius_m=cylinder_radius_m, profile=profile, convex_profile=convex_profile, swept=swept)
    check["minimum_placed_object_gap_m"] = check.pop("minimum_gap_m")
    if lift_end is not None:
        check["minimum_release_to_lift_gap_m"] = check["stage_gaps_m"]["retreat"]
    if check["status"] != "passed":
        check["status"] = "placed_object_retreat_collision"
    return check


def shifted_bottle_envelope(body, layers, shifts):
    """Bound the union of settled bottle positions for a set of XY shifts."""
    body = (body[:, None, :] + np.c_[shifts, np.zeros(len(shifts))]).reshape(-1, 3)
    expanded = []
    for layer in layers:
        shifted = (np.asarray(layer["polygon"])[:, None, :] + shifts[None, :, :]).reshape(-1, 2)
        expanded.append({**layer, "polygon": cv2.convexHull(shifted.astype(np.float32)).reshape(-1, 2)})
    return body, expanded


def release_displacements(release, offsets_tool_xy, reserve):
    heading = release[:2, 0]
    x, y = heading / np.linalg.norm(heading)
    rotation = np.array([[x, -y], [y, x]])
    corners = np.array(list(product((-reserve, reserve), repeat=2)))
    return ((offsets_tool_xy[:, None, :] + corners) @ rotation.T).reshape(-1, 2)


def check_observed_bottle_retreat(geometry, trajectory, kinematics, offsets_xy, reserve, *, start_q=None):
    """Check the original retreat and zero return against the observed bottle."""
    offsets = np.asarray(offsets_xy, dtype=float)
    if (offsets.ndim != 2 or offsets.shape[1] != 2 or not len(offsets)
            or not np.isfinite(offsets).all() or not np.isfinite(reserve) or reserve < 0):
        raise ValueError("invalid bottle position bounds for retreat")
    low = offsets.min(axis=0) - reserve
    high = offsets.max(axis=0) + reserve
    shifts = np.array([[x, y] for x in (low[0], high[0]) for y in (low[1], high[1])])
    body, layers = shifted_bottle_envelope(np.asarray(geometry["body"]), geometry["layers"], shifts)
    legs = {
        name: LiftLeg(JointPath(trajectory[name]["points"], trajectory[name]["period_s"]), None)
        for name in ("retreat", "return_to_mechanical_zero")
    }
    lift_end = geometry.get("lift_end_index")
    if start_q is not None and geometry.get("swept"):
        leg = legs["retreat"]
        legs["retreat"] = LiftLeg(JointPath(np.vstack((start_q, leg.path.points)), leg.path.period_s), None)
        if lift_end is not None:
            lift_end += 1
    clearance = SimpleNamespace(pose=kinematics, fingers=np.asarray(geometry["return_fingers"]),
                                margin=geometry["required_gap_m"])
    return placed_body_clearance(clearance, legs, body, np.asarray(geometry["open_fingers"]),
                                 convex_profile=layers, swept=geometry.get("swept", False), lift_end=lift_end)


def pickup_body_clearance(clearance, legs, body, open_fingers, radius, *, profile=None, convex_profile=None):
    check = _body_clearance(clearance, legs, body,
        {"pregrasp": open_fingers, "grasp": open_fingers}, cylinder_radius_m=radius, profile=profile, convex_profile=convex_profile)
    check["minimum_target_gap_m"] = check.pop("minimum_gap_m")
    if check["status"] != "passed":
        check["status"] = "target_approach_collision"
    return check


def prepare_surface_place(observer, target, config, wrc_config, *, held_q=None, save_capture=None,
                          sample=None, detections=None):
    from .pick_place_preflight import plan_sdk_legs
    import pinocchio as pin

    values = read_config(config)
    validate_placement(values, target, config_path=config)
    settings, scene, timing = values["placement"], values["scene_clearance"], values["pick_place_preflight"]
    destination_geometry = settings.get("destination_geometry", "raised_top")
    table_region = destination_geometry == "table_region"
    external_top = settings.get('top_destination')
    top_detector = None
    if external_top:
        from .top_destination import destination_detector
        top_detector = destination_detector(config, external_top)
    replay = observer.replay is not None
    if sample is None:
        sample = observer.capture_replay() if replay else observer.capture_live()
    if save_capture is not None:
        observer.save_live_capture(save_capture, sample)
    result = {"source": "rgbd_replay" if replay else "live_d405", "frame_t_s": sample.frame.frame_t_s,
              "skill": "wrist_pick_and_place", "target": target, "placement_mode": "on_top",
              "destination": settings["destination_label"], "destination_geometry": destination_geometry,
              "stages": [], "observation_fallback": {"eligible": False}}
    if sample.joints_rad is None or sample.base_from_optical is None:
        return {**result, "status": "static_rgbd_pose_unavailable", "cause": sample.base_status}, {}
    start = sample.joints_rad if replay and held_q is None else held_q
    if start is None or np.max(np.abs(sample.joints_rad - start)) > 0.015:
        return {**result, "status": "live_pose_differs_from_arm_hold"}, {}
    if detections is None:
        detections = observer.detector.detect(sample.frame.bgr)
    from ...perception.destination_search import detect_with_target_search
    detections, result['target_search'] = detect_with_target_search(
        observer.detector, sample.frame.bgr, values, target, detections=detections)
    objects = [d for d in detections if d.label.casefold() == target.casefold()]
    supports = [d for d in detections if d.label.casefold() == settings["destination_label"].casefold()]
    if len(objects) != 1 or (not external_top and len(supports) != 1):
        return {**result, "status": "unique_target_and_support_required", "target_matches": len(objects),
                "support_matches": len(supports)}, {}
    obj = objects[0]
    destination = None if external_top else supports[0]
    destination_mask = np.zeros_like(obj.mask) if destination is None else destination.mask
    cleaned, cleanup = principal_cylinder_mask(obj.mask)
    result["target_mask_cleanup"] = cleanup
    if cleaned is None:
        return {**result, "status": "ambiguous_fragmented_cylinder_mask"}, {}
    obj = replace(obj, mask=cleaned)
    clearance = DepthClearance(observer, sample, (obj.mask, destination_mask), wrc_config, scene)
    sample = clearance.sample
    support_points = points_in_base(sample, destination_mask, observer.limits)
    object_points = points_in_base(sample, obj.mask, observer.limits)
    if len(object_points) < observer.limits.minimum_pixels:
        return {**result, "status": "insufficient_target_depth"}, {}
    low, high = np.percentile(object_points, [1, 99], axis=0)
    center = (low[:2] + high[:2]) / 2
    table = fit_table(clearance.background, center, clearance.nominal_z, clearance.margin)
    if table is None:
        return {**result, "status": "table_plane_unavailable"}, {}
    support_diagnostics = {}
    if external_top:
        if not table_region:
            return {**result, 'status': 'top_destination_requires_table_region'}, {}
        from .top_destination import observe_top_destination
        try:
            surface, top_report = observe_top_destination(config, external_top, settings, wrc_config,
                                                          replay=replay, save_capture=save_capture,
                                                          detector=top_detector)
        except (ValueError, OSError, KeyError) as exc:
            return {**result, 'status': 'top_destination_unavailable', 'cause': str(exc)}, {}
        result['top_destination'] = top_report
        result['frame_t_s'] = min(result['frame_t_s'], top_report['frame_t_s'])
    elif table_region:
        surface = fit_table_region(destination.mask & ~clearance.finger_depth_mask, sample.frame,
                                   sample.base_from_optical, support_points, table, settings, support_diagnostics)
    else:
        surface = fit_support_top(support_points, settings, diagnostics=support_diagnostics)
    if surface is None:
        return {**result, "status": "flat_support_surface_unavailable", "support_diagnostics": support_diagnostics}, {}
    if (values.get("scene_shape") or {}).get("scope") == KNOWN_WATER_SCOPE:
        surface = replace(surface, use_local_plane=True)
    result["support_surface"] = {**surface.describe(), "confidence": top_report['confidence'] if external_top else destination.confidence,
                                 'geometry_source': 'top_RGB_and_independent_table_height' if external_top else 'wrist_RGBD'}
    release_workspace_xy = None
    if table_region:
        polygon = surface.floor_polygon
        above = points_in_base(sample, np.ones_like(destination_mask), observer.limits)
        above = above[above[:, 2] - (above[:, :2] @ surface.coefficients[:2] + surface.coefficients[2])
                      > surface.reserve_m + .010]
        inside = sum(cv2.pointPolygonTest(polygon, tuple(map(float, p)), False) >= 0 for p in above[:, :2])
        from .top_destination import region_occupancy
        occupancy, empty = region_occupancy(inside, top_report if external_top else None)
        result["table_region_check"] = {**support_diagnostics, **occupancy}
        if not empty:
            return {**result, "status": "table_region_occupied_or_occluded"}, {}
        workspace = read_config(wrc_config)["safety"]["workspace"]
        release_workspace_xy = (np.asarray(workspace["min"][:2]) + clearance.margin,
                                np.asarray(workspace["max"][:2]) - clearance.margin)
    sections = footprint = shape_info = None
    current_lid_points = None
    if values.get('scene_shape') is not None:
        try:
            shape=load_scene_shape(values,config,target,live=not replay)
            sections,current_lid_points,constraint=lid_grasp_candidates(observer,sample,obj,object_points,values['cylinder_top_grasp'])
            if not sections and constraint["status"] == "can_lid_plane_unavailable" and shape[1].get("scope") == KNOWN_WATER_SCOPE:
                from ...perception.blue_cap import find_blue_cap

                initial = constraint
                band = object_points[object_points[:, 2] >= high[2] - .012]
                try:
                    _, cap_diagnostics, face = find_blue_cap(sample, np.median(band, axis=0),
                                                             mask=obj.mask, height_band_m=.018, return_face=True)
                except ValueError as exc:
                    constraint["opaque_cap_face_rejection"] = str(exc)
                else:
                    sections,current_lid_points,constraint=lid_grasp_candidates(
                        observer, sample, obj, object_points, values['cylinder_top_grasp'], cap_face=face)
                    constraint["original_lid_fit"] = initial["lid_fit_diagnostics"]
                    constraint["opaque_cap_face"] = cap_diagnostics
            result['grasp_constraint']=constraint
            if not sections:return {**result,'status':constraint['status']},{}
            lid_center = np.asarray(constraint["center_base_xyz_m"])
            if shape[1].get("scope") == KNOWN_WATER_SCOPE:
                from ...perception.blue_cap import find_blue_cap
                cap, _ = find_blue_cap(sample, lid_center, mask=obj.mask, height_band_m=.008)
                if np.linalg.norm(cap - lid_center) > .005:
                    raise ValueError("fitted lid and observed blue cap disagree")
            object_points,body_low,body_high,footprint,shape_info=match_scene_shape(
                shape, sample, obj, lid_center, live=not replay, table=table)
            result['scene_shape']=shape_info
            result['target_depth_consistency']={'status':'verified_silhouette_outer_body','lid_source':'fresh_rgbd'}
        except (ValueError,OSError,KeyError) as exc:
            return {**result,'status':'scene_shape_validation_failed','cause':str(exc)},{}
    else:
        object_points, consistency = consistent_target_depth(object_points, table, observer.limits.minimum_pixels)
        result["target_depth_consistency"] = consistency
        if object_points is None:
            return {**result, "status": consistency["status"]}, {}
    low, high, bottom, upright, supported = observe_upright_target(object_points, table)
    result["upright_observation"] = upright
    if not supported:
        return {**result, "status": "upright_supported_target_not_confirmed"}, {}
    if not table_region and surface.rim_z <= bottom + 0.005:
        return {**result, "status": "support_top_not_above_table"}, {}
    # For the configured upright cylinder, the visible lid and sides provide
    # its lateral extent. Apply the normal depth margin; the horizontal-object
    # unseen-underside padding is not an isotropic increase in the can diameter.
    # Include the unseen bottom at the independently observed table height.
    if shape_info is None:
        body_low, body_high, geometry = upright_cylinder_bounds(object_points, low, high, bottom, clearance.margin)
    else:geometry=shape_info
    result["carried_geometry"] = geometry
    body = _corners(body_low, body_high)
    result["finger_depth_exclusion"] = {"removed_pixels": int(clearance.finger_depth_mask.sum()),
        "target_overlap_pixels": int((clearance.finger_depth_mask & obj.mask).sum()),
        "box_overlap_pixels": int((clearance.finger_depth_mask & destination_mask).sum())}
    ready = read_config(observer.arm_profile)["ready_pose"]
    ready_pose = np.eye(4)
    ready_pose[:3, :3] = pin.rpy.rpyToMatrix(np.asarray(ready["rpy_rad"], dtype=float))
    ready_pose[:3, 3] = ready["xyz_m"]
    failures = []
    top_settings = values.get("cylinder_top_grasp")
    if sections is not None:
        lid_points = current_lid_points if shape_info['scope'] == KNOWN_WATER_SCOPE else object_points
    elif top_settings is not None:
        sections, lid_points, constraint = lid_grasp_candidates(observer, sample, obj, object_points, top_settings)
        result["grasp_constraint"] = constraint
        if not sections:
            return {**result, "status": constraint["status"]}, {}
    else:
        sections = grasp_sections(observer, obj)
    height_margin = max(clearance.margin,
        result.get("grasp_constraint", {}).get("lid_plane", {}).get("depth_reserve_m", 0.0))
    profile = cylinder_radius_profile(object_points, body, clearance.margin,
        observer.limits.minimum_pixels, height_margin=height_margin)
    convex_profile=(convex_layers(object_points,body_low,body_high,shape[1]['voxel_m'],shape_info['lateral_margin_m'],height_margin)
                    if shape_info is not None else None)
    result["object_radius_profile"] = {"axis_base_xy_m": geometry["center_base_xy_m"],
        "layers_z_min_z_max_radius_m": profile.tolist(), "depth_margin_m": clearance.margin,
        "height_margin_m": height_margin, "missing_depth_fallback_radius_m": geometry["radius_m"]}
    landing_settings = settings
    if shape_info and shape_info["scope"] == KNOWN_WATER_SCOPE:
        # Leave room for the already measured registration spread before
        # committing to a grasp. Actual placement still uses a fresh estimate.
        release_reserve = settings.get("release_position_reserve_m", 0.0)
        landing_settings = {**settings, "landing_margin_m":
                            settings["landing_margin_m"] + shape_info["cap_position_reserve_m"] + release_reserve}
        result["release_position_reserve_m"] = release_reserve
        result["required_planned_landing_margin_m"] = landing_settings["landing_margin_m"]
    shift_settings = settings.get("retreat_displacement")
    if shift_settings:
        drift_offsets = np.asarray(shift_settings["tool_xy_m"], dtype=float)
        drift_reserve = shift_settings["reserve_m"]
        result["retreat_displacement"] = shift_settings
        # The explicit displaced footprint replaces the extra registration
        # allowance used by the centered release. Keep measurement uncertainty.
        landing_settings = {**settings, "landing_margin_m":
                            settings["landing_margin_m"] + shape_info["cap_position_reserve_m"]}
        result["required_planned_landing_margin_m"] = landing_settings["landing_margin_m"]
    cfg = observer.gripper_rs_config
    # The smallest position still accepted by the fully-open feedback gate.
    max_width = float(observer.grasp_preview_config["max_jaw_width_m"])
    opening_tolerance = max_width * float(cfg.get("arrival_error_rad", .12)) / float(cfg.get("open_angle_rad", 5.0))
    open_fingers = open_finger_envelope(clearance, max_width * float(cfg.get("opening_limit_ratio", .98))
                                       - opening_tolerance)
    lateral_offsets = shift_settings["pickup_lateral_offsets_m"] if shift_settings else (0.0,)
    for section in sections:
        for insertion, lateral in product(scene["insertion_candidates_m"], lateral_offsets):
            if top_settings is not None:
                grasp_report = preview_lid_grasp(observer, sample, obj, section, lid_points, float(insertion),
                                                lateral_offset_m=float(lateral))
            else:
                grasp_report = preview_grasp_instance(observer, sample, obj, insertion_m=float(insertion),
                    approach_tilt_ratio=float(timing["approach_tilt_ratio"]),
                    finger_depth_mask=clearance.finger_depth_mask, section=section)
            attempt = {"candidate": section.describe(), "insertion_m": insertion, "lateral_grasp_offset_m": lateral,
                       "status": grasp_report["status"]}
            attempt["grasp_width"] = {k: grasp_report[k] for k in (
                "jaw_width_m", "jaw_centered_span_m", "required_jaw_opening_m", "jaw_opening_limit_m")
                if k in grasp_report}
            failures.append(attempt)
            if grasp_report["status"] != "ik_preview_ready":
                if shift_settings or grasp_report["status"] == "ik_unreachable":
                    continue
                break
            grasp = np.asarray(grasp_report["grasp_base_matrix"])
            try:
                transfer_pose = plan_top_transfer(grasp, ready_pose, settings)
            except ValueError as exc:
                attempt.update(status="transfer_pose_unavailable", cause=str(exc))
                continue
            payload = (body - grasp[:3, 3]) @ grasp[:3, :3]
            footprint_local=(np.c_[footprint,np.full(len(footprint),body_low[2])]-grasp[:3,3])@grasp[:3,:3] if footprint is not None else None
            def release_candidate(yaw, release_gap):
                shifts = None
                if shift_settings:
                    angle = np.deg2rad(yaw)
                    rotation = np.array([[np.cos(angle), -np.sin(angle)], [np.sin(angle), np.cos(angle)]])
                    pose = grasp.copy()
                    pose[:2, :3] = rotation @ pose[:2, :3]
                    shifts = release_displacements(pose, drift_offsets, drift_reserve)
                return plan_top_release(grasp, payload, clearance.fingers, surface,
                    {**landing_settings, "release_yaw_deg": yaw, "release_gap_m": release_gap}, clearance.minimum_gap,
                    footprint_radius_m=geometry["radius_m"], footprint_vertices=footprint_local,
                    footprint_shifts_xy=shifts, release_workspace_xy=release_workspace_xy)

            default_yaw = settings.get("release_yaw_deg", 0)
            default_gap = settings["release_gap_m"]
            release, placement = release_candidate(default_yaw, default_gap)
            if footprint_local is not None:
                yaws = dict.fromkeys((default_yaw, *timing["release_yaw_offsets_deg"]))
                alternatives = [(release, placement)]
                alternatives.extend(release_candidate(yaw, default_gap) for yaw in yaws if yaw != default_yaw)
                release, placement = max(alternatives, key=lambda pair: pair[1]["landing_margin_m"])
                if shift_settings:
                    # The settled bottle's vertical envelope is independent of
                    # release height. Reuse each yaw's landing fit as we raise it.
                    approved = []
                    height_candidates = sorted(set((default_gap, *settings.get("release_gap_candidates_m", ()))))
                    for candidate, assessment in alternatives:
                        if assessment["status"] != "passed":
                            continue
                        if assessment["displaced_landing_margin_m"] <= shape_info["cap_position_reserve_m"]:
                            assessment["status"] = "displaced_footprint_not_supported"
                            continue
                        placed = payload @ candidate[:3, :3].T + candidate[:3, 3]
                        settled, _ = settled_cylinder_envelope(placed, surface)
                        layers = transform_layers(convex_profile, grasp, candidate,
                            settled[:, 2].min() - body_low[2], settled[:, 2].max() - body_high[2])
                        shifts = release_displacements(candidate, drift_offsets, drift_reserve)
                        _, displaced = shifted_bottle_envelope(settled, layers, shifts)
                        fingers = (open_fingers @ candidate[:3, :3].T + candidate[:3, 3]).reshape(-1, 8, 3)
                        lo, hi = fingers.min(axis=1), fingers.max(axis=1)
                        clearance_trials = []
                        for height in height_candidates:
                            if height > settings["maximum_release_gap_m"]:
                                continue
                            dz = max(0., height - assessment["release_gap_m"])
                            delta = np.array([0., 0., dz])
                            gap = convex_layer_gap(lo + delta, hi + delta, displaced)
                            if gap < clearance.margin:
                                gap = oriented_convex_layer_gap(fingers+delta, displaced,
                                    required_gap_m=clearance.margin)
                            clearance_trials.append({"release_gap_m": assessment["release_gap_m"] + dz,
                                                     "displaced_release_gap_m": gap})
                            if gap >= clearance.margin:
                                raised = candidate.copy()
                                raised[:3, 3] += delta
                                approved.append((raised, {**assessment, **clearance_trials[-1]}))
                        assessment["release_height_candidates"] = clearance_trials
                        assessment["displaced_release_gap_m"] = clearance_trials[0]["displaced_release_gap_m"]
                    if not approved:
                        attempt.update(placement)
                        if placement["status"] == "passed":
                            attempt["status"] = "release_start_clearance_insufficient"
                            attempt["release_candidates"] = [p for _, p in alternatives]
                        continue
                    alternatives = approved
                    release, placement = max(alternatives, key=lambda pair: pair[1]["landing_margin_m"])
                if settings.get("prefer_neutral_joint5") is True:
                    evaluated = []
                    for candidate, assessment in alternatives:
                        if assessment["status"] != "passed":
                            continue
                        endpoints = check_ik(observer.arm_profile, np.asarray(grasp_report["grasp_joints_rad"]),
                                             transfer_pose.copy(), candidate.copy(), allow_parallel_flip=False)
                        if endpoints["status"] == "ik_preview_ready":
                            wrist = endpoints["grasp_joints_rad"][4]
                            height = round(assessment["release_gap_m"], 6) if shift_settings else 0.
                            evaluated.append((height, abs(wrist), -assessment["landing_margin_m"], candidate, assessment))
                    if evaluated:
                        _, _, _, release, placement = min(evaluated, key=lambda row: row[:3])
            attempt.update(placement)
            if placement["status"] != "passed":
                continue
            lift = grasp.copy()
            # Clear the observed solid support before translating toward it.
            # A fixed short lift can sweep a tall object's bottom through the
            # box even when both transfer endpoints are collision-free.
            pickup_lift=max(float(timing["pickup_lift_m"]),
                surface.rim_z+clearance.minimum_gap+clearance.margin-body_low[2])
            lift[2, 3] += pickup_lift
            attempt['pickup_lift_m']=pickup_lift
            placed_body = payload @ release[:3, :3].T + release[:3, 3]
            settled_body, settled_report = settled_cylinder_envelope(placed_body, surface)
            clear_pose = release.copy()
            if settings.get("retreat_orientation", "release") == "ready":
                clear_pose[:3, :3] = ready_pose[:3, :3]
            lowest = float((open_fingers @ clear_pose[:3, :3].T)[:, 2].min())
            direction = settings.get("retreat_direction", "vertical")
            if direction == "direct":
                clear_pose = ready_pose.copy()
            elif direction == "approach":
                clear_pose[:3, 3] -= release[:3, 0] * float(observer.grasp_preview_config["pregrasp_offset_m"])
            else:
                clear_pose[2, 3] = max(release[2, 3] + 0.010,
                                        settled_body[:, 2].max() + clearance.minimum_gap - lowest)
            attempt["release_z_m"] = float(release[2, 3])
            attempt["retreat_clear_z_m"] = float(clear_pose[2, 3])
            goals = (("pregrasp", grasp_report["pregrasp_base_matrix"], timing["pregrasp_duration_s"]),
                     ("grasp", grasp, timing["grasp_duration_s"]),
                     ("lift", lift, timing["pickup_lift_duration_s"]),
                     ("transfer", transfer_pose, timing["lift_to_ready_duration_s"]),
                     ("lower", release, timing["release_duration_s"]),
                     ("retreat", clear_pose, timing["return_to_ready_duration_s"]))
            if direction != "direct":
                goals += (("clear_support_to_ready", ready_pose, timing["return_to_ready_duration_s"]),)
            checks, legs = plan_sdk_legs(observer.arm_profile, wrc_config, start, goals, empty_return=True)
            result["stages"] = checks[:len(goals) + 1]
            if checks[-1]["status"] != "passed":
                attempt.update(status="trajectory_preflight_rejected", last_stage=checks[-1])
                continue
            lift_end = None
            if direction != "direct":
                first, second = legs["retreat"], legs.pop("clear_support_to_ready")
                if shift_settings:
                    lift_end = len(first.path.points) - 1
                legs["retreat"] = LiftLeg(JointPath(np.vstack((first.path.points, second.path.points[1:])),
                                                     max(first.path.period_s, second.path.period_s)), first.guard)
            upright_check = None
            if settings.get("transfer_orientation") == "upright_heading":
                upright_check = check_carried_upright(clearance.pose, legs, grasp)
                attempt["carried_upright"] = upright_check
                if upright_check["status"] != "passed":
                    attempt["status"] = upright_check["status"]
                    continue
            payload_info = None
            if values.get("payload") is not None:
                center_tcp = ((body_low + body_high) / 2 - grasp[:3, 3]) @ grasp[:3, :3]
                payload_info = {**values["payload"], "center_tcp_m": center_tcp.tolist(),
                                "center_source": "observed_upright_bounds_midpoint"}
                effort = check_payload_path(clearance.pose.model, clearance.arm["wrist_frame"], payload_info, legs)
                attempt["payload_effort"] = effort
                if effort["status"] != "passed":
                    attempt["status"] = effort["status"]
                    continue
            if top_settings is not None:
                pick_opening = grasp_report["required_jaw_opening_m"] - opening_tolerance
                pickup_check = pickup_body_clearance(clearance, legs, body,
                    open_finger_envelope(clearance, pick_opening), geometry["radius_m"], profile=profile,convex_profile=convex_profile)
                attempt["pickup_object_clearance"] = pickup_check
                if pickup_check["status"] != "passed":
                    attempt["status"] = pickup_check["status"]
                    continue
            placed_profile = profile.copy()
            placed_profile[:, 0] += settled_body[:, 2].min() - body_low[2]
            placed_profile[:, 1] += settled_body[:, 2].max() - body_high[2]
            settled_layers = None
            if convex_profile is not None:
                settled_layers = transform_layers(convex_profile, grasp, release,
                    settled_body[:, 2].min() - body_low[2], settled_body[:, 2].max() - body_high[2])
            retreat_body, retreat_layers = settled_body, settled_layers
            if shift_settings:
                shifts = release_displacements(release, drift_offsets, drift_reserve)
                retreat_body, retreat_layers = shifted_bottle_envelope(settled_body, settled_layers, shifts)
            retreat_check = placed_body_clearance(clearance, legs, retreat_body, open_fingers,
                cylinder_radius_m=geometry["radius_m"], profile=placed_profile, convex_profile=retreat_layers,
                swept=bool(shift_settings), lift_end=lift_end)
            attempt["placed_object_model"] = settled_report
            attempt["placed_object_clearance"] = retreat_check
            if retreat_check["status"] != "passed":
                attempt["status"] = retreat_check["status"]
                continue
            check = clearance.check(legs, grasp, drop=surface, carried_vertices=payload,
                                     opening_m=grasp_report["required_jaw_opening_m"],
                                     table_release=table_region)
            check["minimum_support_gap_m"] = check.pop("minimum_box_rim_gap_m")
            check["required_support_gap_m"] = check.pop("required_box_rim_gap_m")
            check["support_limiting_stage"] = check.pop("rim_limiting_stage")
            attempt.update(status=check["status"], clearance=check)
            if check["status"] == "passed":
                empty_pickup_check = None
                if settings.get('verify_pickup'):
                    from .lift_sequence import EMPTY_PICKUP_LOWER, EMPTY_RETURN_STAGES
                    from .pick_place_preflight import check_stage
                    rollback = LiftLeg(JointPath(legs['lift'].path.points[::-1],legs['lift'].path.period_s),
                                       legs['lift'].guard)
                    rollback_stage = check_stage(EMPTY_PICKUP_LOWER,rollback.path,rollback.guard)
                    if rollback_stage['status'] != 'passed':
                        attempt.update(status='empty_pickup_rollback_rejected',last_stage=rollback_stage)
                        continue
                    empty_legs = {EMPTY_PICKUP_LOWER:rollback,
                                  **{name:legs[name] for name in EMPTY_RETURN_STAGES}}
                    empty_body = _body_clearance(clearance,empty_legs,body,
                        {name:open_fingers for name in empty_legs},convex_profile=convex_profile,swept=True)
                    empty_table = clearance.check(empty_legs,grasp,drop=surface)
                    empty_pickup_check = {'body':empty_body,'table_support':empty_table,
                        'requires_visual_empty_confirmation':True,'hold_open_until_zero':True}
                    attempt['empty_pickup_recovery'] = empty_pickup_check
                    if empty_body['status'] != 'passed' or empty_table['status'] != 'passed':
                        attempt['status'] = 'empty_pickup_recovery_clearance_failed'
                        continue
                    legs[EMPTY_PICKUP_LOWER] = rollback
                if shape_info and shape_info["scope"] == KNOWN_WATER_SCOPE:
                    result["placed_bottle_retreat_geometry"] = {
                        "body": settled_body.tolist(),
                        "layers": [{**layer, "polygon": layer["polygon"].tolist()} for layer in settled_layers],
                        "open_fingers": open_fingers.tolist(),
                        "return_fingers": clearance.fingers.tolist(),
                        "required_gap_m": clearance.margin,
                        "swept": bool(shift_settings),
                        "lift_end_index": lift_end,
                    }
                return {**result, "status": "trajectory_preflight_passed", "grasp": grasp_report,
                        "verify_pickup":settings.get('verify_pickup',False),
                        "empty_pickup_recovery":empty_pickup_check,
                        "payload": payload_info,
                        "clearance_candidates": failures, "release_base_matrix": release.tolist(),
                        "release_on_top": placement, "landing_margin_m": placement["landing_margin_m"],
                        "release_joints_rad": legs["lower"].path.points[-1].tolist(),
                        "retreat_clear_support_base_matrix": clear_pose.tolist(),
                        "retreat_direction": settings.get("retreat_direction", "vertical"),
                        "retreat_orientation": settings.get("retreat_orientation", "release"),
                        "placed_object_clearance": retreat_check, "hold_open_during_retreat": True,
                        "placed_object_model": settled_report,
                        "transfer_orientation": settings.get("transfer_orientation", "ready"),
                        "transfer_base_matrix": transfer_pose.tolist(),
                        "transfer_rpy_rad": pin.rpy.matrixToRpy(transfer_pose[:3, :3]).tolist(),
                        "transfer_joints_rad": legs["transfer"].path.points[-1].tolist(),
                        "carried_upright": upright_check,
                        "empty_return_stages": checks[len(goals) + 1:],
                        "planned_motion_s": sum(s["planned_motion_s"] for s in result["stages"])}, legs
    return {**result, "status": "no_on_top_placement_with_verified_clearance", "clearance_candidates": failures}, {}
