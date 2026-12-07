from pathlib import Path
from dataclasses import replace
import json
from types import SimpleNamespace

import numpy as np
import pytest

from rebot_line_robot.perception.observe import read_config
from rebot_line_robot.skills.wrist_pick_and_place.depth_clearance import TablePlane, _corners
from rebot_line_robot.skills.wrist_pick_and_place.support_surface import (
    fit_support_top, observe_upright_target, plan_top_release, principal_cylinder_mask,
    upright_cylinder_bounds, validate_placement,
    settled_cylinder_envelope, plan_top_transfer,
)
from rebot_line_robot.skills.wrist_pick_and_place.surface_place import placed_body_clearance, pickup_body_clearance, check_carried_upright


def config():
    return read_config(Path(__file__).resolve().parents[1] / "configs/skills/wrist_place_on_top.yaml")


def surface(tilt=0):
    x, y = np.meshgrid(np.linspace(-.1, .1, 35), np.linspace(-.1, .1, 35))
    z = .1 + x * np.tan(np.deg2rad(tilt))
    return np.c_[x.ravel(), y.ravel(), z.ravel()]


def test_support_top_uses_a_plane_despite_small_holes_and_lower_side_depth():
    points = surface(2)
    points = points[np.linalg.norm(points[:, :2], axis=1) > .01]
    lower = points[::5].copy(); lower[:, 2] -= .04
    top = fit_support_top(np.vstack((points, lower)), config()["placement"])
    assert top is not None
    assert top.describe()["tilt_deg"] == pytest.approx(2, abs=.1)
    assert top.rim_z > .1
    assert top.landing_margin(_corners([-.03, -.03, .1], [.03, .03, .2])) > .05


@pytest.mark.parametrize("points", [surface(9), surface()[:50]])
def test_steep_or_insufficient_support_is_rejected(points):
    assert fit_support_top(points, config()["placement"]) is None


def test_top_release_preserves_attitude_and_clears_the_whole_footprint():
    settings = {**config()["placement"], "release_yaw_deg": 0.0}
    top = fit_support_top(surface(), settings)
    grasp = np.eye(4); grasp[:3, 3] = [.4, -.1, .15]
    payload = _corners([-.03, -.03, -.08], [.03, .03, .04])
    fingers = _corners([-.06, -.04, -.03], [.06, .04, .03])
    release, report = plan_top_release(grasp, payload, fingers, top, settings, .008)
    assert report["status"] == "passed"
    np.testing.assert_array_equal(release[:3, :3], grasp[:3, :3])
    assert (payload + release[:3, 3])[:, 2].min() == pytest.approx(top.rim_z + .012)
    assert report["landing_margin_m"] > .05


def test_cylinder_heading_can_turn_without_changing_upright_attitude():
    settings = {**config()["placement"], "release_yaw_deg": 90.0}
    top = fit_support_top(surface(), settings)
    grasp = np.eye(4)
    payload = _corners([-.03, -.03, -.08], [.03, .03, .04])
    fingers = _corners([-.06, -.04, -.03], [.06, .04, .03])
    release, report = plan_top_release(grasp, payload, fingers, top, settings, .008)
    assert report["status"] == "passed" and report["upright_attitude_preserved"]
    np.testing.assert_allclose(release[2, :3], grasp[2, :3])
    assert not np.allclose(release[:3, :3], grasp[:3, :3])


def test_circular_landing_is_independent_of_its_enclosing_box_heading():
    settings = {**config()["placement"], "release_yaw_deg": 45.0}
    top = fit_support_top(surface(), settings)
    body = _corners([-.07, -.07, -.08], [.07, .07, .04])
    fingers = _corners([-.02, -.02, -.03], [.02, .02, .03])
    assert plan_top_release(np.eye(4), body, fingers, top, settings, .008)[1]["status"] == "target_footprint_outside_support"
    report = plan_top_release(np.eye(4), body, fingers, top, settings, .008, footprint_radius_m=.07)[1]
    assert report["status"] == "passed" and report["landing_margin_m"] > .02
    assert plan_top_release(np.eye(4), body, fingers, top, settings, .008, footprint_radius_m=.15)[1]["status"] == "target_footprint_outside_support"


def test_top_release_rejects_an_overhang_or_excessive_drop_to_clear_fingers():
    settings = config()["placement"]; top = fit_support_top(surface(), settings)
    wide = _corners([-.12, -.03, -.08], [.12, .03, .04])
    fingers = _corners([-.06, -.04, -.03], [.06, .04, .03])
    assert plan_top_release(np.eye(4), wide, fingers, top, settings, .008)[1]["status"] == "target_footprint_outside_support"
    payload = _corners([-.03, -.03, -.08], [.03, .03, .04])
    fingers[:, 2] -= .15
    assert plan_top_release(np.eye(4), payload, fingers, top, settings, .008)[1]["status"] == "release_too_high_above_support"


def test_release_at_configured_maximum_gap_is_allowed():
    settings = config()["placement"]
    settings["release_gap_m"] = settings["maximum_release_gap_m"]
    top = fit_support_top(surface(), settings)
    payload = _corners([-.03, -.03, -.08], [.03, .03, .04])
    fingers = _corners([-.02, -.02, -.03], [.02, .02, .03])
    _, report = plan_top_release(np.eye(4), payload, fingers, top, settings, .008)
    assert report["status"] == "passed"
    assert report["release_gap_m"] == pytest.approx(settings["maximum_release_gap_m"])


def test_release_height_candidates_respect_maximum_gap():
    values = config()
    values["placement"]["release_gap_candidates_m"] = [.029]
    with pytest.raises(ValueError, match="release_gap_candidates_m"):
        validate_placement(values, "red soda can")


def test_observed_asymmetric_footprint_can_shift_within_support_without_relaxing_margin():
    fixture = json.loads((Path(__file__).parent / "data/water_landing_centroid_rejection.json").read_text())
    settings = {**config()["placement"], "release_yaw_deg": fixture["release_yaw_deg"]}
    polygon = np.asarray(fixture["support_polygon_xy_m"], dtype=np.float32)
    top = replace(fit_support_top(surface(), settings), floor_polygon=polygon)
    xy = np.asarray(fixture["footprint_xy_m"])
    xy -= (xy.min(axis=0) + xy.max(axis=0)) / 2
    footprint = np.c_[xy, np.full(len(xy), -.08)]
    payload = _corners([*xy.min(axis=0), -.08], [*xy.max(axis=0), .04])
    fingers = _corners([-.02, -.02, -.03], [.02, .02, .03])
    release, report = plan_top_release(np.eye(4), payload, fingers, top, settings, .008,
                                       footprint_vertices=footprint)
    assert report["status"] == "passed"
    assert top.landing_margin(footprint @ release[:3, :3].T + release[:3, 3]) >= .008
    np.testing.assert_allclose(release[2, :3], [0, 0, 1])
    # Translation cannot make an oversized object fit.
    assert plan_top_release(np.eye(4), payload * 3, fingers, top, settings, .008,
                            footprint_vertices=footprint * 3)[1]["status"] == "target_footprint_outside_support"


def test_solid_support_cannot_be_treated_as_an_open_box():
    top = fit_support_top(surface(), config()["placement"])
    assert top.rim_gap(_corners([-.03, -.03, .02], [.03, .03, .08])) < 0
    assert top.rim_gap(_corners([.15, -.03, .02], [.18, .03, .08])) > .03
    assert top.rim_gap(_corners([-.03, -.03, .13], [.03, .03, .18])) > .02


def test_retreat_collision_with_the_newly_placed_body_is_rejected():
    body = _corners([-.02, -.02, 0], [.02, .02, .1])
    fingers = _corners([-.06, -.01, .02], [-.04, .01, .08])
    def pose(q):
        matrix = np.eye(4); matrix[0, 3] = q[0]; return matrix
    clearance = SimpleNamespace(pose=SimpleNamespace(fk=pose), fingers=fingers, margin=.003)
    legs = {name: SimpleNamespace(path=SimpleNamespace(points=[np.zeros(6)]))
            for name in ["retreat", "return_to_mechanical_zero"]}
    assert placed_body_clearance(clearance, legs, body, fingers)["status"] == "passed"
    legs["retreat"].path.points.append(np.array([.04, 0, 0, 0, 0, 0]))
    assert placed_body_clearance(clearance, legs, body, fingers)["status"] == "placed_object_retreat_collision"


def test_destination_and_drop_configuration_are_validated_before_motion():
    values = config(); validate_placement(values, "red soda can")
    with pytest.raises(ValueError, match="separate"):
        validate_placement(values, "green box")
    values["placement"]["maximum_release_gap_m"] = .1
    with pytest.raises(ValueError, match="30 mm"):
        validate_placement(values, "red soda can")


def test_retreat_rotation_is_limited_to_a_vertical_withdrawal_after_placement_check():
    values = config()
    values["placement"].update(retreat_orientation="ready", retreat_direction="direct")
    with pytest.raises(ValueError, match="vertical withdrawal"):
        validate_placement(values, "red soda can")


@pytest.mark.parametrize("xyz", [[.3, 0], [.3, 0, .4, 0], [.3, 0, float("nan")],
                                 [.3, 0, float("inf")], [[.3], [0], [.4]]])
def test_invalid_transfer_coordinates_are_rejected_before_motion(xyz):
    values = config()
    values["placement"]["transfer_xyz_m"] = xyz
    with pytest.raises(ValueError, match="three finite base-frame"):
        validate_placement(values, "red soda can")


def test_transfer_heading_preserves_the_held_bottle_axis_despite_a_tilted_grasp():
    import pinocchio as pin
    grasp = np.eye(4)
    grasp[:3, :3] = pin.rpy.rpyToMatrix(np.array([-.11, .065, -.62]))
    grasp[:3, 3] = [.42, -.16, .17]
    ready = np.eye(4); ready[:3, 3] = [.3, 0, .4]
    settings = {"transfer_orientation": "upright_heading", "transfer_yaw_deg": 0,
                "transfer_xyz_m": [.3, 0, .3]}
    transfer = plan_top_transfer(grasp, ready, settings)
    np.testing.assert_allclose(transfer[:3, 3], [.3, 0, .3])
    assert np.arctan2(transfer[1, 0], transfer[0, 0]) == pytest.approx(0, abs=1e-12)
    bottle_axis_tcp = grasp[:3, :3].T @ [0, 0, 1]
    np.testing.assert_allclose(transfer[:3, :3] @ bottle_axis_tcp, [0, 0, 1], atol=1e-12)
    # Zeroing the tool RPY would tip the bottle captured by this nonzero grasp.
    assert bottle_axis_tcp[2] < np.cos(np.deg2rad(5))


@pytest.mark.parametrize("mode", ["ready", "grasp"])
def test_transfer_without_an_independent_waypoint_retains_legacy_modes(mode):
    import pinocchio as pin
    grasp = np.eye(4); grasp[:3, :3] = pin.rpy.rpyToMatrix(np.array([.1, .2, .3]))
    ready = np.eye(4); ready[:3, 3] = [.3, 0, .4]
    pose = plan_top_transfer(grasp, ready, {"transfer_orientation": mode})
    np.testing.assert_array_equal(pose[:3, 3], ready[:3, 3])
    np.testing.assert_array_equal(pose[:3, :3], grasp[:3, :3] if mode == "grasp" else ready[:3, :3])


@pytest.mark.parametrize("yaw", [float("nan"), float("inf"), 181])
def test_invalid_upright_heading_is_rejected_before_motion(yaw):
    values = config(); values["placement"]["transfer_yaw_deg"] = yaw
    with pytest.raises(ValueError, match="transfer_yaw_deg"):
        validate_placement(values, "red soda can")


def test_upright_check_rejects_an_intermediate_tip_between_upright_endpoints():
    import pinocchio as pin
    def fk(q):
        pose = np.eye(4)
        pose[:3, :3] = pin.rpy.rpyToMatrix(np.array([q[0], 0, q[1]]))
        return pose
    legs = {name: SimpleNamespace(path=SimpleNamespace(points=np.zeros((3, 6))))
            for name in ("lift", "transfer", "lower")}
    kin = SimpleNamespace(fk=fk)
    legs["transfer"].path.points[1, 1] = .7  # Heading changes preserve uprightness.
    assert check_carried_upright(kin, legs, np.eye(4))["status"] == "passed"
    legs["transfer"].path.points[1, 0] = .1  # Same upright endpoints, tipped mid-path.
    report = check_carried_upright(kin, legs, np.eye(4))
    assert report["status"] == "carried_body_tilt_exceeded"
    assert report["limiting_stage"] == "transfer"
    assert report["maximum_bottle_tilt_deg"] == pytest.approx(np.rad2deg(.1))


@pytest.mark.parametrize("lift_m,expected", [(0.0, True), (.010, False)])
def test_can_bottom_is_compared_with_the_table_under_the_edge(lift_m, expected):
    table = TablePlane(np.zeros(2), np.array([0, .2, 0]), .003, 100, 100)
    x, y = np.meshgrid(np.linspace(-.03, .03, 20), np.linspace(-.03, .03, 20))
    body = np.c_[x.ravel(), y.ravel(), np.full(x.size, .15 + lift_m)]
    edge = np.tile([0, .03, .028 + lift_m], (30, 1))
    _, _, _, report, supported = observe_upright_target(np.vstack((body, edge)), table)
    assert report["center_reference_gap_m"] > .025
    assert report["observed_bottom_above_table_m"] == pytest.approx(.022 + lift_m)
    assert supported is expected


def test_cylinder_bounds_include_observed_radius_and_depth_margin():
    angle = np.linspace(0, 2 * np.pi, 200)
    points = np.c_[.03 * np.cos(angle), .03 * np.sin(angle), np.linspace(.02, .17, len(angle))]
    low, high = np.percentile(points, [1, 99], axis=0)
    lo, hi, report = upright_cylinder_bounds(points, low, high, .02, .003)
    assert report["radius_m"] >= .033 - 1e-5
    assert report["observed_radial_coverage"] == 1.0
    assert lo[2] == pytest.approx(.017)
    assert hi[2] > high[2]


def test_retreat_uses_cylinder_surface_instead_of_empty_box_corners():
    body = _corners([-.03, -.03, 0], [.03, .03, .1])
    fingers = _corners([.026, .026, .02], [.03, .03, .08])
    clearance = SimpleNamespace(pose=SimpleNamespace(fk=lambda q: np.eye(4)), fingers=fingers, margin=.003)
    legs = {name: SimpleNamespace(path=SimpleNamespace(points=[np.zeros(6)]))
            for name in ["retreat", "return_to_mechanical_zero"]}
    assert placed_body_clearance(clearance, legs, body, fingers)["status"] == "placed_object_retreat_collision"
    assert placed_body_clearance(clearance, legs, body, fingers, cylinder_radius_m=.03)["status"] == "passed"
    fingers[:] = _corners([.020, .020, .02], [.024, .024, .08])
    assert placed_body_clearance(clearance, legs, body, fingers, cylinder_radius_m=.03)["status"] == "placed_object_retreat_collision"


def test_confirmed_standing_can_does_not_retain_the_suspended_release_gap():
    support = fit_support_top(surface(), config()["placement"])
    # Same upright can before and after the release gap closes. The finger
    # is above the standing lid but intersects the old suspended envelope.
    suspended = _corners([-.03, -.03, support.rim_z + .012], [.03, .03, support.rim_z + .162])
    fingers = _corners([-.01, -.01, support.rim_z + .157], [.01, .01, support.rim_z + .18])
    clearance = SimpleNamespace(pose=SimpleNamespace(fk=lambda q: np.eye(4)), fingers=fingers, margin=.003)
    legs = {name: SimpleNamespace(path=SimpleNamespace(points=[np.zeros(6)]))
            for name in ["retreat", "return_to_mechanical_zero"]}
    assert placed_body_clearance(clearance, legs, suspended, fingers, cylinder_radius_m=.03)["status"] == "placed_object_retreat_collision"
    standing, report = settled_cylinder_envelope(suspended, support)
    assert placed_body_clearance(clearance, legs, standing, fingers, cylinder_radius_m=.03)["status"] == "passed"
    assert report["requires_visual_placement_check"]
    assert report["padded_object_height_m"] == pytest.approx(.15)
    assert standing[:, 2].max() == pytest.approx(support.rim_z + .15)
    assert standing[:, 2].min() <= .1 - support.reserve_m + 1e-12
    np.testing.assert_array_equal(standing[:, :2], suspended[:, :2])
    # A finger actually inside the standing lid remains a collision.
    fingers[:, 2] -= .01
    assert placed_body_clearance(clearance, legs, standing, fingers, cylinder_radius_m=.03)["status"] == "placed_object_retreat_collision"


def test_open_finger_approach_checks_intermediate_target_collision():
    body = _corners([-.03, -.03, 0], [.03, .03, .14])
    fingers = _corners([-.06, -.01, .08], [-.04, .01, .11])
    def fk(q):
        pose = np.eye(4); pose[0, 3] = q[0]; return pose
    clearance = SimpleNamespace(pose=SimpleNamespace(fk=fk), margin=.003)
    legs = {name: SimpleNamespace(path=SimpleNamespace(points=[np.zeros(6)])) for name in ("pregrasp", "grasp")}
    assert pickup_body_clearance(clearance, legs, body, fingers, .03)["status"] == "passed"
    legs["pregrasp"].path.points.insert(0, np.array([.05, 0, 0, 0, 0, 0]))
    assert pickup_body_clearance(clearance, legs, body, fingers, .03)["status"] == "target_approach_collision"


@pytest.mark.parametrize("noise_size,accepted", [(10, True), (40, False)])
def test_only_tiny_detached_cylinder_noise_can_be_removed(noise_size, accepted):
    mask = np.zeros((180, 220), dtype=bool)
    mask[10:110, 10:110] = True
    mask[130:130 + noise_size, 150:150 + noise_size] = True
    cleaned, report = principal_cylinder_mask(mask)
    assert report["discarded_pixels"] == noise_size ** 2
    if accepted:
        assert cleaned.sum() == 10000 and not cleaned[130:, 150:].any()
    else:
        assert cleaned is None


@pytest.mark.parametrize('bad_count,accepted',[(40,True),(60,False)])
def test_only_small_impossible_below_table_depth_outliers_are_removed(bad_count,accepted):
    from rebot_line_robot.skills.wrist_pick_and_place.support_surface import consistent_target_depth
    table=TablePlane(np.zeros(2),np.array([0,.2,.02]),.008,200,2400)
    points=np.c_[np.zeros(1000),np.linspace(-.03,.03,1000),np.full(1000,.10)]
    points[:bad_count,2]=-.02
    kept,report=consistent_target_depth(points,table,30)
    assert report['below_table_points']==bad_count
    if accepted:
        np.testing.assert_array_equal(kept,points[bad_count:])
    else:assert kept is None


def test_table_consistency_retains_near_floor_uncertainty_without_synthesizing_support():
    from rebot_line_robot.skills.wrist_pick_and_place.support_surface import consistent_target_depth
    table=TablePlane(np.zeros(2),np.array([0,0,.02]),.008,200,2400)
    points=np.tile([.4,-.1,.015],(100,1))
    kept,report=consistent_target_depth(points,table,30)
    np.testing.assert_array_equal(kept,points)
    assert report['below_table_points']==0


def test_local_plane_release_uses_height_at_footprint_and_preserves_clearance():
    top = fit_support_top(surface(3), config()["placement"])
    settings = config()["placement"]
    body = _corners([-.03, -.03, -.15], [.03, .03, .02])
    fingers = _corners([-.02, -.05, -.01], [.02, .05, .02])
    global_release, _ = plan_top_release(np.eye(4), body, fingers, top, settings, .008)
    local_top = replace(top, use_local_plane=True)
    local_release, result = plan_top_release(np.eye(4), body, fingers, local_top, settings, .008)
    assert local_release[2, 3] < global_release[2, 3]
    assert result["status"] == "passed"
    assert local_top.rim_gap(body @ local_release[:3, :3].T + local_release[:3, 3]) == pytest.approx(settings["release_gap_m"])
    assert local_top.rim_gap(fingers @ local_release[:3, :3].T + local_release[:3, 3]) >= .008


def test_observed_bottle_shift_can_block_an_otherwise_clear_retreat():
    from rebot_line_robot.skills.wrist_pick_and_place.surface_place import check_observed_bottle_retreat

    fingers = _corners([.025, -.005, .04], [.035, .005, .06])
    body = _corners([-.01, -.01, 0], [.01, .01, .1])
    geometry = {
        "body": body.tolist(),
        "layers": [{"z_min": 0, "z_max": .1,
                    "polygon": [[-.01, -.01], [.01, -.01], [.01, .01], [-.01, .01]]}],
        "open_fingers": fingers.tolist(), "return_fingers": fingers.tolist(), "required_gap_m": .003,
    }
    joint_path = {"points": [np.zeros(6).tolist(), np.zeros(6).tolist()], "period_s": .02}
    trajectory = {"retreat": joint_path, "return_to_mechanical_zero": joint_path}
    kin = SimpleNamespace(fk=lambda _: np.eye(4))

    centered = check_observed_bottle_retreat(geometry, trajectory, kin, [[0, 0]], .002)
    shifted = check_observed_bottle_retreat(geometry, trajectory, kin, [[.011, 0]], .002)
    assert centered["status"] == "passed"
    assert shifted["status"] == "placed_object_retreat_collision"
    assert shifted["minimum_placed_object_gap_m"] == pytest.approx(.002)
