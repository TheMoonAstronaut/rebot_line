import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from rebot_line_robot.commissioning.bottle_placement_evidence import assess
from rebot_line_robot.perception.rgbd import RgbdFrame


def test_recorded_cap_center_is_stable_when_blue_label_touches_its_image_mask():
    # Same two stationary D405 frames from isolated.B1nhKV/before-release,
    # cropped to include the entire cap and adjacent label with adjusted intrinsics.
    fixture = Path(__file__).parent / "fixtures/touching_blue_cap_release.npz"
    with np.load(fixture) as data:
        report = json.loads(data["report"].item())
        results = []
        for i in range(2):
            frame = RgbdFrame(data[f"bgr{i}"], data[f"depth{i}"], data["K"])
            sample = SimpleNamespace(frame=frame, base_from_optical=data[f"pose{i}"],
                                     base_status="nominal_urdf_static_replay")
            results.append(assess(report, sample))

    centers = np.array([m["cap_base_m"] for m in results])
    np.testing.assert_allclose(centers[0], centers[1], atol=.0005, rtol=0)
    np.testing.assert_allclose(centers[1], [.40064, .08125, .29228], atol=.0005, rtol=0)
    for result in results:
        assert result["cap_face"]["neighbor_depth_step_m"] == .003
        np.testing.assert_allclose(result["cap_face"]["face_span_xy_m"], [.026, .025], atol=.0005)
    assert [m["estimated_footprint_margin_m"] for m in results] == pytest.approx(
        [.00950, .00940], abs=.0001)


@pytest.mark.parametrize("cap_count", [0, 2])
def test_requires_one_plausible_cap(cap_count):
    bgr = np.zeros((80, 100, 3), np.uint8)
    for x in (30, 70)[:cap_count]:
        cv2.circle(bgr, (x, 40), 14, (255, 0, 0), -1)
    depth = np.full(bgr.shape[:2], .2, np.float32)
    intrinsics = np.array([[200., 0., 50.], [0., 200., 40.], [0., 0., 1.]])
    sample = SimpleNamespace(frame=RgbdFrame(bgr, depth, intrinsics),
                             base_from_optical=np.eye(4), base_status="test_geometry")
    report = {"status": "trajectory_preflight_passed", "target": "water bottle",
              "destination": "green box", "release_base_matrix": np.eye(4),
              "grasp": {"grasp_base_matrix": np.eye(4)},
              "grasp_constraint": {"center_base_xyz_m": [0., 0., .2]},
              "support_surface": {"plane_coefficients": [0., 0., 0.]}}
    with pytest.raises(ValueError, match="missing or ambiguous"):
        assess(report, sample)


def test_stable_cap_pair_still_rejects_insufficient_release_margin():
    from rebot_line_robot.commissioning.bottle_placement_evidence import summarize_pair

    report = {
        "scene_shape": {"cap_position_reserve_m": .002685, "cap_to_table_height_m": .17},
        "support_surface": {"depth_reserve_m": .005},
    }
    settings = {"landing_margin_m": .008, "maximum_release_gap_m": .025}
    frames = [{"estimated_footprint_margin_m": .00927,
               "cap_height_over_support_m": .179,
               "cap_base_m": [.4, .08, .29]} for _ in range(2)]
    assert summarize_pair(report, frames, settings, after_release=False)["status"] == "footprint_margin_below_requirement"
    for frame in frames:
        frame["estimated_footprint_margin_m"] = .013
    assert summarize_pair(report, frames, settings, after_release=False)["status"] == "position_check_passed"


def test_post_release_support_requires_footprint_height_and_stability():
    from rebot_line_robot.commissioning.bottle_placement_evidence import summarize_pair

    report = {"scene_shape": {"cap_position_reserve_m": .002, "cap_to_table_height_m": .157},
              "support_surface": {"depth_reserve_m": .004}}
    settings = {"landing_margin_m": .008, "maximum_release_gap_m": .025}
    frame = {"estimated_footprint_margin_m": .006, "cap_height_over_support_m": .157,
             "cap_base_m": [.4, .08, .27]}
    evidence = summarize_pair(report, [frame, frame], settings, after_release=True)
    assert evidence["stationary_on_support"]
    assert evidence["status"] == "footprint_margin_below_requirement"
    for changed in (
        {"estimated_footprint_margin_m": .001},
        {"cap_height_over_support_m": .170},
        {"cap_base_m": [.41, .08, .27]},
    ):
        evidence = summarize_pair(report, [frame, {**frame, **changed}], settings, after_release=True)
        assert not evidence["stationary_on_support"]


def test_swept_retreat_rejects_collision_between_clear_joint_targets():
    from rebot_line_robot.ready_motion import JointPath
    from rebot_line_robot.skills.wrist_pick_and_place.depth_clearance import _corners
    from rebot_line_robot.skills.wrist_pick_and_place.lift_sequence import LiftLeg
    from rebot_line_robot.skills.wrist_pick_and_place.surface_place import placed_body_clearance

    def fk(q):
        pose = np.eye(4)
        pose[0, 3] = q[0] * .020
        return pose

    kin = SimpleNamespace(fk=fk, wrist_sweep_radii=lambda _: np.array([.020, 0., 0., 0., 0., 0.]))
    fingers = _corners(np.full(3, -.001), np.full(3, .001))
    bottle = _corners(np.full(3, -.005), np.full(3, .005))
    q = np.zeros((2, 6))
    q[:, 0] = [-1., 1.]
    legs = {"retreat": LiftLeg(JointPath(q, .1), None),
            "return_to_mechanical_zero": LiftLeg(JointPath(q[[1, 1]], .1), None)}
    clearance = SimpleNamespace(pose=kin, fingers=fingers, margin=.003)
    assert placed_body_clearance(clearance, legs, bottle, fingers)["status"] == "passed"
    result = placed_body_clearance(clearance, legs, bottle, fingers, swept=True)
    assert result["status"] == "placed_object_retreat_collision"
    assert result["limiting_stage"] == "retreat"
