from pathlib import Path
from types import SimpleNamespace
from dataclasses import replace

import cv2
import numpy as np
import pytest

from rebot_line_robot.perception.observe import read_config
from rebot_line_robot.perception.yolo import Detection
from rebot_line_robot.skills.wrist_pick_and_place import cylinder_top_grasp as top


def config():
    return read_config(Path(__file__).resolve().parents[1] / "configs/skills/wrist_place_on_top.yaml")


def test_recorded_bottle_uses_its_cap_face_band_instead_of_the_lower_cap_wall():
    observer, sample, detection, _, _ = scene()
    detection = replace(detection, label="water bottle")
    points = np.load(Path(__file__).parent / "fixtures/blue_cap_depth_points.npz")["points"]
    candidates, _, report = top.lid_grasp_candidates(observer, sample, detection, points,
                                                    config()["cylinder_top_grasp"])
    assert candidates
    assert report["lid_fit_region"]["depth_band_m"] == .008
    assert report["lid_plane"]["tilt_deg"] < 15
    assert report["lid_fit_diagnostics"]["status"] == "passed"


def test_recorded_broad_band_still_rejects_a_refitted_plane_over_the_tilt_limit():
    observer, sample, detection, _, _ = scene()
    points = np.load(Path(__file__).parent / "fixtures/blue_cap_depth_points.npz")["points"]
    candidates, _, report = top.lid_grasp_candidates(observer, sample, detection, points,
                                                    config()["cylinder_top_grasp"])
    assert not candidates
    assert report["lid_fit_diagnostics"]["status"] == "surface_tilt_exceeded"
    assert report["lid_fit_diagnostics"]["fitted_tilt_deg"] > 15


@pytest.mark.parametrize("mapping", [{"unknown object": .008}, {"green box": .008},
                                    {"water bottle": float("nan")}, {"water bottle": .021}, []])
def test_invalid_target_lid_bands_reject_before_hardware(mapping):
    values = config(); values["cylinder_top_grasp"]["lid_depth_band_by_target_m"] = mapping
    with pytest.raises(ValueError, match="lid_depth_band_by_target_m"):
        top.validate_top_grasp(values)


def scene(tilt=7):
    rng = np.random.default_rng(3)
    xy = rng.uniform(-.03, .03, (8000, 2))
    xy = xy[np.linalg.norm(xy, axis=1) <= .03]
    lid = np.c_[xy, .16 + xy[:, 0] * np.tan(np.deg2rad(tilt))]
    sides = lid[::3].copy()
    sides[:, 2] -= rng.uniform(.025, .12, len(sides))
    points = np.vstack((lid, sides)); points[:, :2] += [.4, -.1]
    mask = np.zeros((160, 200), np.uint8)
    cv2.ellipse(mask, (100, 70), (25, 40), 0, 0, 360, 1, -1)
    detection = Detection("red soda can", .9, (75, 30, 126, 111), mask.astype(bool))
    values = config()
    observer = SimpleNamespace(grasp_preview_config=values["grasp_preview"],
        gripper_rs_config=values["gripper_rs"], limits=SimpleNamespace(minimum_pixels=30), arm_profile=Path("unused"),
        config_path=Path(__file__).resolve().parents[1] / "configs/skills/wrist_place_on_top.yaml")
    sample = SimpleNamespace(base_from_optical=np.eye(4), joints_rad=np.zeros(6),
        frame=SimpleNamespace(intrinsics=np.array([[200., 0, 100], [0, 200., 80], [0, 0, 1]]), frame_t_s=10),
        base_status="test_geometry")
    return observer, sample, detection, points, lid


def test_lid_not_body_or_camera_ray_defines_top_grasp_plane():
    observer, sample, detection, points, _ = scene()
    candidates, grasp_points, report = top.lid_grasp_candidates(observer, sample, detection, points, config()["cylinder_top_grasp"])
    assert report["status"] == "object_relative_grasp_ready"
    assert report["lid_plane"]["tilt_deg"] == pytest.approx(7, abs=.05)
    np.testing.assert_allclose(candidates[0].center, [.4, -.1, .16], atol=.0015)
    assert min(grasp_points[:, 2]) < .10
    assert [c.approach_yaw_deg for c in candidates] == [0, -15, 15, -30, 30] * 3
    assert [c.axial_offset_m for c in candidates] == [0] * 5 + [.01] * 5 + [.02] * 5
    for c in candidates:
        angle = np.rad2deg(np.arccos(np.clip(c.rotation[:, 2] @ c.normal, -1, 1)))
        assert angle == pytest.approx(c.plane_angle_deg, abs=3e-6)
        np.testing.assert_allclose(c.rotation.T @ c.rotation, np.eye(3), atol=1e-12)
        assert np.linalg.det(c.rotation) == pytest.approx(1)
        assert angle == pytest.approx(13.8502, abs=.001)


@pytest.mark.parametrize("tilt", [25, 40])
def test_steep_lid_is_not_silently_replaced_by_a_body_grasp(tilt):
    observer, sample, detection, points, _ = scene(tilt)
    candidates, _, report = top.lid_grasp_candidates(observer, sample, detection, points, config()["cylinder_top_grasp"])
    assert not candidates
    assert report["status"] == "can_lid_plane_unavailable"


def test_extra_insertion_follows_template_tool_axis_and_pregrasp_reverses_it(monkeypatch):
    observer, sample, detection, points, _ = scene()
    candidates, lid_points, _ = top.lid_grasp_candidates(observer, sample, detection, points, config()["cylinder_top_grasp"])
    captured = {}
    def ik(profile, joints, pre, final):
        captured.update(pre=pre.copy(), final=final.copy())
        return {"status": "ik_preview_ready"}
    monkeypatch.setattr(top, "check_ik", ik)
    candidate = candidates[0]
    report = top.preview_lid_grasp(observer, sample, detection, candidate, lid_points, .005)
    assert report["status"] == "ik_preview_ready"
    np.testing.assert_allclose(captured["final"][:3, 3], candidate.position + .005 * candidate.rotation[:, 0])
    np.testing.assert_allclose(captured["pre"][:3, 3], candidate.position - .035 * candidate.rotation[:, 0])
    assert report["plane_angle_deg"] == pytest.approx(13.8502, abs=.001)
    assert report["required_jaw_opening_m"] == pytest.approx(.0882)


def test_lid_without_enough_visible_span_is_rejected():
    observer, sample, detection, points, _ = scene()
    points = points[np.linalg.norm(points[:, :2] - [.4, -.1], axis=1) < .008]
    assert not top.lid_grasp_candidates(observer, sample, detection, points, config()["cylinder_top_grasp"])[0]


@pytest.mark.parametrize("key,value", [("maximum_plane_angle_deg", 30), ("approach_yaw_offsets_deg", [90]),
                                      ("lid_max_tilt_deg", float("nan"))])
def test_invalid_top_constraints_reject_before_hardware(key, value):
    values = config(); values["cylinder_top_grasp"][key] = value
    with pytest.raises(ValueError):
        top.validate_top_grasp(values)


def test_old_body_insertion_is_rejected_for_top_grasp():
    values = config(); values["scene_clearance"]["insertion_candidates_m"] = [.035]
    with pytest.raises(ValueError):
        top.validate_top_grasp(values)


def test_operator_side_grasp_uses_xy_plane_and_upper_body_depth(monkeypatch):
    observer, sample, detection, points, _ = scene()
    candidates, grasp_points, _ = top.lid_grasp_candidates(observer, sample, detection, points, config()["cylinder_top_grasp"])
    monkeypatch.setattr(top, "check_ik", lambda *args: {"status": "ik_preview_ready"})
    report = top.preview_lid_grasp(observer, sample, detection, candidates[0], points, 0.0)
    assert report["status"] == "ik_preview_ready"
    matrix = np.array(report["grasp_base_matrix"])
    normal = candidates[0].normal
    assert matrix[:3, 2] @ normal >= np.cos(np.deg2rad(15))
    assert abs(matrix[:3, 0] @ normal) < .3
    depth = -float((matrix[:3, 3] - candidates[0].center) @ normal)
    assert .020 < depth < .035


def test_axial_candidates_follow_observed_lid_normal_and_preserve_taught_rotation():
    observer, sample, detection, points, _ = scene()
    candidates, _, _ = top.lid_grasp_candidates(observer, sample, detection, points, config()["cylinder_top_grasp"])
    original = candidates[0]
    for index, offset in [(5, .01), (10, .02)]:
        adjusted = candidates[index]
        np.testing.assert_allclose(adjusted.position, original.position + offset * original.normal)
        np.testing.assert_allclose(adjusted.rotation, original.rotation)
        assert adjusted.object_from_tcp[2, 3] == pytest.approx(original.object_from_tcp[2, 3] + offset)


@pytest.mark.parametrize("offsets", [[-.001], [.021], [float("nan")], [], [0,.005,.01,.015]])
def test_invalid_axial_candidates_reject_before_hardware(offsets):
    values = config(); values["cylinder_top_grasp"]["axial_offsets_m"] = offsets
    with pytest.raises(ValueError, match="axial offsets"):
        top.validate_top_grasp(values)
