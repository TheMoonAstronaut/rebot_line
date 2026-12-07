from types import SimpleNamespace
from dataclasses import replace

import cv2
import numpy as np
import pytest

from rebot_line_robot.perception.localization import DepthWindow
from rebot_line_robot.perception.observe import LiveWristFrame
from rebot_line_robot.perception.rgbd import RgbdFrame
from rebot_line_robot.perception.yolo import Detection
from rebot_line_robot.skills.wrist_pick_and_place import grasp_preview
from rebot_line_robot.skills.wrist_pick_and_place.obb_grasp import obb_sections


def test_rotated_obb_preserves_short_axis_and_orthonormal_tool_pose():
    mask = np.zeros((180, 180), dtype=np.uint8)
    polygon = cv2.boxPoints(((90, 90), (100, 30), 32)).astype(np.int32)
    cv2.fillPoly(mask, [polygon], 1)
    sections = obb_sections(mask.astype(bool))
    assert len(sections) == 3
    assert sections[0].fraction == 0.5
    assert not any(section.alternate_axis for section in sections)
    k = np.array([[300, 0, 90], [0, 300, 90], [0, 0, 1]])
    pose, width = sections[0].pose(0.4, k)
    assert width == pytest.approx(0.04, abs=0.003)
    np.testing.assert_allclose(pose[:3, :3].T @ pose[:3, :3], np.eye(3), atol=1e-7)
    assert np.linalg.det(pose[:3, :3]) == pytest.approx(1)


def test_square_tries_both_axes_and_hole_centers_are_rejected():
    mask = np.zeros((120, 120), dtype=bool)
    mask[20:100, 20:100] = True
    sections = obb_sections(mask)
    assert len(sections) == 6
    assert sections[0].fraction == sections[1].fraction == 0.5
    assert abs(sections[0].opening_uv @ sections[1].opening_uv) < 1e-6
    mask[35:85, 35:85] = False
    assert not any(section.fraction == 0.5 for section in obb_sections(mask))
    for section in obb_sections(mask):
        u, v = np.rint(section.center_uv).astype(int)
        assert mask[v, u]


def test_detached_noise_cannot_shift_sections_outside_the_main_object():
    clean = np.zeros((240, 220), dtype=bool)
    clean[30:190, 80:135] = True
    noisy = clean.copy(); noisy[200:210, 180:192] = True
    expected, actual = obb_sections(clean), obb_sections(noisy)
    assert len(expected) == len(actual) == 3
    for first, second in zip(expected, actual, strict=True):
        np.testing.assert_allclose(first.center_uv, second.center_uv)
        assert first.span_px == pytest.approx(second.span_px)
    by_fraction = {s.fraction: s.center_uv[1] for s in actual}
    assert by_fraction[.35] < by_fraction[.5] < by_fraction[.65]


@pytest.mark.parametrize("fractions,ratio", [([], 0.85), ([0], 0.85), ([np.nan], 0.85), ([0.5], 0), ([0.5], 1.1)])
def test_invalid_candidate_settings_are_rejected(fractions, ratio):
    with pytest.raises(ValueError):
        obb_sections(np.ones((20, 20), dtype=bool), fractions, ratio)


def scene(mask, depth):
    h, w = mask.shape
    k = np.array([[500.0, 0, w / 2], [0, 500.0, h / 2], [0, 0, 1]])
    sample = LiveWristFrame(RgbdFrame(np.zeros((h, w, 3), dtype=np.uint8), depth, k), np.eye(4), "test",
                            joints_rad=np.zeros(6))
    observer = SimpleNamespace(
        grasp_preview_config={"image_border_px": 1, "insertion_depth_m": 0, "pregrasp_offset_m": 0.080,
                              "jaw_contact_half_span_m": 0.020,
                              "opening_clearance_m": 0.024, "max_jaw_width_m": 0.09},
        gripper_rs_config={}, limits=DepthWindow(0.07, 0.65, 30), arm_profile=None,
    )
    v, u = np.nonzero(mask)
    detection = Detection("water bottle", 0.9, (u.min(), v.min(), u.max(), v.max()), mask)
    return observer, sample, detection


def fake_ik(monkeypatch):
    monkeypatch.setattr(grasp_preview, "check_ik", lambda *args: {
        "status": "ik_preview_ready", "pregrasp_joints_rad": [0] * 6, "grasp_joints_rad": [0] * 6,
    })


@pytest.mark.parametrize("minimum,accepted", [(.0882, True), (.10, False)])
def test_minimum_opening_preserves_the_soft_limit(monkeypatch, minimum, accepted):
    mask = np.zeros((220, 200), dtype=bool)
    mask[30:190, 80:120] = True
    observer, sample, detection = scene(mask, np.full(mask.shape, .4))
    observer.grasp_preview_config["minimum_jaw_opening_m"] = minimum
    fake_ik(monkeypatch)
    if accepted:
        report = grasp_preview.preview_grasp_instance(observer, sample, detection, section=obb_sections(mask)[0])
        assert report["required_jaw_opening_m"] == pytest.approx(minimum)
        assert report["jaw_opening_angle_rad"] == pytest.approx(4.9)
    else:
        with pytest.raises(ValueError, match="soft limit"):
            grasp_preview.preview_grasp_instance(observer, sample, detection, section=obb_sections(mask)[0])


def test_wide_middle_falls_back_to_a_narrow_mask_supported_section(monkeypatch):
    mask = np.zeros((400, 240), dtype=bool)
    mask[20:380, 105:135] = True
    mask[196:204, 60:180] = True
    observer, sample, detection = scene(mask, np.full(mask.shape, 0.4))
    observer.yolo = SimpleNamespace(classes=["water bottle"])
    observer.arm_profile = "test-urdf"
    observer.detector = SimpleNamespace(detect=lambda frame: [detection])
    fake_ik(monkeypatch)

    result = grasp_preview.preview_wrist_grasp(observer, "water bottle", sample=sample)

    assert result["status"] == "ik_preview_ready"
    assert result["candidate_attempts"][0]["status"] == "target_too_wide"
    assert result["candidate"]["section_fraction"] == 0.35
    assert result["required_jaw_opening_m"] < 0.0882


def test_each_section_uses_local_depth_and_missing_local_depth_cannot_execute(monkeypatch):
    mask = np.zeros((200, 120), dtype=bool)
    mask[20:180, 45:75] = True
    sections = obb_sections(mask)
    depth = np.full(mask.shape, 0.5)
    depth[sections[1].mask] = 0.3
    observer, sample, detection = scene(mask, depth)
    fake_ik(monkeypatch)
    result = grasp_preview.preview_grasp_instance(observer, sample, detection, section=sections[1])
    assert result["grasp_depth_m"] == pytest.approx(0.3)
    assert np.asarray(result["grasp_base_matrix"])[2, 3] == pytest.approx(0.3)

    depth[sections[1].mask] = np.nan
    result = grasp_preview.preview_grasp_instance(observer, sample, detection, section=sections[1],
                                                  finger_depth_mask=sections[1].mask)
    assert result["status"] == "insufficient_grasp_width_depth"
    assert result["jaw_width_depth_pixels"] == 0
    assert result["occluded_grasp_band_pixels"] >= 30


@pytest.mark.parametrize("label", ["yellow banana", "marker pen", "plastic test tube"])
def test_mask_vertical_uses_mask_depth_and_vertical_insertion_for_any_label(monkeypatch, label):
    mask = np.zeros((200, 120), dtype=bool)
    mask[20:180, 58:83] = True
    section = obb_sections(mask)[0]
    depth = np.full(mask.shape, 0.44)
    depth[section.mask] = 0.40
    observer, sample, detection = scene(mask, depth)
    observer.grasp_preview_config["pose_strategy"] = "mask_vertical"
    observer.grasp_preview_config["depth_reference"] = "object"
    detection = replace(detection, label=label)
    sample.base_from_optical[:3, :3] = cv2.Rodrigues(np.array([2.6, 0.0, 0.0]))[0]
    fake_ik(monkeypatch)

    result = grasp_preview.preview_grasp_instance(observer, sample, detection, section=section,
                                                  approach_tilt_ratio=0.35, insertion_m=0.005)

    assert result["status"] == "ik_preview_ready"
    assert result["pose_strategy"] == "mask_vertical"
    assert result["target"] == label
    assert result["grasp_depth_m"] == pytest.approx(0.44)
    grasp = np.array(result["grasp_base_matrix"])
    expected, _ = section.pose(0.44, sample.frame.intrinsics)
    surface = sample.base_from_optical @ expected
    np.testing.assert_allclose(grasp[:3, 0], [0.0, 0.0, -1.0], atol=1e-10)
    np.testing.assert_allclose(grasp[:3, 3] - surface[:3, 3], [0.0, 0.0, -0.005], atol=1e-10)
    np.testing.assert_allclose(grasp[:3, :3].T @ grasp[:3, :3], np.eye(3), atol=1e-10)

    depth[section.mask] = np.nan
    result = grasp_preview.preview_grasp_instance(observer, sample, detection, section=section)
    assert result["status"] == "insufficient_grasp_width_depth"


def test_target_offset_moves_tcp_in_camera_right_and_recomputes_jaw_clearance(monkeypatch):
    mask = np.zeros((200, 120), dtype=bool)
    mask[20:180, 45:75] = True
    observer, sample, detection = scene(mask, np.full(mask.shape, 0.4))
    detection = replace(detection, label="marker pen")
    sample.base_from_optical[:3, :3] = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]
    section = obb_sections(mask)[0]
    fake_ik(monkeypatch)
    original = grasp_preview.preview_grasp_instance(observer, sample, detection, section=section)
    observer.grasp_preview_config["target_offsets_camera_m"] = {"marker pen": [0.003, 0, 0]}

    shifted = grasp_preview.preview_grasp_instance(observer, sample, detection, section=section)

    difference = np.asarray(shifted["grasp_base_matrix"])[:3, 3] - np.asarray(original["grasp_base_matrix"])[:3, 3]
    np.testing.assert_allclose(difference, [0, 0.003, 0], atol=1e-12)
    assert shifted["required_jaw_opening_m"] > original["required_jaw_opening_m"]
    assert shifted["target_offset_camera_m"] == [0.003, 0, 0]
