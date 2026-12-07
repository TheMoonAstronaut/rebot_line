from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from rebot_line_robot.perception.orbbec import (
    decode_color, distortion_coefficients, rectify_pair, validate_profile,
)
from rebot_line_robot.perception.rgbd import RgbdFrame, load_replay, save_frame
from rebot_line_robot.perception.top_scene import analyze, line_transform
from rebot_line_robot.perception.yolo import Detection


def sample_frame():
    return RgbdFrame(np.zeros((40, 60, 3), np.uint8), np.ones((40, 60), np.float32),
                     np.array([[80., 0, 30], [0, 80., 20], [0, 0, 1]]),
                     optical_frame="top_camera_color_optical_frame", camera_model="Gemini 305",
                     frame_t_s=12., timestamp_kind="host_receipt", serial="test-camera",
                     capture_metadata={"color_device_t_s": 9.1, "depth_device_t_s": 9.102,
                                       "output_distortion": "none"})


def test_replay_retains_top_identity_clocks_and_no_arm_pose(tmp_path):
    frame = sample_frame()
    path = tmp_path / "frame.npz"
    save_frame(path, frame)
    result, pose = load_replay(path)
    assert pose is None
    assert result.capture_metadata == frame.capture_metadata
    assert result.optical_frame == frame.optical_frame
    assert result.timestamp_kind == "host_receipt"
    np.testing.assert_array_equal(result.depth_m, frame.depth_m)


def test_bgr_is_not_swapped_and_mjpg_is_decoded():
    formats = SimpleNamespace(BGR=1, RGB=2, YUYV=3, MJPG=4)
    image = np.full((4, 6, 3), [12, 76, 212], dtype=np.uint8)
    frame = SimpleNamespace(get_width=lambda: 6, get_height=lambda: 4, get_format=lambda: formats.BGR,
                            get_data=lambda: image.tobytes())
    np.testing.assert_array_equal(decode_color(frame, SimpleNamespace(OBFormat=formats)), image)
    frame.get_format = lambda: formats.MJPG
    encoded = cv2.imencode(".jpg", image)[1]
    frame.get_data = lambda: encoded
    assert np.max(np.abs(decode_color(frame, SimpleNamespace(OBFormat=formats)).astype(int) - image)) < 4


def test_full_k6_distortion_order_and_unsupported_model():
    dist = SimpleNamespace(model=SimpleNamespace(name="BROWN_CONRADY_K6"),
                           k1=1, k2=2, k3=3, k4=4, k5=5, k6=6, p1=.1, p2=.2)
    np.testing.assert_array_equal(distortion_coefficients(dist), [1, 2, .1, .2, 3, 4, 5, 6])
    dist.model.name = "INVERSE_BROWN_CONRADY"
    with pytest.raises(ValueError, match="unsupported"):
        distortion_coefficients(dist)


def test_rectification_preserves_constant_optical_z_and_holes():
    frame = sample_frame()
    depth = frame.depth_m.copy()
    depth[15:25, 25:35] = 0
    _, result = rectify_pair(frame.bgr, depth, frame.intrinsics, np.array([.5, 0, 0, 0, 0, 0, 0, 0]))
    assert set(np.unique(result)) == {0., 1.}  # nearest, no interpolated depths or hole fill
    assert result[20, 30] == 0
    assert result[0, 0] == 0  # unmapped rectified border is unknown


def test_top_identity_is_required_and_uncommissioned_profiles_never_yield_line_x():
    frame = sample_frame()
    assert line_transform(frame, None) == (None, "not_calibrated")
    assert line_transform(frame, {"calibrated": False}) == (None, "not_calibrated")
    profile = dict(calibrated=True, optical_frame=frame.optical_frame, serial=frame.serial,
                   line_frame="test_line", evidence="test calibration", line_from_optical=np.eye(4).tolist())
    matrix, status = line_transform(frame, profile)
    np.testing.assert_array_equal(matrix, np.eye(4))
    assert status == "calibrated_fixed_top_camera"
    with pytest.raises(ValueError, match="identity"):
        line_transform(frame, {**profile, "serial": "wrong"})
    bad = np.eye(4); bad[0, 0] = -1
    with pytest.raises(ValueError, match="rigid"):
        line_transform(frame, {**profile, "line_from_optical": bad.tolist()})


def test_two_papers_remain_ambiguous_without_line_or_base_coordinates():
    frame = sample_frame()
    mask = np.zeros((40, 60), bool); mask[4:18, 4:18] = True
    objects = [Detection("white sheet of paper", .7, (4, 4, 18, 18), mask),
               Detection("white sheet of paper", .6, (25, 4, 39, 18), np.roll(mask, 21, axis=1))]
    settings = {"localization": dict(min_depth_m=.3, max_depth_m=3, min_depth_pixels=10),
                "yolo": {"classes": ["white sheet of paper", "water bottle", "person"]}}
    report = analyze(frame, objects, settings, source="rgbd_replay")
    assert report["selection"]["white sheet of paper"] == "ambiguous"
    assert report["selection"]["water bottle"] == "no_match"
    assert report["line_transform_status"] == "not_calibrated"
    assert all(x["line_x_m"] is None for x in report["detections"])
    assert "no_synchronized" in report["base_transform_status"]


def test_profile_refuses_wrist_frame_and_nonfinite_skew():
    import yaml
    config = yaml.safe_load((Path(__file__).parents[1] / "configs/cameras/gemini305.yaml").read_text())
    validate_profile(config)
    with pytest.raises(ValueError, match="own named"):
        validate_profile({**config, "optical_frame": "camera_color_optical_frame"})
    with pytest.raises(ValueError, match="skew"):
        validate_profile({**config, "max_color_depth_skew_s": float("nan")})


def test_confirmed_roi_selects_tabletop_sheet_but_does_not_hide_duplicate_candidates():
    frame = sample_frame()
    left = np.zeros((40, 60), bool); left[6:16, 6:16] = True
    right = np.roll(left, 30, axis=1)
    objects = [Detection("white sheet of paper", .8, (6, 6, 16, 16), left),
               Detection("white sheet of paper", .7, (36, 6, 46, 16), right)]
    settings = {"localization": dict(min_depth_m=.3, max_depth_m=3, min_depth_pixels=10),
                "yolo": {"classes": ["white sheet of paper"]},
                "destination_region": {"label": "white sheet of paper",
                                       "roi_normalized_xyxy": [0, 0, .5, 1],
                                       "minimum_mask_fraction_inside": .9}}
    report = analyze(frame, objects, settings, source="rgbd_replay")
    assert report["selection"]["white sheet of paper"] == "ambiguous"
    assert report["destination"]["candidate_ids"] == [0]
    assert report["destination"]["status"] == "one_candidate"
    report = analyze(frame, [objects[0], objects[0]], settings, source="rgbd_replay")
    assert report["destination"]["status"] == "ambiguous"
