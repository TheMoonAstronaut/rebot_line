import copy

import cv2
import numpy as np
import pytest

from rebot_line_robot.perception.line_x import LineXModel, observe_line_x
from rebot_line_robot.perception.rgbd import RgbdFrame
from rebot_line_robot.perception.yolo import Detection


def setup_model():
    k = np.array([[100., 0, 50], [0, 100., 50], [0, 0, 1]])
    frame = RgbdFrame(np.zeros((100, 100, 3), np.uint8), np.ones((100, 100), np.float32), k,
                     optical_frame="top_optical", camera_model="Gemini 305", serial="test",
                     frame_t_s=10., timestamp_kind="host_receipt")
    profile = dict(version=1, commissioned=False, coordinate_frame="test_x", camera_model=frame.camera_model,
                   serial=frame.serial, optical_frame=frame.optical_frame, evidence="test_fixture",
                   image_wh=[100, 100], K=k.tolist(), axis_camera_unit=[1, 0, 0], origin_camera_m=[0, 0, 0],
                   H_board_m_from_rectified_pixel=[[.01, 0, -.5], [0, .01, -.5], [0, 0, 1]],
                   axis_board_xy_unit=[1, 0], origin_board_xy_m=[0, 0],
                   depth_window_m=[.1, 3], minimum_depth_pixels=10,
                   base_reference=dict(mode="static_visual_roi", roi_normalized_xyxy=[.70, .70, .80, .80],
                                       valid_only_while_slide_parked=True))
    return frame, LineXModel(profile)


def mask_at(center):
    mask = np.zeros((100, 100), bool)
    mask[25:36, center-5:center+6] = True
    return mask


def test_person_x_remains_same_for_same_physical_x_at_different_optical_depths():
    frame, model = setup_model()
    # X=.2m -> u=70 at Z=1m, u=90 at Z=.5m. A tabletop homography alone would drift.
    x_far, _ = model.surface_x(frame, mask_at(70))
    frame.depth_m[mask_at(90)] = .5
    x_near, _ = model.surface_x(frame, mask_at(90))
    assert x_far == pytest.approx(.2)
    assert x_near == pytest.approx(.2)


def test_tabletop_x_is_independent_of_depth_and_wrong_identity_is_refused():
    frame, model = setup_model()
    frame.depth_m[:] = 0
    assert model.table_x(frame, [70, 30]) == pytest.approx(.2)
    assert model.surface_x(frame, mask_at(70))[0] is None
    profile = {**model.profile, "serial": "wrong"}
    with pytest.raises(ValueError, match="identity"):
        LineXModel(profile).table_x(frame, [70, 30])
    profile = {**model.profile, "image_wh": [200, 100]}
    with pytest.raises(ValueError, match="grid"):
        LineXModel(profile).table_x(frame, [70, 30])


def test_scalar_output_tracks_relative_motion_and_does_not_return_xyz():
    frame, model = setup_model()
    settings = {}
    def report(center):
        return observe_line_x(frame, [Detection("person", .9, (0, 0, 1, 1), mask_at(center))],
                              model, settings, source="rgbd_replay")
    left, right = report(30), report(60)
    assert right["person"]["x_m"] - left["person"]["x_m"] == pytest.approx(.3)
    assert right["base"]["x_m"] == left["base"]["x_m"]
    assert right["person_relative_base_x_m"] - left["person_relative_base_x_m"] == pytest.approx(.3)
    assert right["observation_only"] is True
    assert "candidate" in right["x_calibration_status"]
    assert "xyz" not in str(right) and "y_m" not in right and "z_m" not in right


def test_multiple_people_never_select_one_or_reuse_old_person_x():
    frame, model = setup_model()
    detection = Detection("person", .9, (0, 0, 1, 1), mask_at(50))
    result = observe_line_x(frame, [detection, detection], model, {}, source="rgbd_replay")
    assert result["person"]["status"] == "ambiguous"
    assert result["person"]["x_m"] is None
    assert result["person_relative_base_x_m"] is None
    result = observe_line_x(frame, [], model, {}, source="rgbd_replay")
    assert result["person"]["status"] == "no_match"
    assert result["person"]["x_m"] is None


def test_x_model_does_not_accept_a_moving_base_claim_or_non_unit_axis():
    _, model = setup_model()
    profile = copy.deepcopy(model.profile)
    profile["base_reference"]["valid_only_while_slide_parked"] = False
    with pytest.raises(ValueError, match="parked"):
        LineXModel(profile)
    with pytest.raises(ValueError, match="unit"):
        LineXModel({**model.profile, "axis_camera_unit": [2, 0, 0]})


def test_base_fiducial_x_needs_no_depth_and_duplicate_id_is_rejected():
    from rebot_line_robot.perception.line_x import base_observation_x
    frame, model = setup_model()
    base = dict(mode="aruco_marker", dictionary="DICT_4X4_50", marker_id=10, marker_length_m=.08,
                base_center_x_minus_marker_center_x_m=.1)
    model = LineXModel({**model.profile, "base_reference": base})
    frame.depth_m[:] = 0
    frame.bgr[:] = 255
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), 10, 28)
    frame.bgr[35:63, 60:88] = marker[:, :, None]
    report = base_observation_x(frame, model)
    assert report["status"] == "marker_observed"
    assert report["x_m"] == pytest.approx(.1 + (.08 / 27) * (73.5 - 50), abs=.005)
    frame.bgr[35:63, 10:38] = marker[:, :, None]
    report = base_observation_x(frame, model)
    assert report["status"] == "ambiguous_marker" and report["x_m"] is None


def test_base_fiducial_does_not_fall_back_to_roi_when_marker_disappears():
    from rebot_line_robot.perception.line_x import base_observation_x
    frame, model = setup_model()
    base = dict(mode="aruco_marker", dictionary="DICT_4X4_50", marker_id=10, marker_length_m=.08,
                base_center_x_minus_marker_center_x_m=0.)
    model = LineXModel({**model.profile, "base_reference": base})
    assert base_observation_x(frame, model)["status"] == "marker_not_found"
    with pytest.raises(ValueError, match="measured"):
        LineXModel({**model.profile, "base_reference": {**base, "base_center_x_minus_marker_center_x_m": None}})
