from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from rebot_line_robot.skills.wrist_pick_and_place.grasp_preview import (
    estimate_box_floor_and_rim,
    grasp_pose,
    measure_jaw_opening,
    preview_grasp_instance,
)
from rebot_line_robot.perception.localization import DepthWindow
from rebot_line_robot.perception.observe import LiveWristFrame
from rebot_line_robot.perception.rgbd import RgbdFrame
from rebot_line_robot.perception.yolo import Detection


def test_grasp_uses_the_narrow_middle_of_the_mask():
    mask = np.zeros((80, 80), dtype=bool)
    mask[10:70, 42:50] = True
    mask[10:22, 32:62] = True
    mask[58:70, 32:62] = True
    k = np.array([[100.0, 0.0, 40.0], [0.0, 100.0, 40.0], [0.0, 0.0, 1.0]])
    grasp, width = grasp_pose(mask, 0.4, k, 0.0)
    assert width == pytest.approx(0.028)
    assert grasp[2, 3] == pytest.approx(0.4)
    np.testing.assert_allclose(grasp[:3, 0], grasp[:3, 3] / np.linalg.norm(grasp[:3, 3]))
    assert np.linalg.det(grasp[:3, :3]) == pytest.approx(1.0)


def test_jaw_opening_measures_the_finger_band_and_allows_for_an_offset_target():
    across = np.linspace(-0.008, 0.026, 1001)
    fruit = np.column_stack((np.full_like(across, 0.005), across, np.zeros_like(across)))
    far_end = np.array([[0.005, 0.065, 0.030]])
    surface = np.vstack((fruit, far_end))
    width, centered, count = measure_jaw_opening(surface, np.eye(4), 0.025, 0.020, 30)
    assert width == pytest.approx(0.03332)
    assert centered == pytest.approx(0.05132)
    assert count == len(fruit)
    assert measure_jaw_opening(far_end, np.eye(4), 0.025, 0.020, 30) is None


def test_insufficient_grasp_depth_counts_only_finger_pixels_inside_the_grasp_band(monkeypatch):
    shape = (21, 21)
    mask = np.zeros(shape, dtype=bool)
    mask[3:18, 3:18] = True
    finger = np.zeros_like(mask)
    finger[10, 10:13] = True
    finger[14, 10:13] = True
    depth = np.full(shape, 0.5)
    depth[10, :] = np.nan
    depth[10, 8:10] = 0.5
    depth[finger] = np.nan
    k = np.array([[100.0, 0.0, 10.0], [0.0, 100.0, 10.0], [0.0, 0.0, 1.0]])
    frame = RgbdFrame(np.zeros((*shape, 3), dtype=np.uint8), depth, k)
    sample = LiveWristFrame(frame, np.eye(4), "test")
    target = Detection("yellow banana", 0.9, (3, 3, 18, 18), mask)
    observer = SimpleNamespace(
        grasp_preview_config={"image_border_px": 1, "insertion_depth_m": 0.0, "jaw_contact_half_span_m": 0.004,
                              "opening_clearance_m": 0.024, "max_jaw_width_m": 0.09},
        gripper_rs_config={}, limits=DepthWindow(0.07, 0.65, 5),
    )
    grasp = np.eye(4)
    grasp[:3, 1:3] = [[0, 0], [0, 1], [-1, 0]]
    grasp[2, 3] = 0.5
    monkeypatch.setattr("rebot_line_robot.skills.wrist_pick_and_place.grasp_preview.grasp_pose", lambda *_: (grasp, 0.03))

    result = preview_grasp_instance(observer, sample, target, finger_depth_mask=finger)

    assert result["status"] == "insufficient_grasp_width_depth"
    assert result["jaw_width_depth_pixels"] == 2
    assert result["occluded_grasp_band_pixels"] == 3


def test_box_floor_and_rim_reject_high_depth_outliers_and_flat_masks():
    mask = np.zeros((80, 80), dtype=bool)
    mask[10:70, 10:70] = True
    ring = cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5)
    depth = np.full(mask.shape, 0.4)
    depth[(ring > 0) & (ring < 13)] = 0.45
    depth[11:19, 20:24] = 0.59
    frame = RgbdFrame(np.zeros((*mask.shape, 3), dtype=np.uint8), depth, np.eye(3))
    sample = LiveWristFrame(frame, np.eye(4), "test")
    limits = DepthWindow(0.07, 0.65, 30)
    floor, rim = estimate_box_floor_and_rim(sample, mask, limits, 0.10)
    assert floor[2] == pytest.approx(0.4)
    assert rim == pytest.approx(0.45)
    depth.fill(0.4)
    assert estimate_box_floor_and_rim(sample, mask, limits, 0.10) is None
