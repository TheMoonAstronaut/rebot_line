from pathlib import Path

import numpy as np
import pytest

from rebot_line_robot.geometry import fixed_transform
from rebot_line_robot.joint_feedback import STATIC_HOST_BRACKET, JointRead, static_pose
from rebot_line_robot.perception.localization import DepthWindow, locate_mask
from rebot_line_robot.perception.observe import base_transform
from rebot_line_robot.perception.rgbd import RgbdFrame, WristPose, load_replay, save_frame


ROBOT = Path(__file__).resolve().parents[1]


def test_mask_depth_position_and_missing_depth():
    k = np.array([[100.0, 0, 5], [0, 100.0, 5], [0, 0, 1]])
    depth = np.full((16, 16), 0.4)
    frame = RgbdFrame(np.zeros((16, 16, 3), dtype=np.uint8), depth, k)
    mask = np.zeros((16, 16), dtype=bool)
    mask[5:12, 6:13] = True  # centered at pixel (9, 8)
    depth[5, 6:13] = 0.6  # background artifacts on one mask edge
    position, count = locate_mask(frame, mask, DepthWindow(0.07, 0.65, 9))
    np.testing.assert_allclose(position, [0.016, 0.012, 0.4])
    assert count == 25
    depth[mask] = np.nan
    assert locate_mask(frame, mask, DepthWindow(0.07, 0.65, 9)) == (None, 0)


def test_fixed_chain_matches_independent_urdf_kinematics():
    pin = pytest.importorskip("pinocchio")
    import yaml
    profile = ROBOT / 'configs/cameras/d405.yaml'
    urdf = (profile.parent / yaml.safe_load(profile.read_text())['wrist_urdf']).resolve()
    model = pin.buildModelFromUrdf(str(urdf))
    data = model.createData()
    pin.framesForwardKinematics(model, data, pin.neutral(model))
    optical = "camera_color_optical_frame"
    parent, child = (data.oMf[model.getFrameId(name)] for name in ("gripper_end", optical))
    np.testing.assert_allclose(fixed_transform(urdf, "gripper_end", optical), (parent.inverse() * child).homogeneous)


def test_time_skew_prevents_base_coordinates_before_loading_models():
    frame = RgbdFrame(
        np.zeros((4, 4, 3), dtype=np.uint8), np.ones((4, 4)), np.eye(3),
        frame_t_s=100.0, timestamp_kind="synchronized_capture",
    )
    pose = WristPose(np.zeros(6), [f"joint{i}" for i in range(1, 7)], 99.8)
    transform, status = base_transform(frame, pose, Path("missing"), Path("missing"), 0.05)
    assert transform is None
    assert status == "pose_too_far_from_frame"


def test_static_read_window_requires_fresh_stable_feedback():
    before = JointRead(9.90, 9.95, np.full(6, 0.2))
    after = JointRead(10.00, 10.05, np.full(6, 0.201))
    pose, status, metrics = static_pose(before, after, 10.0, 0.18, 0.003)
    assert status == "static_pose_available"
    np.testing.assert_allclose(pose, np.full(6, 0.2005))
    assert metrics["max_joint_change_rad"] == pytest.approx(0.001)

    moved = JointRead(after.start_s, after.end_s, np.full(6, 0.22))
    assert static_pose(before, moved, 10.0, 0.18, 0.003)[:2] == (None, "arm_not_stationary")
    assert static_pose(before, after, 10.0, 0.08, 0.003)[:2] == (None, "pose_samples_too_far_from_frame")
    assert static_pose(before, after, 10.01, 0.18, 0.003)[:2] == (None, "pose_does_not_bracket_frame")


def test_replay_preserves_verified_static_pose_and_requires_its_method(tmp_path, monkeypatch):
    frame = RgbdFrame(
        np.zeros((4, 4, 3), dtype=np.uint8), np.ones((4, 4)), np.eye(3),
        frame_t_s=10.0, timestamp_kind="host_receipt",
    )
    joints = [f"joint{i}" for i in range(1, 7)]
    path = tmp_path / "frame.npz"
    matrix = np.eye(4)
    monkeypatch.setattr("rebot_line_robot.perception.observe.nominal_base_transform", lambda *_: (matrix, "nominal_urdf"))

    save_frame(path, frame, WristPose(np.zeros(6), joints, 10.0))
    saved_frame, saved_pose = load_replay(path)
    assert base_transform(saved_frame, saved_pose, Path("unused"), Path("unused"), 0.05) == (None, "no_synchronized_pose")

    save_frame(path, frame, WristPose(np.full(6, 0.25), joints, 10.0, STATIC_HOST_BRACKET))
    saved_frame, saved_pose = load_replay(path)
    transform, status = base_transform(saved_frame, saved_pose, Path("unused"), Path("unused"), 0.05)
    assert saved_pose.joint_names == joints
    np.testing.assert_array_equal(saved_pose.q_rad, np.full(6, 0.25))
    assert status == "nominal_urdf_static_replay"
    np.testing.assert_array_equal(transform, matrix)
