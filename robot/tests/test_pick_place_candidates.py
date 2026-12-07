from types import SimpleNamespace

import numpy as np
import pytest

from rebot_line_robot.skills.wrist_pick_and_place import pick_place_preflight as preflight
from rebot_line_robot import wrist_task_profile


def test_transport_release_retries_with_centered_pitch_after_sdk_rejection(monkeypatch):
    sample = SimpleNamespace(frame=SimpleNamespace(frame_t_s=1, bgr=None), joints_rad=np.zeros(6),
                             base_from_optical=np.eye(4))
    observer = SimpleNamespace(arm_profile="arm", replay="record", limits=None, capture_replay=lambda: sample,
                               detector=SimpleNamespace(detect=lambda _: [SimpleNamespace(label="box", mask=None)]))
    config = {"scene_clearance": {"depth_margin_m": 0.003},
              "pick_place_preflight": {"box_rim_margin_m": 0.012, "landing_margin_m": 0.005,
                  "release_yaw_offsets_deg": [0, 15], "transport_release_pitch_offsets_deg": [0, -10],
                  "release_duration_s": 1, "return_to_ready_duration_s": 1}}
    monkeypatch.setattr(preflight, "read_config", lambda _: config)
    monkeypatch.setattr(wrist_task_profile, "task_runtime_evidence", lambda *args: {})
    monkeypatch.setattr(preflight, "box_release_geometry", lambda *args: (
        "box_geometry_ready", (np.zeros(3), 0.05, np.zeros(3), np.eye(4), np.eye(4))))
    floor = np.float32([[0.3, 0.1], [0.6, 0.1], [0.6, 0.3], [0.3, 0.3]])
    drop = preflight.BoxDrop(np.zeros(2), np.eye(2), floor.min(axis=0), floor.max(axis=0), floor, 0.05, 0.012, 0.003)
    monkeypatch.setattr(preflight, "points_in_base", lambda *args: np.column_stack([floor, np.zeros(4)]))
    monkeypatch.setattr(preflight, "estimate_box_drop", lambda *args: drop)
    checked = []
    clearance = SimpleNamespace(sample=sample, fingers=np.zeros((8, 3)),
                                check=lambda legs, release, **kwargs: checked.append(release) or {"status": "passed"})
    monkeypatch.setattr(preflight, "DepthClearance", lambda *args: clearance)

    def plan(_arm, _workspace, _q, goals):
        release = goals[0][1]
        if np.isclose(release[2, 0], 0):
            return [{"stage": "lower", "status": "sdk_path_unavailable"}], {}
        return [{"stage": stage, "status": "passed"} for stage in ("lower", "retreat", "return_to_mechanical_zero")], {
            "checked_path": True}

    monkeypatch.setattr(preflight, "plan_sdk_legs", plan)
    result, legs = preflight.prepare_transport_release(
        observer, "yellow banana", "config", "wrc", np.zeros(6), np.zeros((8, 3)))
    assert result["status"] == "transport_release_preflight_passed"
    assert result["candidate"]["pitch_offset_deg"] == -10
    assert result["release_candidates"][0]["stages"] == [{"stage": "lower", "status": "sdk_path_unavailable"}]
    assert len(checked) == 1
    np.testing.assert_allclose(checked[0][:2, 3], [0.45, 0.2], atol=1e-7)
    assert legs == {"checked_path": True}


@pytest.mark.parametrize("failures,expected,strategy", [
    (["clearance", "passed"], "trajectory_preflight_passed", "obb"),
    (["ik_then_passed", "clearance"], "trajectory_preflight_passed", "obb"),
    (["depth", "clearance"], "no_pick_and_place_with_verified_clearance", "obb"),
    (["depth", "depth"], "no_pick_and_place_with_verified_clearance", "obb"),
    (["unexplained_depth", "unexplained_depth"], "no_pick_and_place_with_verified_clearance", "obb"),
    (["clearance", "passed"], "trajectory_preflight_passed", "auto"),
])
def test_candidates_require_complete_clearance_and_fallback_remains_perception_only(monkeypatch, failures, expected, strategy):
    shape = (20, 20)
    mask = np.ones(shape, dtype=bool)
    sample = SimpleNamespace(frame=SimpleNamespace(frame_t_s=1), joints_rad=np.zeros(6),
                             base_from_optical=np.eye(4))
    detections = [SimpleNamespace(label="water bottle", mask=mask), SimpleNamespace(label="box", mask=mask)]
    observer = SimpleNamespace(arm_profile="arm", replay="record", limits=SimpleNamespace(minimum_pixels=30))
    config = {"grasp_preview": {"pose_strategy": strategy},
              "scene_clearance": {"insertion_candidates_m": [0.005, 0.0], "depth_margin_m": 0.003},
              "pick_place_preflight": {"approach_tilt_ratio": 0.35, "box_rim_margin_m": 0.012,
                  "carried_object_padding_m": 0.012, "landing_margin_m": 0.005, "pickup_lift_m": 0.075,
                  "pregrasp_duration_s": 1, "grasp_duration_s": 1, "pickup_lift_duration_s": 1,
                  "lift_to_ready_duration_s": 1, "release_duration_s": 1, "return_to_ready_duration_s": 1}}
    monkeypatch.setattr(preflight, "read_config", lambda _: config)
    monkeypatch.setattr(preflight, "points_in_base", lambda *args: np.array([[0, 0, 0], [0.02, 0.02, 0.02]]))
    monkeypatch.setattr(preflight, "grasp_sections", lambda *args: [
        SimpleNamespace(describe=lambda: {"index": 0}, index=0),
        SimpleNamespace(describe=lambda: {"index": 1}, index=1),
    ])

    class Clearance:
        fingers = np.zeros((8, 3))
        finger_depth_mask = np.zeros(shape, dtype=bool)
        def __init__(self, *args): self.sample = sample
        def check(self, legs, grasp, **kwargs):
            return {"status": "passed" if grasp[1, 3] == 0 and failures[int(grasp[0, 3])] in {"passed", "ik_then_passed"}
                    else "insufficient_clearance"}

    monkeypatch.setattr(preflight, "DepthClearance", Clearance)
    monkeypatch.setattr(preflight, "estimate_box_drop", lambda *args: SimpleNamespace(rim_z=0.05, rim_margin=0.012))
    monkeypatch.setattr(preflight, "_center_release", lambda release, *args: (release.copy(), 0.01))
    monkeypatch.setattr(preflight, "plan_sdk_legs", lambda *args, **kwargs: (
        [{"status": "passed", "planned_motion_s": 1}] * 10, {"all_checked_stages": True}))

    def preview(*args, section, **kwargs):
        if failures[section.index] in {"depth", "unexplained_depth"}:
            return {"status": "grasp_preview_failed", "grasp": {
                "status": "insufficient_grasp_width_depth", "jaw_width_depth_pixels": 24,
                "occluded_grasp_band_pixels": 8 if failures[section.index] == "depth" else 0}}
        if failures[section.index] == "ik_then_passed" and kwargs["insertion_m"] > 0:
            return {"status": "grasp_preview_failed", "grasp": {"status": "ik_unreachable"}}
        pose = np.eye(4); pose[0, 3] = section.index
        pose[1, 3] = float(kwargs["pose_strategy"] == "mask_vertical")
        return {"status": "endpoint_preview_ready", "grasp": {"grasp_base_matrix": pose.tolist(),
            "pregrasp_base_matrix": pose.tolist(), "required_jaw_opening_m": 0.05},
            "place": {"release_base_matrix": pose.tolist(), "lift_to_ready_base_matrix": pose.tolist(),
                      "box_floor_base_xyz_m": [0, 0, 0], "observed_rim_z_m": 0.05}}

    monkeypatch.setattr(preflight, "preview_wrist_pick_and_place", preview)
    result, legs = preflight.prepare_pick_and_place(observer, "water bottle", "config", "wrc",
                                                    sample=sample, detections=detections)
    assert result["status"] == expected
    assert result["target"] == "water bottle"
    assert result["observation_fallback"]["eligible"] == (failures == ["depth", "depth"])
    if expected == "trajectory_preflight_passed":
        retry_ik = failures[0] == "ik_then_passed"
        skipped_vertical = 4 if strategy == "auto" else 0
        assert len(result["clearance_candidates"]) == (2 if retry_ik else 3) + skipped_vertical
        assert [a["pose_strategy"] for a in result["clearance_candidates"][:skipped_vertical]] == ["mask_vertical"] * skipped_vertical
        assert result["clearance_candidates"][-1]["pose_strategy"] == "obb"
        assert result["clearance_candidates"][-1]["candidate"] == {"index": 0 if retry_ik else 1}
        assert legs == {"all_checked_stages": True}
    else:
        assert legs == {}
