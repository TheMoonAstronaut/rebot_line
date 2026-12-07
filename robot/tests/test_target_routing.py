import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import numpy as np
import pytest

from rebot_line_robot.skills.wrist_pick_and_place import lift_worker


@pytest.mark.parametrize("label", ["water bottle", "cup", "tool"])
def test_exact_labels_are_normalized_and_not_replaced_with_banana(label):
    assert lift_worker.validate_target(f" {label.upper()} ", ["yellow banana", label, "box"]) == label


@pytest.mark.parametrize("target", ["box", "unknown", ""])
def test_session_rejects_invalid_targets_before_opening_hardware(target):
    root = Path(__file__).resolve().parents[2]
    result = subprocess.run([
        sys.executable, str(root / "robot/scripts/ready_session.py"), "--live", "--pick-place",
        "--arm-config", str(root / "robot/configs/arm_rs.yaml"), "--wrc-config", "/unused",
        "--lift-config", str(root / "robot/configs/skills/wrist_pick_and_place.yaml"),
        "--camera-profile", str(root / "robot/configs/cameras/d405.yaml"), "--target", target,
    ], capture_output=True, text=True)
    assert result.returncode == 2
    assert "exact configured detector label other than box" in result.stderr
    assert not result.stdout


def test_on_top_session_rejects_its_destination_as_a_grasp_target_before_can():
    root = Path(__file__).resolve().parents[2]
    result = subprocess.run([
        sys.executable, str(root / "robot/scripts/ready_session.py"), "--live", "--pick-place",
        "--arm-config", str(root / "robot/configs/arm_rs.yaml"), "--wrc-config", "/unused",
        "--lift-config", str(root / "robot/configs/skills/wrist_place_on_top.yaml"),
        "--camera-profile", str(root / "robot/configs/cameras/d405.yaml"), "--target", "green box",
    ], capture_output=True, text=True)
    assert result.returncode == 2
    assert "separate configured destination" in result.stderr
    assert not result.stdout


def test_worker_and_backup_observation_keep_the_requested_target(monkeypatch):
    seen = []
    sample = SimpleNamespace(base_from_optical=np.eye(4), frame=SimpleNamespace(bgr=None))
    observer = SimpleNamespace(replay="frame", capture_replay=lambda: sample,
                               detector=SimpleNamespace(detect=lambda _: []))

    def plan(observer, target, *args, **kwargs):
        seen.append(target)
        return {"status": "no_pick_and_place_with_verified_clearance",
                "observation_fallback": {"eligible": True}}, {}

    def backup(observer, target, *args, **kwargs):
        seen.append(target)
        visibility = {"recorded": {"distance_p10_px": 10, "visible_fraction": 0.8},
                      "backup": {"distance_p10_px": 20, "visible_fraction": 0.9}}
        return {"status": "observation_pose_preview_passed",
                "projected_visibility": {"target": visibility, "box": visibility}}, {"backup": True}

    monkeypatch.setattr(lift_worker, "prepare_pick_and_place", plan)
    monkeypatch.setattr(lift_worker, "plan_observation_pose", backup)
    result, legs = lift_worker.prepare_place_plan(observer, "config", "wrc", np.zeros(6), None,
                                                 allow_backup=True, target="water bottle")
    assert seen == ["water bottle", "water bottle"]
    assert result["status"] == lift_worker.BACKUP_OBSERVATION_READY
    assert legs == {"backup": True}


@pytest.mark.parametrize("returned_target", ["water bottle", "yellow banana"])
def test_live_worker_receives_target_and_rejects_mismatched_plans(monkeypatch, returned_target):
    def run(command, **kwargs):
        assert command[command.index("--target") + 1] == "water bottle"
        return SimpleNamespace(returncode=0, stdout=json.dumps({"report": {
            "source": "live_d405", "target": returned_target,
            "status": "no_pick_and_place_with_verified_clearance"}, "legs": {}}))

    monkeypatch.setattr(lift_worker.subprocess, "run", run)
    args = (Path("arm"), Path("skill"), Path("camera"), Path("wrc"), np.zeros(6))
    if returned_target != "water bottle":
        with pytest.raises(RuntimeError, match="different target"):
            lift_worker.prepare_live_lift(*args, place=True, target="water bottle")
    else:
        report, legs, _ = lift_worker.prepare_live_lift(*args, place=True, target="water bottle")
        assert report["target"] == "water bottle"
        assert legs == {}
