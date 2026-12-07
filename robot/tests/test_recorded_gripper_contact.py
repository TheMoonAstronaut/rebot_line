import importlib.util
import json
from pathlib import Path

import pytest

from rebot_line_robot.gripper_cycle import GripperSettings
from rebot_line_robot.perception.observe import read_config


@pytest.mark.parametrize("name,expected", [
    ("pen-held", "holding"), ("empty", "empty_grasp"),
    ("missed-banana", "empty_grasp"), ("place", "released"),
])
def test_recorded_grasps_agree_with_image_and_onsite_ground_truth(name, expected):
    root = Path(__file__).resolve().parents[2]
    records = root / ".scratch/robot-skills/replay"
    spec = importlib.util.spec_from_file_location("recorded_jaw_replay", records / "replay_gripper.py")
    replay = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(replay)
    config = read_config(root / "robot/configs/skills/wrist_pick_and_place.yaml")
    settings = GripperSettings(config["grasp_preview"]["max_jaw_width_m"], **config["gripper_rs"])
    release = None
    if name == "place":
        events = [json.loads(line) for line in (records / "place-events.jsonl").read_text().splitlines()]
        opening = next(e["place_preflight"]["grasp"]["required_jaw_opening_m"] for e in events if "place_preflight" in e)
        release = next(e["t_s"] for e in events if e.get("state") == "place_releasing")
    else:
        opening = json.loads((records / f"{name}-report.json").read_text())["requested_opening_m"]

    result = replay.replay(settings, name, opening, release_at=release)

    assert result["state"] == expected
    assert result["gripper_reset_recorded"]
