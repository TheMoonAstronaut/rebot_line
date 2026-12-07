"""Replay the recorded motor 7 feedback through the current gripper cycle."""

import argparse
import gzip
import json
from pathlib import Path

from rebot_line_robot.gripper_cycle import GripperCycle, GripperFeedback, GripperSettings
from rebot_line_robot.perception.observe import read_config


RECORDS = Path(__file__).resolve().parent


def feedback(row: dict) -> GripperFeedback:
    return GripperFeedback(row["position_rad"], row["velocity_rad_s"], row["t_s"], row["drive_torque_nm"])


def replay(settings, name, opening_m, *, release_at=None) -> dict:
    with gzip.open(RECORDS / f"{name}-jaw.jsonl.gz", "rt") as trace:
        rows = [json.loads(line) for line in trace]
    closing_torque_cutoff = (settings.close_torque_nm + settings.hold_torque_nm) / 2
    start_index = next(i for i, row in enumerate(rows) if row.get("feedforward_nm", 0) < closing_torque_cutoff)
    before_close = rows[start_index - 1]
    started = before_close["t_s"]
    cycle = GripperCycle(settings)
    cycle.start(opening_m, started)
    cycle.update(started, feedback(before_close))
    if not cycle.request_close(started):
        raise RuntimeError(f"{name}: no settled open position at the recorded closure")

    transitions = {}
    released = False
    reset = False
    for row in rows[start_index:]:
        now = row["t_s"]
        if row["mode"] == 0:
            reset = row["fault_bits"] == 0
            break
        if row["mode"] != 2 or row["fault_bits"]:
            raise RuntimeError(f"{name}: unexpected gripper drive mode or fault during replay")
        if release_at is not None and not released and now >= release_at:
            if not cycle.request_release(release_at):
                raise RuntimeError(f"{name}: replay did not authorize the recorded release")
            released = True
        state = cycle.update(now, feedback(row))
        transitions.setdefault(state, {
            "since_close_s": round(now - started, 3),
            "position_rad": row["position_rad"],
            "torque_nm": row["drive_torque_nm"],
        })
    return {"state": cycle.state, "transitions": transitions, "gripper_reset_recorded": reset}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    args = parser.parse_args()
    config = read_config(args.config)
    settings = GripperSettings(config["grasp_preview"]["max_jaw_width_m"], **config["gripper_rs"])
    events = [json.loads(line) for line in (RECORDS / "place-events.jsonl").read_text().splitlines()]
    plan = next(event["place_preflight"] for event in events if "place_preflight" in event)
    release = next(event["t_s"] for event in events if event.get("state") == "place_releasing")
    place = replay(settings, "place", plan["grasp"]["required_jaw_opening_m"], release_at=release)
    results = {"place": place}
    pen_report = json.loads((RECORDS / "pen-held-report.json").read_text())
    results["pen-held"] = replay(settings, "pen-held", pen_report["requested_opening_m"])
    for name in ("empty", "missed-banana"):
        report = json.loads((RECORDS / f"{name}-report.json").read_text())
        results[name] = replay(settings, name, report["requested_opening_m"])

    print(json.dumps(results, indent=2, allow_nan=False))
    recorded_parking = json.loads((RECORDS / "place-parked-reset.json").read_text())
    completed = any(event.get("status") == "released" and event.get("trial") == "wrist_pick_and_place" for event in events)
    passed = (
        completed and recorded_parking["reset_motor_ids"] == list(range(1, 8)) and not recorded_parking["pending_home"]
        and place["state"] == "released" and "holding" in place["transitions"] and place["gripper_reset_recorded"]
        and results["pen-held"]["state"] == "holding" and results["pen-held"]["gripper_reset_recorded"]
        and all(results[name]["state"] == "empty_grasp" and "holding" not in results[name]["transitions"]
                and results[name]["gripper_reset_recorded"] for name in ("empty", "missed-banana"))
    )
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
