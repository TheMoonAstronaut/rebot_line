#!/usr/bin/env python3
"""Run one slide-linked pick and place after onsite clearance is established."""

from argparse import ArgumentParser
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import json
import os
import sys
import time
from uuid import uuid4

import yaml

from rebot_line_robot.commissioning.reconcile_parked_arm import reconcile_parked_arm
from rebot_line_robot.line_docking.box_tracking import track_box
from rebot_line_robot.line_docking.core import DockingError, axis_position, plan_docking, require
from rebot_line_robot.line_docking.transport import profile_signature, settings as transport_settings
from rebot_line_robot.line_docking.vision import observe_objects
from rebot_line_robot.perception.orbbec import open_gemini
from rebot_line_robot.perception.rgbd import save_frame
from rebot_line_robot.perception.yolo import YoloConfig, YoloDetector
from rebot_line_robot.wrist_task_profile import WristTaskProfile


def read_json(path):
    return json.loads(path.read_text())


def confirm_parked(arm, delay_s):
    from motorbridge import Controller

    if delay_s:
        time.sleep(delay_s)
    parked = reconcile_parked_arm(arm, confirm_stopped=False, controller_factory=Controller)
    require(parked.get("status") == "parked_position_verified" and parked.get("pending_home") is False,
            "parked_arm_required")
    return {"valid": True, "state": "transport_parked", "t_s": time.monotonic(), "arm_readback": parked}


def snapshot(directory, signature):
    state = read_json(directory / "state.json")
    require(state.get("profile_signature") == signature and bool(state.get("bridge_session")),
            "bridge_profile_changed")
    return state


def send_dock(directory, stage, observation, guard):
    request = dict(cmd="DOCK", request_id=uuid4().hex, stage=stage, observation=observation, arm_clearance=guard)
    data = (json.dumps(request, separators=(",", ":"), allow_nan=False) + "\n").encode()
    require(len(data) <= 4096, "request_too_large")
    fd = os.open(directory / "requests.jsonl", os.O_WRONLY | os.O_APPEND)
    try:
        require(os.write(fd, data) == len(data), "short_request_write")
    finally:
        os.close(fd)
    return request["request_id"]


def wait_for_dock(directory, signature, session, request_id, stage, profile, response_offset):
    deadline = time.monotonic() + profile["move_timeout_s"] + profile["settle_s"] + 1
    responses = directory / "responses.jsonl"
    while time.monotonic() < deadline:
        state = snapshot(directory, signature)
        require(state["bridge_session"] == session, "bridge_restarted")
        require(time.monotonic() - state["axis"]["received_at_s"] <= profile["axis_max_age_s"], "axis_stale")
        if state.get("request_id") == request_id and state.get("stage") == stage:
            if state["state"] == "arrived":
                return state
            if state["state"] == "aborted":
                raise DockingError(state.get("reason") or "dock_aborted")
        if responses.exists():
            with responses.open("rb") as stream:
                stream.seek(response_offset)
                for line in stream:
                    if not line.endswith(b"\n"):
                        break
                    response_offset += len(line)
                    event = json.loads(line)
                    if event.get("request_id") == request_id and event.get("event") == "rejected":
                        raise DockingError(event["reason"])
        time.sleep(0.05)
    raise DockingError("dock_confirmation_timeout")


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--station", required=True, type=Path)
    parser.add_argument("--bridge-directory", required=True, type=Path)
    parser.add_argument("--top-calibration", required=True, type=Path)
    parser.add_argument("--box-reference", required=True, type=Path, help="current live top observation directory")
    parser.add_argument("--record-dir", required=True, type=Path)
    parser.add_argument("--task-profile", type=Path, default=Path("robot/configs/tasks/soft_banana_inside_box.yaml"))
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--empty-survey", choices=("pick", "place"), help="run only the selected dock with the arm parked")
    mode.add_argument("--resume-pick-dock", action="store_true", help="start with a physically verified, settled pick dock")
    parser.add_argument("--live", action="store_true", required=True, help="enable the onsite supervised cycle")
    args = parser.parse_args()

    profile = yaml.safe_load(args.station.read_text())
    calibration = yaml.safe_load(args.top_calibration.read_text())
    signature = profile_signature(profile)
    stage = args.empty_survey or "pick"
    corridor = None if args.empty_survey else transport_settings(profile)["verified_slide_interval_mm"]
    arm = WristTaskProfile.load(args.task_profile).files["arm"]
    require(calibration.get("commissioned") is True and calibration["registration_id"] == profile["registration_id"],
            "station_top_calibration_mismatch")
    detector = (YoloDetector(YoloConfig.load(Path("robot/configs/perception/top_docking.yaml")))
                if stage == "pick" and not args.resume_pick_dock else None)
    args.record_dir.mkdir(parents=True, exist_ok=False)
    camera_profile = yaml.safe_load(Path("robot/configs/cameras/gemini336_rgb.yaml").read_text())

    with open_gemini(camera_profile) as capture, ThreadPoolExecutor(max_workers=1) as pool:
        for attempt in range(3):
            frame = capture()
            guard_task = pool.submit(confirm_parked, arm, min(.8, profile["arm_guard_max_age_s"] * .8) if detector else 0)
            box = track_box(frame, args.box_reference, calibration)
            observations = {"place": box}
            if detector is not None:
                result = observe_objects(frame, detector.detect(frame.bgr), calibration, source="live_top")
                observations["pick"] = next(o for o in result["observations"] if o["label"] == profile["labels"]["pick"])
            guard = guard_task.result()
            before = snapshot(args.bridge_directory, signature)
            now = time.monotonic()
            if (now - frame.frame_t_s > profile["observation_max_age_s"] - .05
                    or now - guard["t_s"] > profile["arm_guard_max_age_s"] - .05):
                require(attempt < 2, "could_not_pair_fresh_top_frame_and_parked_arm")
                continue
            break

        axis = before["axis"]
        require(axis["state"] == 3 and axis["hz"] == 0 and axis["target"] == 0, "slide_not_ready_and_stopped")
        plans = {key: plan_docking(profile, key, observation, axis, now, execute=True)
                 for key, observation in observations.items() if args.empty_survey is None or key == stage}
        if corridor is not None:
            outside = [key for key, plan in plans.items() if not corridor[0] <= plan["target_x_mm"] <= corridor[1]]
            if outside:
                (args.record_dir / "plans.json").write_text(json.dumps(plans, indent=2, allow_nan=False))
                save_frame(args.record_dir / "dock-before.npz", frame)
                raise DockingError("outside_verified_loaded_transport_interval: " + ", ".join(outside))
        if args.resume_pick_dock:
            start_x = axis_position(profile, axis, now)
            require(before.get("stage") == "pick" and before.get("state") == "arrived"
                    and before.get("request_id") and axis["pos"] == before.get("target_pulses"), "pick_dock_not_confirmed")
            require(corridor[0] <= start_x <= corridor[1], "pick_dock_outside_verified_loaded_transport_interval")
            arrived = before
            print(json.dumps({"status": "using_settled_pick_dock", "start_x_mm": start_x}), flush=True)
        else:
            responses = args.bridge_directory / "responses.jsonl"
            response_offset = responses.stat().st_size if responses.exists() else 0
            request_id = send_dock(args.bridge_directory, stage, observations[stage], guard)
            print(json.dumps({"status": "dock_requested", "stage": stage, "request_id": request_id,
                              "target_c3_mm": plans[stage]["target_pulses"] * profile["mm_per_pulse"]}), flush=True)
        (args.record_dir / "plans.json").write_text(json.dumps(plans, indent=2, allow_nan=False))
        save_frame(args.record_dir / "dock-before.npz", frame)
        if not args.resume_pick_dock:
            arrived = wait_for_dock(args.bridge_directory, signature, before["bridge_session"], request_id, stage,
                                    profile, response_offset)
        save_frame(args.record_dir / "dock-after.npz", capture())
        (args.record_dir / "arrival.json").write_text(json.dumps(arrived, indent=2, allow_nan=False))

    if args.empty_survey:
        return 0
    ready = [sys.executable, "-m", "rebot_line_robot.ready_session", "--live", "--pick-place", "--execute-once",
             "--task-profile", str(args.task_profile), "--record-dir", str(args.record_dir / "arm"),
             "--transport-profile", str(args.station), "--transport-directory", str(args.bridge_directory),
             "--transport-top-calibration", str(args.top_calibration), "--transport-box-reference", str(args.box_reference)]
    os.execv(sys.executable, ready)


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (DockingError, OSError, ValueError) as error:
        print(json.dumps({"status": "blocked", "cause": str(error)}, ensure_ascii=False), file=sys.stderr, flush=True)
        raise SystemExit(1)
