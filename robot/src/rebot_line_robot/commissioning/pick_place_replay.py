"""Replay a recorded wrist pick-and-place and check the planned SDK waypoints."""

import argparse
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys

from ..gripper_cycle import GripperSettings, rehearse_gripper
from ..perception.observe import WristObserver, read_config
from ..skills.wrist_pick_and_place.pick_place_preflight import prepare_pick_and_place
from .rehearsal import rehearse_lift


def preflight_pick_and_place(observer: WristObserver, target: str, config: Path, wrc_config: Path) -> dict:
    """Check the recorded scene, SDK path and exit-to-zero path without opening a device."""
    if observer.replay is None or observer.arm_profile is None:
        raise ValueError("pick-and-place preflight requires a replay and an arm profile")
    result, legs = prepare_pick_and_place(observer, target, config, wrc_config)
    if result["status"] != "trajectory_preflight_passed":
        return result

    settings = read_config(config)
    grasp = result["grasp"]
    gripper = GripperSettings(float(settings["grasp_preview"]["max_jaw_width_m"]), **settings.get("gripper_rs", {}))
    result["gripper_rehearsal"] = rehearse_gripper(gripper, grasp["required_jaw_opening_m"], grasp["jaw_width_m"])
    if result["gripper_rehearsal"]["status"] != "passed":
        return {**result, "status": "gripper_rehearsal_rejected"}
    result["sequence_rehearsal"] = {
        case: rehearse_lift(legs, gripper, grasp, case)
        for case in ("supported_return", "empty_grasp", "empty_reset_unconfirmed", "unconfirmed_support")
    }
    cases = result["sequence_rehearsal"]
    if (cases["supported_return"]["state"] != "complete"
            or cases["empty_grasp"]["state"] != "complete"
            or cases["empty_grasp"]["cause"] != "empty_grasp"
            or "lift" in cases["empty_grasp"]["transitions"]
            or cases["empty_reset_unconfirmed"]["state"] != "await_empty_reset"
            or cases["unconfirmed_support"]["state"] != "await_release"):
        return {**result, "status": "sequence_rehearsal_rejected"}
    return {
        **result,
        "gripper_checks_pending_hardware": ["confirm_grasp_before_lift", "confirm_release_at_box"],
        "validation": "depth_clearance_sdk_waypoints_and_simulated_gripper",
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--camera-profile", type=Path, required=True)
    parser.add_argument("--arm-profile", type=Path, required=True)
    parser.add_argument("--wrc-config", type=Path, required=True)
    parser.add_argument("--target", default="yellow banana")
    parser.add_argument("--output", type=Path, help="write the same JSON report to this file")
    args = parser.parse_args()
    observer = WristObserver(args.config, replay=args.replay, camera_profile=args.camera_profile, arm_profile=args.arm_profile,
                             pick_target=args.target)
    with redirect_stdout(sys.stderr):
        result = preflight_pick_and_place(observer, args.target, args.config, args.wrc_config)
    report = json.dumps(result, indent=2, allow_nan=False)
    if args.output is not None:
        args.output.write_text(report + "\n", encoding="utf-8")
    print(report)
    return 0 if result["status"] == "trajectory_preflight_passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
