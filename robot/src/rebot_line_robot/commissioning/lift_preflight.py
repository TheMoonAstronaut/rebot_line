"""Check and rehearse a small lift and return on a recorded wrist scene."""

import argparse
from contextlib import redirect_stdout
import json
import math
from pathlib import Path
import sys

import numpy as np

from ..skills.wrist_pick_and_place.grasp_preview import preview_wrist_grasp
from ..gripper_cycle import GripperSettings
from ..perception.observe import WristObserver, read_config
from ..skills.wrist_pick_and_place.pick_place_preflight import plan_sdk_legs
from .rehearsal import rehearse_lift


def preflight_lift_trial(observer: WristObserver, target: str, config: Path, wrc_config: Path) -> dict:
    if observer.replay is None or observer.arm_profile is None:
        raise ValueError("the lift rehearsal requires a replay and an arm profile")
    result, legs, settings = prepare_lift_trial(observer, target, config, wrc_config)
    if settings is None:
        return result
    cases = {
        scenario: rehearse_lift(legs, settings, result["grasp"], scenario)
        for scenario in ("supported_return", "empty_grasp", "lost_feedback", "unconfirmed_support")
    }
    passed = (
        cases["supported_return"]["state"] == "complete"
        and cases["empty_grasp"]["cause"] == "empty_grasp"
        and "lift" not in cases["empty_grasp"]["transitions"]
        and cases["lost_feedback"]["cause"] == "stale_gripper_feedback"
        and cases["lost_feedback"]["holds_gripper"]
        and not cases["lost_feedback"]["released"]
        and cases["unconfirmed_support"]["state"] == "await_support"
        and not cases["unconfirmed_support"]["released"]
    )
    return {
        **result, "status": "lift_rehearsal_passed" if passed else "lift_rehearsal_failed",
        "rehearsal": cases, "validation": "sdk_waypoints_and_simulated_arm_and_gripper_feedback",
    }


def prepare_lift_trial(observer: WristObserver, target: str, config: Path, wrc_config: Path, *, held_q=None):
    replay = observer.replay is not None
    if not replay and held_q is None:
        raise ValueError("a live lift plan must start from the active arm hold target")
    sample = observer.capture_replay() if replay else observer.capture_live()
    grasp = preview_wrist_grasp(observer, target, sample=sample)
    result = {"source": "rgbd_replay" if replay else "live_d405", "grasp": grasp, "stages": []}
    if grasp["status"] != "ik_preview_ready":
        return {**result, "status": "lift_scene_rejected"}, {}, None

    import pinocchio as pin

    skill = read_config(config)
    arm = read_config(observer.arm_profile)
    trial = skill["lift_trial"]
    height = float(trial["height_m"])
    if not 0 < height < math.inf:
        raise ValueError("lift height must be finite and positive")
    ready_pose = np.eye(4)
    ready_pose[:3, :3] = pin.rpy.rpyToMatrix(np.asarray(arm["ready_pose"]["rpy_rad"], dtype=float))
    ready_pose[:3, 3] = arm["ready_pose"]["xyz_m"]
    lifted = np.array(grasp["grasp_base_matrix"], dtype=float)
    lifted[2, 3] += height
    timing = skill["pick_place_preflight"]
    goals = (
        ("pregrasp", grasp["pregrasp_base_matrix"], timing["pregrasp_duration_s"]),
        ("grasp", grasp["grasp_base_matrix"], timing["grasp_duration_s"]),
        ("lift", lifted, trial["lift_duration_s"]),
        ("lower", grasp["grasp_base_matrix"], trial["lower_duration_s"]),
        ("retreat", ready_pose, timing["return_to_ready_duration_s"]),
    )
    start_q = sample.joints_rad if replay else held_q
    if not replay and np.max(np.abs(sample.joints_rad - held_q)) > 0.015:
        return {**result, "status": "live_pose_differs_from_arm_hold"}, {}, None
    stages, legs = plan_sdk_legs(observer.arm_profile, wrc_config, start_q, goals)
    result.update(stages=stages, lift_height_m=height)
    if stages[-1]["status"] != "passed":
        return {**result, "status": "lift_trajectory_rejected"}, {}, None

    settings = GripperSettings(float(skill["grasp_preview"]["max_jaw_width_m"]), **skill.get("gripper_rs", {}))
    return {
        **result, "status": "lift_plan_passed", "frame_t_s": sample.frame.frame_t_s,
        "motion_s": sum(stage["planned_motion_s"] for stage in stages),
        "nominal_lift_m": stages[2]["nominal_endpoint_xyz_m"][2] - stages[1]["nominal_endpoint_xyz_m"][2],
    }, legs, settings


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--replay", type=Path, required=True)
    parser.add_argument("--config", type=Path, required=True)
    parser.add_argument("--camera-profile", type=Path, required=True)
    parser.add_argument("--arm-profile", type=Path, required=True)
    parser.add_argument("--wrc-config", type=Path, required=True)
    parser.add_argument("--target", default="yellow banana")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    observer = WristObserver(args.config, replay=args.replay, camera_profile=args.camera_profile, arm_profile=args.arm_profile)
    with redirect_stdout(sys.stderr):
        result = preflight_lift_trial(observer, args.target, args.config, args.wrc_config)
    report = json.dumps(result, indent=2, allow_nan=False)
    if args.output is not None:
        args.output.write_text(report + "\n", encoding="utf-8")
    print(report)
    return 0 if result["status"] == "lift_rehearsal_passed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
