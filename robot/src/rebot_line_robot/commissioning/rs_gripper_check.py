"""Check an RS00 gripper while the six arm axes stay parked at zero."""

import argparse
import json
from pathlib import Path
import signal
from threading import Event
import time

from ..can_lease import CanLease
from ..gripper_cycle import GripperCycle, GripperSettings
from ..joint_feedback import load_six_axis_hardware
from ..perception.observe import read_config
from ..robstride_run_feedback import RobStrideRunFeedback
from ..rs_drive import HOME_TOLERANCE_RAD, verify_arm_zero
from ..rs_gripper_drive import RsGripperDrive, load_rs_gripper_joint


CONTACT_HOLD_S = 0.25
OPEN_OBSERVATION_S = 0.45


def check_gripper(
    arm_profile: Path, skill_profile: Path, opening_m: float, *, live: bool, stop_requested,
    controller_factory, expect: str = "empty", feedback_factory=RobStrideRunFeedback, now=time.monotonic, pause=time.sleep,
) -> dict:
    arm = read_config(arm_profile)
    skills = read_config(skill_profile)
    cfg = GripperSettings(float(skills["grasp_preview"]["max_jaw_width_m"]), **skills.get("gripper_rs", {}))
    if not 0 < opening_m <= cfg.max_opening_m * cfg.opening_limit_ratio:
        raise ValueError("opening must be within the gripper soft limit")
    if expect not in {"empty", "contact", "open"}:
        raise ValueError("expected gripper result must be empty, contact or open")
    hw = arm_profile.parent / arm["hardware_config"]
    channel, joints = load_six_axis_hardware(hw, arm["joint_names"])
    jaw_joint = load_rs_gripper_joint(hw, {joint["motor_id"] for joint in joints})
    parked_tolerances = arm.get("gripper_check", {}).get("parked_joint_tolerances_rad", {})
    if set(parked_tolerances) - set(arm["joint_names"]):
        raise ValueError("unknown joint in parked gripper-check tolerances")
    limits = [parked_tolerances.get(name, HOME_TOLERANCE_RAD) for name in arm["joint_names"]]

    lease = CanLease(channel)
    lease.acquire()
    controller = None
    try:
        controller = controller_factory(channel)
        motors = [controller.add_robstride_motor(j["motor_id"], j["feedback_id"], j["model"]) for j in joints]
        worst_home_error = verify_arm_zero(motors, settle_s=0.2, pause=pause, tolerance_rad=limits)
        gripper = RsGripperDrive(
            controller, channel, jaw_joint, cfg, allow_enable=lambda: not stop_requested() and lease.has_pending_home(),
            feedback_factory=feedback_factory, now=now,
        )
        position = gripper.inspect()
        result = {
            "mode": "live" if live else "read_only", "motor_id": gripper.address[0], "requested_opening_m": opening_m,
            "expected_grasp": expect,
            "initial_gripper_position_rad": position, "max_arm_zero_error_rad": worst_home_error,
        }
        if not live:
            return {**result, "status": "preflight_passed"}

        if stop_requested():
            raise RuntimeError("gripper check stopped before enable")
        lease.mark_motion_active()
        try:
            gripper.begin_enable()
            result.update(run_cycle(gripper, cfg, opening_m, expect, stop_requested, now, pause))
        finally:
            gripper.begin_disable()
            while not gripper.poll_reset():
                pause(0.01)
            result["gripper_reset_confirmed"] = True
            final_error = verify_arm_zero(motors, settle_s=0.2, pause=pause, tolerance_rad=limits)
            result["max_arm_zero_error_rad"] = max(worst_home_error, final_error)
            lease.mark_motion_closed()
        return result
    finally:
        try:
            if controller is not None:
                controller.close()
        finally:
            lease.release()


def run_cycle(gripper, cfg, opening_m, expect, stop_requested, now, pause) -> dict:
    cycle = GripperCycle(cfg)
    cycle.start(opening_m, now())
    temperatures = []
    opening_confirmed = None
    open_at = None
    contact_position = None
    contact_at = None
    contact_torque = None
    held_s = None
    while True:
        if stop_requested():
            raise RuntimeError("gripper check stopped")
        sample = gripper.poll_feedback()
        if sample is None:
            pause(0.01)
            continue
        feedback, temperature = sample
        temperatures.append(temperature)
        phase = cycle.update(now(), feedback)
        if phase == "open":
            if open_at is None:
                opening_confirmed, open_at = feedback.position_rad, feedback.sampled_at_s
            if expect == "open":
                if abs(feedback.position_rad - opening_confirmed) > cfg.arrival_error_rad:
                    raise RuntimeError("gripper position changed during open observation")
                if feedback.sampled_at_s - open_at >= OPEN_OBSERVATION_S:
                    return {
                        "status": "motor_open_check_passed", "confirmed_open_angle_rad": opening_confirmed,
                        "final_gripper_position_rad": feedback.position_rad, "open_confirmed_at_s": open_at,
                        "open_observed_until_s": feedback.sampled_at_s, "peak_gripper_temperature_c": max(temperatures),
                    }
            elif not cycle.request_close(now()):
                raise RuntimeError("opening feedback expired before closing")
        elif phase == "holding" and expect == "contact":
            if contact_at is None:
                contact_at, contact_position = feedback.sampled_at_s, feedback.position_rad
                contact_torque = feedback.torque_nm
            if abs(feedback.position_rad - contact_position) > cfg.arrival_error_rad:
                raise RuntimeError("gripper position changed during the contact hold")
            if feedback.sampled_at_s - contact_at >= CONTACT_HOLD_S:
                held_s = feedback.sampled_at_s - contact_at
                if not cycle.request_release(now()):
                    raise RuntimeError("contact feedback expired before release")
        elif phase in {"empty_grasp", "holding", "fault", "released"}:
            status = "gripper_check_failed"
            cause = cycle.cause
            if phase == "empty_grasp" and expect == "empty":
                status = "empty_gripper_check_passed"
            elif phase == "released" and expect == "contact":
                status = "loaded_gripper_check_passed"
            elif phase == "empty_grasp":
                cause = "no_contact_before_closed_position"
            elif phase == "holding":
                cause = "unexpected_contact"
            result = {
                "status": status, "grasp_feedback": "holding" if phase == "released" else phase, "cause": cause,
                "confirmed_open_angle_rad": opening_confirmed, "final_gripper_position_rad": feedback.position_rad,
                "final_gripper_torque_nm": feedback.torque_nm,
                "peak_gripper_temperature_c": max(temperatures),
            }
            if contact_at is not None:
                result.update(
                    contact_angle_rad=contact_position, contact_torque_nm=contact_torque, contact_confirmed_at_s=contact_at,
                    verified_hold_s=held_s, release_open_confirmed=phase == "released",
                    release_open_confirmed_at_s=feedback.sampled_at_s if phase == "released" else None,
                )
            return result
        gripper.send(cycle.command)
        pause(0.01)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm-profile", required=True, type=Path)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--opening-m", required=True, type=float)
    parser.add_argument("--expect", choices=("empty", "contact", "open"), default="empty")
    parser.add_argument("--live", action="store_true", help="enable only the gripper for a short commissioning check")
    args = parser.parse_args()
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: stop.set())

    from motorbridge import Controller

    try:
        result = check_gripper(
            args.arm_profile, args.config, args.opening_m, live=args.live,
            stop_requested=stop.is_set, controller_factory=Controller, expect=args.expect,
        )
    except (OSError, RuntimeError, ValueError) as exc:
        result = {"status": "gripper_check_failed", "cause": str(exc)}
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if result["status"].endswith("_passed") else 1


if __name__ == "__main__":
    raise SystemExit(main())
