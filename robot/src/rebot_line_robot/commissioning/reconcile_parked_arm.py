"""Verify a physically parked RS arm and reconcile a pending home marker without enabling motors."""

import argparse
import json
from pathlib import Path
import time

from ..can_lease import CanLease
from ..joint_feedback import load_six_axis_hardware
from ..perception.observe import read_config
from ..robstride_run_feedback import RobStrideRunFeedback, wait_for_reset
from ..rs_drive import verify_arm_zero


def reconcile_parked_arm(
    arm_profile: Path, *, confirm_stopped: bool, controller_factory,
    feedback_factory=RobStrideRunFeedback, now=time.monotonic, pause=time.sleep,
) -> dict:
    arm = read_config(arm_profile)
    hardware_profile = arm_profile.parent / arm["hardware_config"]
    channel, arm_joints = load_six_axis_hardware(hardware_profile, arm["joint_names"])
    hardware = read_config(hardware_profile)
    jaw_names = hardware["groups"].get("gripper", {}).get("joints", [])
    jaw_joints = [j for j in hardware["joints"] if j["name"] in jaw_names]
    if len(jaw_joints) != len(jaw_names) or any(j["vendor"] != "robstride" for j in jaw_joints):
        raise ValueError("all configured gripper actuators must be available as RobStride drives")

    lease = CanLease(channel)
    lease.acquire()
    controller = None
    try:
        pending = lease.has_pending_home()
        if confirm_stopped and not pending:
            raise RuntimeError("there is no pending home marker to reconcile")
        controller = controller_factory(channel)
        axes = [controller.add_robstride_motor(j["motor_id"], j["feedback_id"], j["model"]) for j in arm_joints]
        error = verify_arm_zero(axes, settle_s=0.2, pause=pause)
        result = {"max_arm_zero_error_rad": error, "pending_home": pending}
        if not confirm_stopped:
            return {**result, "status": "parked_position_verified"}

        joints = arm_joints + jaw_joints
        jaws = [controller.add_robstride_motor(j["motor_id"], j["feedback_id"], j["model"]) for j in jaw_joints]
        addresses = [(j["motor_id"], j["feedback_id"]) for j in joints]
        watcher = feedback_factory(channel, addresses)
        try:
            watcher.read()
            stopped_at = now()
            # The site has already stopped and supported the arm. Reissue only the
            # vendor stop request and require fresh feedback from each actuator.
            for motor in axes + jaws:
                motor.disable()
            wait_for_reset(watcher, addresses, stopped_at, 0.25, now=now, pause=pause)
            error = max(error, verify_arm_zero(axes, settle_s=0.2, pause=pause))
            lease.mark_motion_closed()
        finally:
            watcher.close()
        return {"status": "parked_home_confirmed", "pending_home": False, "max_arm_zero_error_rad": error,
                "confirmed_reset_motor_ids": [address[0] for address in addresses]}
    finally:
        try:
            if controller is not None:
                controller.close()
        finally:
            lease.release()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm-profile", type=Path, required=True)
    parser.add_argument("--confirm-stopped", action="store_true", help="reconfirm Reset after onsite stop and physical support")
    args = parser.parse_args()
    from motorbridge import Controller

    try:
        result = reconcile_parked_arm(args.arm_profile, confirm_stopped=args.confirm_stopped, controller_factory=Controller)
    except (OSError, RuntimeError, ValueError) as exc:
        result = {"status": "parked_verification_failed", "cause": str(exc)}
    print(json.dumps(result, indent=2, allow_nan=False))
    return 0 if result["status"] != "parked_verification_failed" else 1


if __name__ == "__main__":
    raise SystemExit(main())
