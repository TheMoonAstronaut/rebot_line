"""Exercise the wrist sequence against simulated arm and jaw feedback."""

from ..gripper_cycle import GripperCycle, GripperFeedback
from ..line_docking.transport import PLACEMENT_STAGES
from ..ready_motion import JointFeedback
from ..skills.wrist_pick_and_place.lift_sequence import LiftSequence


def rehearse_lift(legs, settings, grasp, scenario: str, *, pickup_action=None, transport_action=None) -> dict:
    arm_q = legs["pregrasp"].path.points[0]
    jaw_angle = 0.0
    contact_angle = grasp["jaw_width_m"] * settings.open_angle_rad / settings.max_opening_m

    def publish(q):
        nonlocal arm_q
        arm_q = q

    trial = LiftSequence(legs, GripperCycle(settings), grasp["required_jaw_opening_m"], publish,
                         verify_pickup=pickup_action is not None, wait_for_transport=transport_action is not None)
    transitions = [trial.state]
    support_wait_started = None
    for tick in range(15000):
        now_s = tick * 0.01
        if trial.state == 'await_pickup_check':
            if pickup_action == 'accept':
                trial.confirm_pickup()
            elif pickup_action == 'empty':
                trial.confirm_empty_pickup(now_s)
            elif pickup_action == 'stop':
                trial.stop()
            elif support_wait_started is None:
                support_wait_started = now_s
            elif now_s-support_wait_started>.3:
                break
        if trial.state == "await_transport":
            if transport_action == "resume":
                assert trial.resume_after_transport({name: legs[name] for name in PLACEMENT_STAGES})
            elif support_wait_started is None:
                support_wait_started = now_s
            elif now_s - support_wait_started > 0.3:
                break
        if trial.state in {"await_empty_reset",'await_empty_pickup_reset'} and scenario != "empty_reset_unconfirmed":
            trial.confirm_empty_reset()
        if trial.state in {"await_support", "await_release"}:
            if scenario != "unconfirmed_support":
                if trial.state == "await_release":
                    trial.confirm_release()
                else:
                    trial.confirm_support()
            elif support_wait_started is None:
                support_wait_started = now_s
            elif now_s - support_wait_started > 0.3:
                break
        command = trial.gripper_command
        if command is not None:
            jaw_angle = command.position_rad if command.kp else (0.0 if scenario.startswith("empty_") else contact_angle)
        torque = command.torque_nm if command is not None and not scenario.startswith("empty_") else 0.0
        jaw = None if scenario == "lost_feedback" and trial.state == "lift" else GripperFeedback(jaw_angle, 0.0, now_s, torque)
        state = trial.tick(now_s, JointFeedback(arm_q, now_s), jaw)
        if state != transitions[-1]:
            transitions.append(state)
        if state in {"complete", "fault"}:
            break
        if state == "await_empty_reset" and scenario == "empty_reset_unconfirmed":
            break
    return {
        "state": trial.state, "cause": trial.cause, "transitions": transitions,
        "released": trial.gripper.state == "released", "holds_gripper": trial.gripper_command is not None and trial.gripper_command.torque_nm < 0,
    }
