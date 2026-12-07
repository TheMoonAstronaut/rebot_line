import numpy as np

from rebot_line_robot.gripper_cycle import GripperCycle, GripperSettings
from rebot_line_robot.commissioning.rehearsal import rehearse_lift
from rebot_line_robot.skills.wrist_pick_and_place.lift_sequence import LiftLeg, LiftSequence
from rebot_line_robot.ready_motion import JointPath
from rebot_line_robot.skills.wrist_pick_and_place.lift_sequence import EMPTY_PICKUP_LOWER, EMPTY_RETURN_STAGES


class Guard:
    def heartbeat(self):
        pass

    def begin_motion(self):
        pass

    def end_motion(self):
        pass

    def approve(self, *_):
        return True


def trial_legs(*, place=False):
    stages = ("pregrasp", "grasp", "lift") + (("transfer",) if place else ()) + ("lower", "retreat", "return_to_mechanical_zero")
    transfer = (0.17,) if place else ()
    poses = [np.full(6, position) for position in (0.05, 0.08, 0.12, 0.15, *transfer, 0.12, 0.05, 0.0)]
    return {name: LiftLeg(JointPath.min_jerk(q0, q1, 0.25), Guard()) for name, q0, q1 in zip(stages, poses, poses[1:])}


def test_lift_does_not_open_gripper_without_initial_arm_feedback():
    arm_commands = []
    trial = LiftSequence(trial_legs(), GripperCycle(GripperSettings(0.09)), 0.0473, arm_commands.append)
    assert not trial.confirm_support()
    assert trial.tick(0.1, None, None) == "fault"
    assert trial.cause == "initial_arm_feedback_unavailable"
    assert trial.gripper_command is None
    assert not arm_commands


def test_rehearsal_enforces_grasp_support_and_feedback_gates():
    settings = GripperSettings(0.09)
    grasp = {"required_jaw_opening_m": 0.0473, "jaw_width_m": 0.0373}

    good = rehearse_lift(trial_legs(), settings, grasp, "supported_return")
    assert good["state"] == "complete" and good["released"]
    assert good["transitions"][-3:] == ["retreat", "return_to_mechanical_zero", "complete"]

    empty = rehearse_lift(trial_legs(), settings, grasp, "empty_grasp")
    assert empty["cause"] == "empty_grasp" and "lift" not in empty["transitions"]

    lost = rehearse_lift(trial_legs(), settings, grasp, "lost_feedback")
    assert lost["cause"] == "stale_gripper_feedback"
    assert lost["holds_gripper"] and "lower" not in lost["transitions"]

    waiting = rehearse_lift(trial_legs(), settings, grasp, "unconfirmed_support")
    assert waiting["state"] == "await_support"
    assert waiting["holds_gripper"] and not waiting["released"]


def test_pick_and_place_holds_over_the_box_until_release_then_returns_to_zero():
    settings = GripperSettings(0.09)
    grasp = {"required_jaw_opening_m": 0.0473, "jaw_width_m": 0.0373}
    waiting = rehearse_lift(trial_legs(place=True), settings, grasp, "unconfirmed_support")
    assert waiting["transitions"][-3:] == ["transfer", "lower", "await_release"]
    assert waiting["holds_gripper"] and not waiting["released"]
    done = rehearse_lift(trial_legs(place=True), settings, grasp, "supported_return")
    assert done["transitions"][-4:] == ["releasing", "retreat", "return_to_mechanical_zero", "complete"]
    assert done["released"]


def pickup_legs():
    legs=trial_legs(place=True)
    legs[EMPTY_PICKUP_LOWER]=LiftLeg(JointPath(legs['lift'].path.points[::-1],.01),Guard())
    reverse=[legs['grasp'].path.points[::-1],legs['pregrasp'].path.points[::-1],
             np.array([legs['pregrasp'].path.points[0],np.zeros(6)])]
    legs.update({name:LiftLeg(JointPath(points,.01),Guard()) for name,points in zip(EMPTY_RETURN_STAGES,reverse)})
    return legs


def test_pickup_gate_holds_load_and_does_not_enter_transfer_without_confirmation():
    result=rehearse_lift(pickup_legs(),GripperSettings(.09),
        {'required_jaw_opening_m':.0473,'jaw_width_m':.0373},'supported_return',pickup_action='wait')
    assert result['state']=='await_pickup_check'
    assert result['holds_gripper'] and not result['released']
    assert 'transfer' not in result['transitions']


def test_confirmed_pickup_continues_through_normal_release():
    result=rehearse_lift(pickup_legs(),GripperSettings(.09),
        {'required_jaw_opening_m':.0473,'jaw_width_m':.0373},'supported_return',pickup_action='accept')
    assert result['state']=='complete'
    assert result['transitions'].index('await_pickup_check')<result['transitions'].index('transfer')


def test_visual_empty_confirmation_opens_and_uses_only_checked_reverse_paths():
    result=rehearse_lift(pickup_legs(),GripperSettings(.09),
        {'required_jaw_opening_m':.0473,'jaw_width_m':.0373},'supported_return',pickup_action='empty')
    assert result['state']=='complete' and result['cause']=='empty_grasp'
    assert result['released']
    assert 'transfer' not in result['transitions'] and 'lower' not in result['transitions']
    assert result['transitions'][-6:]==[EMPTY_PICKUP_LOWER,*EMPTY_RETURN_STAGES,'await_empty_pickup_reset','complete']


def test_stop_at_pickup_checkpoint_does_not_release_a_possible_load():
    result=rehearse_lift(pickup_legs(),GripperSettings(.09),
        {'required_jaw_opening_m':.0473,'jaw_width_m':.0373},'supported_return',pickup_action='stop')
    assert result['state']=='fault' and result['holds_gripper'] and not result['released']


def test_transport_hold_prevents_old_place_path_and_accepts_checked_continuation():
    settings = GripperSettings(0.09)
    grasp = {"required_jaw_opening_m": 0.0473, "jaw_width_m": 0.0373}
    pending = rehearse_lift(trial_legs(place=True), settings, grasp, "supported_return", transport_action="wait")
    assert pending["state"] == "await_transport" and pending["holds_gripper"]
    assert "lower" not in pending["transitions"] and not pending["released"]
    done = rehearse_lift(trial_legs(place=True), settings, grasp, "supported_return", transport_action="resume")
    assert done["transitions"].index("await_transport") < done["transitions"].index("lower")
    assert done["released"] and done["state"] == "complete"
