import pytest
from pathlib import Path

from rebot_line_robot.gripper_cycle import GripperCycle, GripperFeedback, GripperSettings, rehearse_gripper


def test_installed_profile_allows_a_zero_start_to_settle_after_three_seconds():
    from rebot_line_robot.perception.observe import read_config
    config = read_config(Path(__file__).resolve().parents[1] / "configs/skills/wrist_pick_and_place.yaml")
    cycle = GripperCycle(GripperSettings(config["grasp_preview"]["max_jaw_width_m"], **config["gripper_rs"]))
    cycle.start(0.0610771367, 0.0)
    target = cycle.command.position_rad
    # Replay the observed end of the zero-start opening: position is close,
    # but motion must still settle instead of allowing the arm to descend.
    for step in range(1, 32):
        t = step / 10
        assert cycle.update(t, GripperFeedback(target - 0.031, 0.09, t)) == "opening"
    assert cycle.update(3.2, GripperFeedback(target - 0.02, 0.0, 3.2)) == "open"


def test_pick_and_place_rehearsal_gates_lift_on_gripper_feedback():
    report = rehearse_gripper(GripperSettings(0.09), opening_m=0.0473, object_width_m=0.0373)
    assert report["status"] == "passed"
    assert report["cases"]["object_contact"]["final_state"] == "released"
    assert report["cases"]["empty"]["grasp_result"] == "empty_grasp"
    assert report["cases"]["feedback_loss"]["cause"] == "stale_gripper_feedback"
    assert {kind for kind, result in report["cases"].items() if result["lift_allowed"]} == {"object_contact"}


def test_a_cached_stall_cannot_confirm_a_grasp():
    cycle = GripperCycle(GripperSettings(0.09))
    cycle.start(0.048, 0.0)
    target = cycle.command.position_rad
    assert cycle.update(0.10, GripperFeedback(target, 0.5, 0.10)) == "opening"
    assert cycle.update(0.15, GripperFeedback(target, 0.0, 0.15)) == "open"
    assert cycle.request_close(0.15)

    stalled = GripperFeedback(target - 0.5, 0.0, 0.20)
    assert cycle.update(0.20, stalled) == "closing"
    assert cycle.update(0.30, stalled) == "closing"
    assert not cycle.request_release(0.30)
    assert cycle.update(0.36, stalled) == "fault"
    assert cycle.cause == "stale_gripper_feedback"


def test_gripper_refuses_an_opening_above_its_soft_limit():
    cycle = GripperCycle(GripperSettings(0.09))
    with pytest.raises(ValueError, match="soft limit"):
        cycle.start(0.09, 0.0)
    assert cycle.command is None


def test_crossing_the_closed_threshold_while_moving_does_not_confirm_empty():
    settings = GripperSettings(0.09)
    cycle = GripperCycle(settings)
    cycle.start(0.06325, 0.0)
    target = cycle.command.position_rad
    assert cycle.update(0.1, GripperFeedback(target, 0.0, 0.1)) == "open"
    assert cycle.request_close(0.1)

    # The final Run sample of the banana trial crossed 0.05 rad at speed.
    assert cycle.update(1.60, GripperFeedback(0.0362, -1.6965, 1.60)) == "closing"
    assert cycle.command.torque_nm == settings.hold_torque_nm
    assert not cycle.request_release(1.60)

    # Rebound beyond the closed threshold must not be mistaken for contact.
    assert cycle.update(1.63, GripperFeedback(0.072, 0.0, 1.63)) == "closing"
    assert cycle.update(1.73, GripperFeedback(0.072, 0.0, 1.73)) == "closing"
    assert cycle.update(1.75, GripperFeedback(0.016, 0.0, 1.75)) == "closing"
    assert cycle.update(1.80, GripperFeedback(0.014, 0.0, 1.80)) == "closing"
    assert cycle.update(1.90, GripperFeedback(0.013, 0.0, 1.90)) == "closing"
    assert cycle.update(1.99, GripperFeedback(0.013, 0.0, 1.99)) == "closing"
    assert cycle.update(2.02, GripperFeedback(0.012, 0.0, 2.02)) == "empty_grasp"
    assert cycle.command is None


def test_contact_requires_low_speed_residual_opening_and_sustained_measured_torque():
    cycle = GripperCycle(GripperSettings(0.09))
    cycle.start(0.06325, 0.0)
    assert cycle.update(0.10, GripperFeedback(cycle.command.position_rad, 0.0, 0.10)) == "open"
    assert cycle.request_close(0.10)

    # Torque spikes, a stall without load, and a gap in reports cannot confirm contact.
    for t, speed, torque in ((0.20, -1.70, -1.0), (0.32, 0.0, -1.0), (0.40, 0.0, -0.10),
                             (0.52, 0.0, -0.10), (0.64, 0.0, -0.75), (0.86, 0.0, -0.75),
                             (0.98, 0.0, -0.75), (1.10, 0.0, -0.75)):
        assert cycle.update(t, GripperFeedback(1.061, speed, t, torque)) == "closing"
    assert cycle.update(1.13, GripperFeedback(1.061, 0.0, 1.13, -0.75)) == "holding"


def test_stable_contact_still_waits_for_the_minimum_closure_time():
    cycle = GripperCycle(GripperSettings(0.09))
    cycle.start(0.06325, 0.0)
    assert cycle.update(0.10, GripperFeedback(cycle.command.position_rad, 0.0, 0.10)) == "open"
    assert cycle.request_close(0.10)
    for t in (0.12, 0.22, 0.32, 0.40, 0.49):
        assert cycle.update(t, GripperFeedback(1.061, 0.0, t, -0.75)) == "closing"
    assert cycle.update(0.51, GripperFeedback(1.061, 0.0, 0.51, -0.75)) == "holding"


def test_empty_closure_accepts_the_measured_end_stop_after_position_has_settled():
    cycle = GripperCycle(GripperSettings(0.09, closed_angle_rad=0.08))
    cycle.start(0.06325, 0.0)
    assert cycle.update(0.10, GripperFeedback(cycle.command.position_rad, 0.0, 0.10)) == "open"
    assert cycle.request_close(0.10)
    assert cycle.update(1.4, GripperFeedback(0.06, -1.5, 1.4)) == "closing"
    for t, position in ((1.50, -0.020), (1.59, -0.030), (1.68, -0.058),
                        (1.76, -0.059), (1.85, -0.058), (1.92, -0.058)):
        assert cycle.update(t, GripperFeedback(position, 0.069, t)) == "closing"
    assert cycle.update(1.95, GripperFeedback(-0.058, -0.062, 1.95)) == "empty_grasp"


def test_soft_gripper_can_confirm_contact_near_zero_and_opens_fully_for_release():
    cycle = GripperCycle(GripperSettings(0.09, closed_angle_rad=0.08))
    cycle.start(0.06325, 0.0)
    target = cycle.command.position_rad
    assert cycle.update(0.10, GripperFeedback(target, 0.0, 0.10)) == "open"
    assert cycle.request_close(0.10)
    for t in (2.60, 2.68, 2.77, 2.84):
        assert cycle.update(t, GripperFeedback(0.075, 0.01, t, -0.68)) == "closing"
    assert cycle.update(2.87, GripperFeedback(0.075, 0.01, 2.87, -0.68)) == "holding"
    assert cycle.request_release(2.87)
    release_angle = cycle.command.position_rad
    assert release_angle == pytest.approx(4.9)
    assert cycle.update(3.0, GripperFeedback(target, 0.0, 3.0)) == "releasing"
    assert cycle.update(6.3, GripperFeedback(release_angle, 0.0, 6.3)) == "released"
    assert cycle.command is None


@pytest.mark.parametrize(("moving_torque_nm", "expected"), [(-0.10, "holding"), (-0.43, "closing")])
def test_same_stall_torque_depends_on_the_free_closing_baseline(moving_torque_nm, expected):
    cycle = GripperCycle(GripperSettings(0.09))
    cycle.start(0.06325, 0.0)
    assert cycle.update(0.10, GripperFeedback(cycle.command.position_rad, 0.0, 0.10)) == "open"
    assert cycle.request_close(0.10)
    for i, t in enumerate((0.14, 0.20, 0.26, 0.32, 0.38)):
        assert cycle.update(t, GripperFeedback(3.45 - i * .14, -2.0, t, moving_torque_nm)) == "closing"
    for t in (0.50, 0.60, 0.70):
        assert cycle.update(t, GripperFeedback(1.061, 0.0, t, -0.50)) == "closing"
    assert cycle.update(0.78, GripperFeedback(1.061, 0.0, 0.78, -0.50)) == expected


def test_braking_torque_spike_cannot_replace_sustained_static_contact():
    cycle = GripperCycle(GripperSettings(0.09))
    cycle.start(0.05, 0.0)
    assert cycle.update(0.1, GripperFeedback(cycle.command.position_rad, 0.0, 0.1)) == "open"
    assert cycle.request_close(0.1)
    for t in (0.15, 0.20, 0.25, 0.30, 0.35):
        assert cycle.update(t, GripperFeedback(2.0 - t, -1.0, t, -0.13)) == "closing"
    assert cycle.update(0.8, GripperFeedback(0.02, -0.5, 0.8, -0.20)) == "closing"
    for t in (0.9, 1.0):
        assert cycle.update(t, GripperFeedback(-0.03, 0.0, t, -0.20)) == "closing"
    for t in (1.1, 1.2, 1.3):
        assert cycle.update(t, GripperFeedback(-0.03, 0.0, t, -0.04)) == "closing"
    assert cycle.update(1.36, GripperFeedback(-0.03, 0.0, 1.36, -0.04)) == "empty_grasp"


def test_stronger_hold_keeps_the_calibrated_near_zero_brake_before_contact():
    cycle=GripperCycle(GripperSettings(.09,hold_torque_nm=-1.0,closed_angle_rad=.08))
    cycle.start(.0882,0.)
    assert cycle.update(.1,GripperFeedback(cycle.command.position_rad,0.,.1))=='open'
    assert cycle.request_close(.1)
    for t in [.15,.2,.25,.3,.35]:
        cycle.update(t,GripperFeedback(3.-t,-1.,t,-.13))
    cycle.update(.8,GripperFeedback(.02,-.3,.8,-.2))
    assert cycle.command.torque_nm==pytest.approx(-.3)
    for t in [.9,1.,1.1,1.2]:cycle.update(t,GripperFeedback(.02,0.,t,-.2))
    assert cycle.state=='preloading'
    assert cycle.command.torque_nm==pytest.approx(-1.)
    for t in [1.3,1.4,1.5,1.6]:cycle.update(t,GripperFeedback(.02,0.,t,-.85))
    assert cycle.state=='holding'
    for t in [1.7,1.8,1.9]:
        assert cycle.update(t,GripperFeedback(.02,0.,t,-.05))=='holding'
    assert cycle.update(2.,GripperFeedback(.02,0.,2.,-.05))=='fault'
    assert cycle.cause=='grasp_load_lost'


def test_stronger_hold_does_not_turn_a_low_load_empty_brake_into_contact():
    cycle=GripperCycle(GripperSettings(.09,hold_torque_nm=-1.,closed_angle_rad=.08))
    cycle.start(.0882,0.)
    cycle.update(.1,GripperFeedback(cycle.command.position_rad,0.,.1));assert cycle.request_close(.1)
    cycle.update(.8,GripperFeedback(.02,-.3,.8,-.1))
    for t in [.9,1.,1.1,1.2]:cycle.update(t,GripperFeedback(-.03,0.,t,-.04))
    assert cycle.state=='empty_grasp'
    assert cycle.command is None
