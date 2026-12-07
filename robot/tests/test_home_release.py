import numpy as np
import pytest

from rebot_line_robot.gripper_cycle import GripperFeedback, GripperSettings
from rebot_line_robot.home_release import HomeRelease
from rebot_line_robot.joint_feedback import JointRead
from rebot_line_robot.ready_motion import JointFeedback, ReadyLimits


class Clock:
    t = 0.0
    def __call__(self): return self.t
    def step(self, seconds=0.05): self.t += seconds


class Jaw:
    settings = GripperSettings(0.09)
    may_be_enabled = False
    position = 4.9
    velocity = 0.0
    reset_requested = False
    reset_ready = False
    enables = 0
    commands = None
    def begin_enable(self):
        assert not self.may_be_enabled
        self.may_be_enabled = True
        self.enables += 1
        self.commands = []
    def poll_feedback(self):
        return GripperFeedback(self.position, self.velocity, self.clock()), 25
    def send(self, command): self.commands.append(command)
    def begin_disable(self): self.reset_requested = True
    def poll_reset(self):
        assert self.reset_requested
        if self.reset_ready:
            self.may_be_enabled = False
        return self.reset_ready


class Drive:
    held_position = np.zeros(6)
    measured = np.zeros(6)
    released = False
    return_sample = True
    delayed_release = False
    def flush_hold(self): pass
    def poll_positions(self):
        return JointRead(self.clock(), self.clock(), self.measured.copy()) if self.return_sample else None
    def release_at_home(self, max_age):
        assert self.jaw is None or (not self.jaw.may_be_enabled and self.jaw.reset_ready)
        if self.delayed_release:
            self.delayed_release = False
            raise RuntimeError("arm Reset delayed")
        self.released = True


def setup():
    clock = Clock(); jaw = Jaw(); jaw.clock = clock
    drive = Drive(); drive.clock = clock; drive.jaw = jaw
    release = HomeRelease(drive, jaw, JointFeedback(np.zeros(6), 0), ReadyLimits())
    return clock, drive, jaw, release


@pytest.mark.parametrize("problem", ["moving_arm", "nonzero_target", "stale_arm"])
def test_jaw_zeroing_requires_confirmed_arm_home(problem):
    clock, drive, jaw, release = setup()
    if problem == "moving_arm": drive.measured = np.full(6, 0.03)
    elif problem == "nonzero_target": drive.held_position = np.full(6, 0.01)
    else:
        drive.return_sample = False
        clock.step(1)
    assert release.cycle(clock).state == "fault"
    assert jaw.enables == 0
    assert not drive.released


def test_zero_motion_settling_and_fresh_reset_precede_arm_release():
    clock, drive, jaw, release = setup()
    assert release.cycle(clock).state == "parking_gripper"
    assert jaw.commands[-1].position_rad == 0
    assert jaw.commands[-1].torque_nm == 0
    jaw.position = 0.02
    jaw.velocity = 0.3
    for _ in range(8):
        clock.step(); release.cycle(clock)
    assert not jaw.reset_requested
    jaw.velocity = 0
    for _ in range(8):
        clock.step(); release.cycle(clock)
    assert jaw.reset_requested
    assert not drive.released
    for _ in range(3):
        clock.step(); assert release.cycle(clock).state == "parking_gripper"
    assert jaw.may_be_enabled
    jaw.reset_ready = True
    clock.step(); release.cycle(clock)
    clock.step(); assert release.cycle(clock).state == "released"
    assert drive.released
    assert release.gripper_position_rad == 0.02


def test_parking_timeout_keeps_control_and_does_not_release_arm():
    clock, drive, jaw, release = setup()
    release.cycle(clock)
    clock.step(jaw.settings.parking_timeout_s + 0.01)
    result = release.cycle(clock)
    assert result.state == "fault"
    assert result.cause == "gripper_parking_timeout"
    assert jaw.may_be_enabled and not jaw.reset_requested
    assert not drive.released


def test_stop_during_zeroing_holds_without_disabling_or_releasing():
    clock, drive, jaw, release = setup()
    release.cycle(clock)
    release.stop(); clock.step()
    assert release.cycle(clock).state == "fault"
    assert jaw.may_be_enabled and not jaw.reset_requested and not drive.released


def test_late_arm_reset_can_retry_without_enabling_the_jaw_again():
    clock, drive, jaw, release = setup()
    jaw.position = 0.0; jaw.reset_ready = True; drive.delayed_release = True
    release.cycle(clock)
    for _ in range(12):
        clock.step(); release.cycle(clock)
    assert release.fault == "arm Reset delayed"
    assert not drive.released
    release.retry(); clock.step()
    assert release.cycle(clock).state == "released"
    assert drive.released and jaw.enables == 1
