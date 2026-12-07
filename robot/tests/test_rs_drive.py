from pathlib import Path
import math
import struct
import time

import numpy as np
import pytest

from rebot_line_robot.can_lease import CanLease
from rebot_line_robot.gripper_cycle import GripperCommand, GripperSettings
from rebot_line_robot.ready_drive_loop import ReadyDriveLoop
from rebot_line_robot.ready_motion import JointPath
from rebot_line_robot.rs_drive import MECHANICAL_POSITION, RUN_MODE, RsSixAxisDrive
from rebot_line_robot.robstride_run_feedback import RobStrideState
from rebot_line_robot.operating_limits import OperatingLimits


class CanDouble:
    def __init__(self):
        self.events = []
        self.mode = 0
        self.fail_enable_id = None
        self.positions = {i: i / 10 for i in range(1, 7)}
        self.positions[7] = 0.0
        self.active = set()
        self.gripper_reset_observable = True
        self.unconfirmed_reset_ids = set()
        self.run_mode_error = None

    def add_robstride_motor(self, motor_id, feedback_id, model):
        self.events.append(("register", motor_id))
        return MotorDouble(self, motor_id)

    def close(self):
        self.events.append(("close",))


class MotorDouble:
    def __init__(self, bus, motor_id):
        self.bus, self.id = bus, motor_id

    def robstride_get_param_f32(self, register, timeout_ms):
        assert register == MECHANICAL_POSITION
        return self.bus.positions[self.id]

    def robstride_get_param_i8(self, register, timeout_ms):
        assert register == RUN_MODE
        return self.bus.mode

    def enable(self):
        self.bus.events.append(("enable", self.id))
        if self.id == self.bus.fail_enable_id:
            raise OSError("enable reply timed out")
        self.bus.active.add(self.id)

    def disable(self):
        self.bus.events.append(("disable", self.id))
        self.bus.active.discard(self.id)

    def send_mit(self, pos, vel, kp, kd, tau):
        self.bus.events.append(("send", self.id, pos, tau))
        self.bus.positions[self.id] = pos


class RunFeedbackDouble:
    def __init__(self, bus):
        self.bus = bus

    def check(self, _start, _count):
        if self.bus.run_mode_error:
            raise RuntimeError(self.bus.run_mode_error)
        return True

    def close(self):
        pass

    def read(self):
        pass

    def latest(self, address):
        if (address[0] == 7 and not self.bus.gripper_reset_observable) or address[0] in self.bus.unconfirmed_reset_ids:
            return None
        position = self.bus.positions[address[0]]
        encoded = round((position / (4 * math.pi) + 1) * 65535 / 2)
        mode = 2 if address[0] in self.bus.active else 0
        return RobStrideState(time.monotonic(), mode, 0, struct.pack(">4H", encoded, 32768, 32768, 250))


@pytest.fixture
def drive_with_double(tmp_path, monkeypatch):
    monkeypatch.setattr("rebot_line_robot.can_lease.LOCK_DIRECTORY", tmp_path)
    root = Path(__file__).resolve().parents[2]
    bus = CanDouble()
    drive = RsSixAxisDrive(
        root / "sdk/reBotArm_control_py/config/rebotarm_rs.yaml", [f"joint{i}" for i in range(1, 7)],
        run_feedback_factory=lambda *_: RunFeedbackDouble(bus),
    )
    drive.open(lambda _: bus)
    yield drive, bus
    drive._lease.release()  # This fixture can never activate physical motors.


def test_inspection_uses_no_mode_or_enable_or_motion_commands(drive_with_double):
    drive, bus = drive_with_double
    assert drive.read_modes() == (0,) * 6
    np.testing.assert_allclose(drive.read_positions().q_rad, np.arange(1, 7) / 10)
    drive.close_read_only()
    assert bus.events == [("register", i) for i in range(1, 7)] + [("close",)]


def test_site_joint1_limit_prevents_enable_outside_travel(drive_with_double):
    drive, bus = drive_with_double
    drive.operating_limits = OperatingLimits({'joint_names': list(drive.joint_names),
                                             'operating_joint_limits_deg': {'joint1': [-80, 80]}})
    bus.positions[1] = math.radians(80.01)
    with pytest.raises(ValueError, match='joint1 operating limit exceeded'):
        drive.begin_hold(np.array([bus.positions[i] for i in range(1, 7)]), lambda _: np.zeros(6))
    assert not any(e[0] == 'enable' for e in bus.events)


def test_site_joint1_limit_rejects_buffered_target_and_live_feedback(drive_with_double):
    drive, bus = drive_with_double
    drive.operating_limits = OperatingLimits({'joint_names': list(drive.joint_names),
                                             'operating_joint_limits_deg': {'joint1': [-80, 80]}})
    q = np.arange(1, 7) / 10
    drive.begin_hold(q, lambda _: np.zeros(6))
    drive.flush_hold()
    previous = drive.held_position
    target = q.copy()
    target[0] = math.radians(-79.01)
    with pytest.raises(ValueError, match='joint1 operating limit exceeded'):
        drive.set_hold_target(target, np.zeros(6))
    np.testing.assert_equal(drive.held_position, previous)
    bus.positions[1] = math.radians(-80.01)
    with pytest.raises(ValueError, match='joint1 operating limit exceeded'):
        drive.poll_positions()


@pytest.mark.parametrize("mode,start_offset", [(1, 0), (0, 0.04)])
def test_takeover_rejects_wrong_mode_or_changed_start_without_enabling(mode, start_offset, drive_with_double):
    drive, bus = drive_with_double
    bus.mode = mode
    with pytest.raises(RuntimeError):
        drive.begin_hold(np.arange(1, 7) / 10 + start_offset, lambda _: np.zeros(6))
    assert bus.events == [("register", i) for i in range(1, 7)]


def test_takeover_holds_each_motor_at_measured_position_without_touching_gripper(drive_with_double):
    drive, bus = drive_with_double
    q = np.arange(1, 7) / 10
    drive.begin_hold(q + 0.001, lambda _: np.ones(6))
    assert bus.events[6:] == [event for i in range(1, 7) for event in (("enable", i), ("send", i, i / 10, 1.0))]
    with pytest.raises(RuntimeError, match="healthy"):
        drive.set_hold_target(q + 0.002, np.ones(6))
    drive.flush_hold()
    drive.set_hold_target(q + 0.002, np.ones(6))
    drive.flush_hold()
    assert [event[1] for event in bus.events[-6:]] == list(range(1, 7))
    np.testing.assert_allclose([event[2] for event in bus.events[-6:]], q + 0.002)
    with pytest.raises(RuntimeError, match="may be holding"):
        drive.close_read_only()


def test_partial_enable_failure_latches_fault_and_preserves_initial_hold(drive_with_double):
    drive, bus = drive_with_double
    bus.fail_enable_id = 3
    q = np.arange(1, 7) / 10
    with pytest.raises(RuntimeError, match="joint3"):
        drive.begin_hold(q, lambda _: np.zeros(6))
    with pytest.raises(RuntimeError, match="healthy"):
        drive.set_hold_target(q + 0.05, np.zeros(6))
    drive.flush_hold()
    assert bus.events[-3:] == [("send", i, i / 10, 0.0) for i in range(1, 4)]


def test_stop_during_takeover_keeps_the_enabled_axes_held(drive_with_double):
    drive, bus = drive_with_double
    q = drive.read_positions().q_rad

    with pytest.raises(RuntimeError, match="stop requested"):
        drive.begin_hold(q, lambda _: np.zeros(6), stop_requested=lambda: ("enable", 2) in bus.events)

    drive.flush_hold()
    assert bus.events[6:] == [
        ("enable", 1), ("send", 1, 0.1, 0.0), ("enable", 2), ("send", 2, 0.2, 0.0),
        ("send", 1, 0.1, 0.0), ("send", 2, 0.2, 0.0),
    ]


def test_poll_refreshes_complete_snapshot_on_each_reply_and_lease_blocks_second_owner(drive_with_double, monkeypatch):
    drive, bus = drive_with_double
    other = CanLease(drive.channel)
    with pytest.raises(RuntimeError, match="in use"):
        other.acquire()
    t = 10.0
    monkeypatch.setattr("rebot_line_robot.rs_drive.time.monotonic", lambda: t)
    for axis in range(5):
        t = 10.0 + axis * 0.01
        assert drive.poll_positions() is None
    t = 10.05
    sample = drive.poll_positions()
    np.testing.assert_allclose(sample.q_rad, np.arange(1, 7) / 10)
    assert (sample.start_s, sample.end_s) == (10.0, 10.05)

    bus.positions[1] = 0.3
    t = 10.06
    refreshed = drive.poll_positions()
    assert (refreshed.start_s, refreshed.end_s) == (10.01, 10.06)
    assert refreshed.q_rad[0] == 0.3
    assert sample.q_rad[0] == 0.1
    drive.close_read_only()
    other.acquire()
    other.release()


def test_ready_supervisor_and_six_axis_driver_hold_last_pose_on_stop(drive_with_double, monkeypatch):
    drive, bus = drive_with_double
    t = 10.0
    monkeypatch.setattr("rebot_line_robot.rs_drive.time.monotonic", lambda: t)
    start = drive.read_positions().q_rad
    target = start + 0.01
    gravity = lambda _: np.zeros(6)
    held = drive.begin_hold(start, gravity)
    loop = ReadyDriveLoop(
        drive, JointPath([start, target], 0.02), held, lambda *_: True, gravity, initial_dwell_s=0.04,
    )
    for i in range(1, 65):
        t = 10 + 0.01 * i
        status = loop.cycle(lambda: t)
        if status.state == "holding":
            break
    assert status.state == "holding", status
    loop.stop()
    assert loop.cycle(lambda: t + 0.001).state == "stopped"
    assert {event[1] for event in bus.events if event[0] == "send"} == set(range(1, 7))
    np.testing.assert_allclose([event[2] for event in bus.events[-6:]], target)


def test_release_requires_verified_zero_and_disables_only_owned_motors(drive_with_double):
    drive, bus = drive_with_double
    q = drive.read_positions().q_rad
    drive.begin_hold(q, lambda _: np.zeros(6))
    with pytest.raises(RuntimeError, match="mechanical zero"):
        drive.release_at_home(0.15)
    assert not any(event[0] == "disable" for event in bus.events)

    drive.flush_hold()
    drive.set_hold_target(np.zeros(6), np.zeros(6))
    drive.flush_hold()
    bus.positions[3] = 0.018
    for _ in range(6):
        drive.poll_positions()
    drive.release_at_home(0.15)
    assert bus.events[-7:] == [("disable", i) for i in range(6, 0, -1)] + [("close",)]
    assert not drive.may_be_enabled
    next_owner = CanLease(drive.channel)
    next_owner.acquire()
    try:
        next_owner.mark_motion_active()
        next_owner.mark_motion_closed()
    finally:
        next_owner.release()


def test_actuator_reset_latches_fault_and_blocks_new_position_commands(drive_with_double):
    drive, bus = drive_with_double
    q = drive.read_positions().q_rad
    drive.begin_hold(q, lambda _: np.zeros(6))
    drive.flush_hold()
    bus.run_mode_error = "motor 6 drive mode is 0, expected Run (2)"
    with pytest.raises(RuntimeError, match="motor 6 drive mode is 0"):
        drive.flush_hold()
    with pytest.raises(RuntimeError, match="healthy"):
        drive.set_hold_target(q + 0.01, np.zeros(6))
    assert [event for event in bus.events if event[0] == "enable"] == [("enable", i) for i in range(1, 7)]


def test_unconfirmed_disable_retains_can_and_retry_never_resumes_motion(drive_with_double):
    drive, bus = drive_with_double
    drive.begin_hold(drive.read_positions().q_rad, lambda _: np.zeros(6))
    drive.flush_hold()
    drive.set_hold_target(np.zeros(6), np.zeros(6))
    drive.flush_hold()
    for _ in range(6):
        drive.poll_positions()

    bus.unconfirmed_reset_ids.add(3)
    with pytest.raises(RuntimeError, match=r"Reset feedback not confirmed for motor IDs \[3\]"):
        drive.release_at_home(0.15)
    assert drive.may_be_enabled
    assert drive._lease.has_pending_home()
    with pytest.raises(RuntimeError, match="in use"):
        CanLease(drive.channel).acquire()
    previous = list(bus.events)
    drive.flush_hold()
    assert drive.poll_positions() is None
    assert bus.events == previous

    bus.unconfirmed_reset_ids.clear()
    drive.release_at_home(0.15)
    assert not drive.may_be_enabled
    assert bus.events[-7:] == [("disable", i) for i in range(6, 0, -1)] + [("close",)]


def test_interrupted_session_blocks_the_next_motion_owner(drive_with_double):
    drive, _ = drive_with_double
    drive.begin_hold(drive.read_positions().q_rad, lambda _: np.zeros(6))
    drive._lease.release()  # Simulate the OS dropping the lock on a process crash.
    next_owner = CanLease(drive.channel)
    next_owner.acquire()
    try:
        with pytest.raises(RuntimeError, match="previous real-arm session"):
            next_owner.mark_motion_active()
        assert not next_owner.mark_motion_active(recover_interrupted_home=True)
        assert next_owner.path.read_bytes() == b"needs-home\n"
    finally:
        next_owner.release()


def test_shared_gripper_waits_for_arm_hold_and_blocks_release_until_its_reset(drive_with_double):
    drive, bus = drive_with_double
    jaw = drive.attach_gripper(GripperSettings(0.09))
    assert jaw.inspect() == 0
    assert bus.events == [("register", i) for i in range(1, 8)]
    with pytest.raises(RuntimeError, match="authorized CAN owner"):
        jaw.begin_enable()
    drive.begin_hold(drive.read_positions().q_rad, lambda _: np.zeros(6))
    drive.flush_hold()
    jaw.begin_enable()
    with pytest.raises(RuntimeError, match="fresh Run feedback"):
        jaw.send(GripperCommand(1.0, 5, 1))
    assert jaw.poll_feedback() is not None
    jaw.send(GripperCommand(1.0, 5, 1))
    assert bus.events[-1][:2] == ("send", 7)
    drive.set_hold_target(np.zeros(6), np.zeros(6))
    drive.flush_hold()
    for _ in range(6):
        drive.poll_positions()

    jaw.begin_disable()
    bus.gripper_reset_observable = False
    assert not jaw.poll_reset()
    with pytest.raises(RuntimeError, match="gripper Reset"):
        drive.release_at_home(0.15)
    assert bus.active == set(range(1, 7))
    with pytest.raises(RuntimeError, match="in use"):
        CanLease(drive.channel).acquire()

    bus.gripper_reset_observable = True
    assert jaw.poll_reset()
    drive.release_at_home(0.15)
    assert bus.events[-8:] == [("disable", i) for i in range(7, 0, -1)] + [("close",)]
