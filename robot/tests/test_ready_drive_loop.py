import numpy as np

from rebot_line_robot.joint_feedback import JointRead
from rebot_line_robot.ready_drive_loop import ReadyDriveLoop
from rebot_line_robot.ready_motion import JointPath, ReadyLimits


class HoldDouble:
    def __init__(self, q):
        self.t = 0.0
        self.feedback = q.copy()
        self.target = q.copy()
        self.flushes = []
        self.commands = []
        self.read_enabled = True

    def flush_hold(self):
        self.flushes.append(self.target.copy())

    def poll_positions(self):
        if self.read_enabled:
            return JointRead(self.t, self.t, self.feedback)

    def set_hold_target(self, q, gravity):
        self.commands.append(q.copy())
        self.target = q.copy()


def test_verified_initial_hold_then_stop_keeps_refreshing_last_target():
    q, a, b = (np.full(6, n) for n in (0.2, 0.21, 0.22))
    drive = HoldDouble(q)
    loop = ReadyDriveLoop(
        drive, JointPath([q, a, b], 0.02), JointRead(0.0, 0.0, q), lambda *_: True,
        lambda _: np.zeros(6), initial_dwell_s=0.04,
    )
    for t in (0.00, 0.02):
        drive.t = t
        assert loop.cycle(lambda: drive.t).state == "checking_initial_hold"
    assert not drive.commands
    drive.t = 0.04
    assert loop.cycle(lambda: drive.t).state == "moving"
    drive.t = 0.06
    assert loop.cycle(lambda: drive.t).state == "moving"
    np.testing.assert_allclose(drive.commands, [a])

    loop.stop()
    drive.t = 0.08
    assert loop.cycle(lambda: drive.t).state == "stopped"
    drive.t = 0.10
    assert loop.cycle(lambda: drive.t).state == "stopped"
    np.testing.assert_allclose(drive.commands, [a])
    np.testing.assert_allclose(drive.flushes[-2:], [a, a])


def test_long_precheck_keeps_six_axis_feedback_fresh_before_first_command():
    q = np.full(6, 0.2)
    path = JointPath(np.linspace(q, q + 0.1, 688), 0.02)

    class RoundRobinHold(HoldDouble):
        def __init__(self):
            super().__init__(q)
            self.sample_times = list(np.linspace(-0.05, 0.0, 6))

        def poll_positions(self):
            self.sample_times.pop(0)
            self.sample_times.append(self.t)
            return JointRead(self.sample_times[0], self.t, self.feedback)

    drive = RoundRobinHold()
    checked = 0

    def approve(*_):
        nonlocal checked
        checked += 1
        drive.t += 0.00018
        return True

    loop = ReadyDriveLoop(
        drive, path, JointRead(-0.05, 0.0, q), approve,
        lambda _: np.zeros(6), initial_dwell_s=0.0,
    )
    for _ in range(len(path.points)):
        started_at = drive.t
        result = loop.cycle(lambda: drive.t)
        assert result.state != "fault", result
        if drive.commands:
            break
        drive.t = max(drive.t, started_at + 0.01)

    assert checked == len(path.points)
    assert len(drive.flushes) > 6
    np.testing.assert_array_equal(drive.commands, [path.points[1]])


def test_initial_hold_with_stale_feedback_never_advances():
    q = np.full(6, 0.2)
    drive = HoldDouble(q)
    loop = ReadyDriveLoop(
        drive, JointPath([q, q + 0.02], 0.02), JointRead(0.0, 0.0, q), lambda *_: True,
        lambda _: np.zeros(6), initial_dwell_s=0.04,
    )
    drive.read_enabled = False
    assert loop.cycle(lambda: 0.0).state == "checking_initial_hold"
    result = loop.cycle(lambda: 0.2)
    assert result.state == "fault" and result.cause == "joint_feedback_stale_during_takeover"
    assert not drive.commands
    np.testing.assert_allclose(drive.flushes, [q, q])


def test_hold_waits_for_post_enable_feedback_when_pre_enable_sample_is_old():
    q = np.full(6, 0.2)
    drive = HoldDouble(q)
    path = JointPath([q, q + 0.02], 0.02)
    loop = ReadyDriveLoop(
        drive, path, JointRead(0.0, 0.05, q), lambda *_: True,
        lambda _: np.zeros(6), initial_dwell_s=0.04, auto_start=False,
    )
    drive.read_enabled = False
    assert loop.cycle(lambda: 0.17).state == "checking_initial_hold"
    assert not loop.request_move(path)

    drive.read_enabled = True
    drive.t = 0.22
    assert loop.cycle(lambda: drive.t).state == "checking_initial_hold"
    drive.t = 0.27
    assert loop.cycle(lambda: drive.t).state == "holding_start"
    assert not drive.commands


def test_operator_session_holds_without_advancing_until_move_requested():
    q = np.full(6, 0.2)
    drive = HoldDouble(q)
    path = JointPath([q, q + 0.01], 0.02)
    loop = ReadyDriveLoop(
        drive, path, JointRead(0.0, 0.0, q), lambda *_: True,
        lambda _: np.zeros(6), initial_dwell_s=0.04, auto_start=False,
    )
    assert not loop.request_move(path)
    for t in (0.0, 0.02, 0.04, 0.06):
        drive.t = t
        status = loop.cycle(lambda: drive.t)
    assert status.state == "holding_start" and not drive.commands
    wrong_origin = JointPath(path.points + 0.001, path.period_s)
    assert not loop.request_move(wrong_origin)
    assert loop.request_move(path)
    drive.t = 0.08
    assert loop.cycle(lambda: drive.t).state == "moving"
    assert not drive.commands


def test_verified_hold_that_drifts_rejects_motion_and_reports_the_axis():
    q = np.full(6, 0.2)
    drive = HoldDouble(q)
    path = JointPath([q, q + 0.01], 0.02)
    loop = ReadyDriveLoop(
        drive, path, JointRead(0.0, 0.0, q), lambda *_: True,
        lambda _: np.zeros(6), initial_dwell_s=0.04, auto_start=False,
    )
    for t in (0.0, 0.02, 0.04):
        drive.t = t
        status = loop.cycle(lambda: drive.t)
    assert status.state == "holding_start"

    drive.t = 0.06
    drive.feedback[2] += 0.012
    status = loop.cycle(lambda: drive.t)
    assert status.state == "fault"
    assert "joint3 error 0.01200 rad" in status.cause
    assert not loop.request_move(path)
    assert not drive.commands


def test_small_steady_offset_can_pass_but_fresh_drift_revokes_hold():
    q = np.full(6, 0.2)
    drive = HoldDouble(q)
    path = JointPath([q, q + 0.02], 0.02)
    loop = ReadyDriveLoop(
        drive, path, JointRead(0.0, 0.0, q), lambda *_: True,
        lambda _: np.zeros(6), initial_dwell_s=0.04, limits=ReadyLimits(start_tolerance_rad=0.015), auto_start=False,
    )
    for t, offset in ((0.0, 0.004), (0.02, 0.008), (0.04, 0.011), (0.06, 0.011)):
        drive.t = t
        drive.feedback[2] = q[2] + offset
        assert loop.cycle(lambda: t).state == "checking_initial_hold"

    drive.t = 0.09
    assert loop.cycle(lambda: drive.t).state == "holding_start"
    assert loop.request_move(path)
    drive.t = 0.10
    drive.feedback[2] = q[2] + 0.014
    assert loop.cycle(lambda: drive.t).cause == "arm_moved_after_ready_request"
    assert not drive.commands
