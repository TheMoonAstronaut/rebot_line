import pytest
import numpy as np

from rebot_line_robot.ready_motion import JointFeedback, JointPath, ReadyMove


def test_sdk_dwell_separation_keeps_the_start_and_every_advancing_target():
    start, middle, goal = (np.full(6, x) for x in (0.0, 0.1, 0.2))
    original = JointPath([start, start, start, middle, middle, goal], 0.01)
    hold_s, advancing = original.split_initial_dwell()
    assert hold_s == 0.02
    assert advancing.period_s == original.period_s
    np.testing.assert_array_equal(advancing.points, [start, middle, middle, goal])


def test_speed_cap_extends_timing_without_changing_targets():
    path = JointPath(np.array([[0.0] * 6, [0.01] * 6, [0.03] * 6]), 0.01)
    slower = path.limit_speed(0.25)
    np.testing.assert_array_equal(slower.points, path.points)
    assert np.max(np.abs(np.diff(slower.points, axis=0))) / slower.period_s <= 0.25
    assert slower.limit_speed(1.2).period_s == slower.period_s


def test_ready_move_waits_for_fresh_arrival_confirmation_and_leaves_target_held():
    start, middle, goal = (np.full(6, x) for x in (0.3, 0.31, 0.32))
    published = []
    move = ReadyMove(JointPath([start, middle, goal], 0.02), lambda *_: True, published.append)

    assert move.tick(1.00, JointFeedback(start, 1.00)) == "moving"
    assert move.tick(1.01, JointFeedback(start, 1.01)) == "moving"
    assert not published
    assert move.tick(1.02, JointFeedback(start, 1.02)) == "moving"
    assert move.tick(1.04, JointFeedback(middle, 1.04)) == "settling"
    assert move.tick(1.05, JointFeedback(goal, 1.05)) == "settling"
    assert move.tick(1.15, JointFeedback(goal, 1.05)) == "settling"
    assert move.tick(1.26, JointFeedback(goal, 1.26)) == "holding"
    np.testing.assert_allclose(published, [middle, goal])


def test_stop_keeps_last_accepted_position_without_submitting_another_target():
    start, goal = np.full(6, 0.2), np.full(6, 0.3)
    published = []
    move = ReadyMove(JointPath([start, goal], 0.02), lambda *_: True, published.append)
    assert move.tick(1.0, JointFeedback(start, 1.0)) == "moving"
    move.stop()
    assert move.tick(1.02, JointFeedback(start, 1.02)) == "stopped"
    assert not published


def test_changed_start_and_failed_precheck_do_not_publish():
    start, goal = np.full(6, 0.2), np.full(6, 0.3)
    published = []
    path = JointPath([start, goal], 0.02)
    moved = ReadyMove(path, lambda *_: True, published.append)
    assert moved.tick(1.0, JointFeedback(start + 0.02, 1.0)) == "fault"
    assert moved.reason == "start_pose_changed"

    rejected = ReadyMove(path, lambda *_: False, published.append)
    assert rejected.tick(1.0, JointFeedback(start, 1.0)) == "fault"
    assert rejected.reason == "path_precheck_rejected"
    assert not published


def test_rejection_in_later_precheck_batch_prevents_any_motion():
    start = np.full(6, 0.2)
    goal = start + 0.03
    path = JointPath(np.linspace(start, goal, 81), 0.02)
    published = []
    move = ReadyMove(path, lambda _previous, target, _period: not np.array_equal(target, goal), published.append)

    assert move.tick(1.0, JointFeedback(start, 1.0)) == "checking_path"
    for tick in range(1, 80):
        t = 1.0 + 0.01 * tick
        if move.tick(t, JointFeedback(start, t)) == "fault":
            break
    assert move.reason == "path_precheck_rejected"
    assert not published


def test_stop_or_stale_feedback_during_precheck_never_publishes():
    start = np.full(6, 0.2)
    path = JointPath(np.linspace(start, start + 0.03, 81), 0.02)
    published = []
    stopped = ReadyMove(path, lambda *_: True, published.append)
    stale = ReadyMove(path, lambda *_: True, published.append)

    for move in (stopped, stale):
        assert move.tick(1.0, JointFeedback(start, 1.0)) == "checking_path"
    stopped.stop()
    assert stopped.tick(1.02, JointFeedback(start, 1.02)) == "stopped"
    assert stale.tick(1.2, JointFeedback(start, 1.0)) == "fault"
    assert stale.reason == "joint_feedback_stale"
    assert not published


def test_runtime_waypoint_rejection_and_stale_feedback_stop_advancement():
    start, goal = np.full(6, 0.2), np.full(6, 0.3)
    path = JointPath([start, goal], 0.02)
    published = []
    approvals = iter([True, False])
    rejected = ReadyMove(path, lambda *_: next(approvals), published.append)
    assert rejected.tick(1.0, JointFeedback(start, 1.0)) == "moving"
    assert rejected.tick(1.02, JointFeedback(start, 1.02)) == "fault"
    assert rejected.reason == "waypoint_rejected:1"
    assert not published

    published.clear()
    stale = ReadyMove(path, lambda *_: True, published.append)
    assert stale.tick(1.0, JointFeedback(start, 1.0)) == "moving"
    assert stale.tick(1.20, JointFeedback(start, 1.0)) == "fault"
    assert stale.reason == "joint_feedback_stale"
    assert not published


def test_feedback_noise_does_not_replace_the_held_path_origin():
    start = np.zeros(6)
    first = start + 0.0001
    goal = start + 0.02
    noisy = start + 0.001
    published = []
    approvals = []

    def approve(previous, target, _period):
        approvals.append((previous.copy(), target.copy()))
        return target[1] > previous[1]

    move = ReadyMove(JointPath([start, first, goal], 0.02), approve, published.append)
    assert move.tick(1.00, JointFeedback(noisy, 1.00)) == "moving"
    assert move.tick(1.02, JointFeedback(noisy, 1.02)) == "moving"
    np.testing.assert_array_equal(approvals[-1], (start, first))
    np.testing.assert_array_equal(published, [first])



def test_resample_aligns_ready_waypoints_without_raising_joint_speed():
    old = JointPath.min_jerk(np.zeros(6), np.full(6, 1.1), 6.0, rate_hz=100).limit_speed(.25)
    new = old.resample(.02).limit_speed(.25)
    np.testing.assert_array_equal(new.points[0], old.points[0])
    np.testing.assert_array_equal(new.points[-1], old.points[-1])
    assert new.period_s == pytest.approx(.02)
    assert np.max(np.abs(np.diff(new.points, axis=0)) / new.period_s) <= .25 + 1e-12
    old_ticks = (len(old.points) - 1) * int(np.ceil(old.period_s / .01))
    new_ticks = (len(new.points) - 1) * int(np.ceil(new.period_s / .01 - 1e-9))
    assert new_ticks < old_ticks
