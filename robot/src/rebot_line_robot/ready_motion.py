"""Check and advance a prepared six-axis path towards the observation pose."""

from collections.abc import Callable
from dataclasses import dataclass
import math
from threading import Lock

import numpy as np


PATH_CHECKS_PER_TICK = 16


@dataclass(frozen=True)
class JointPath:
    """A path's first row is its starting pose, followed by equally timed targets."""

    points: np.ndarray
    period_s: float

    def __post_init__(self) -> None:
        points = np.array(self.points, dtype=float, copy=True)
        if points.ndim != 2 or points.shape[1] != 6 or len(points) < 2 or not np.isfinite(points).all():
            raise ValueError("expected a finite joint path of shape (steps + 1, 6)")
        if not 0 < self.period_s < math.inf:
            raise ValueError("path period must be finite and positive")
        points.setflags(write=False)
        object.__setattr__(self, "points", points)

    @classmethod
    def min_jerk(cls, start: np.ndarray, end: np.ndarray, duration_s: float, rate_hz: float = 50) -> "JointPath":
        if not 0 < duration_s < math.inf or not 0 < rate_hz < math.inf:
            raise ValueError("trajectory duration and rate must be finite and positive")
        steps = math.ceil(duration_s * rate_hz)
        t = np.linspace(0, 1, steps + 1)
        fraction = t**3 * (10 + t * (-15 + 6 * t))
        return cls(start + np.outer(fraction, end - start), duration_s / steps)

    def first_rejected(self, approve: Callable[[np.ndarray, np.ndarray, float], bool]) -> int | None:
        for i in range(1, len(self.points)):
            if not approve(self.points[i - 1], self.points[i], self.period_s):
                return i
        return None

    def limit_speed(self, max_joint_velocity_rad_s: float) -> "JointPath":
        """Slow the same waypoints uniformly to meet a joint speed cap."""
        if not 0 < max_joint_velocity_rad_s < math.inf:
            raise ValueError("joint speed cap must be finite and positive")
        max_step = float(np.max(np.abs(np.diff(self.points, axis=0))))
        period = max(self.period_s, max_step / max_joint_velocity_rad_s)
        return JointPath(self.points, period)

    def resample(self, period_s: float) -> "JointPath":
        """Resample the time-scaled joint path at a controller-friendly period."""
        if not 0 < period_s < math.inf:
            raise ValueError("resampling period must be finite and positive")
        last = len(self.points) - 1
        steps = math.ceil(last * self.period_s / period_s)
        old_index = np.arange(last + 1)
        new_index = np.linspace(0, last, steps + 1)
        points = np.stack([np.interp(new_index, old_index, axis) for axis in self.points.T], axis=1)
        return JointPath(points, period_s)

    def split_initial_dwell(self) -> tuple[float, "JointPath"]:
        """Separate repeated copies of the start pose from advancing waypoints."""
        changed = np.flatnonzero(np.max(np.abs(self.points[1:] - self.points[0]), axis=1) > 1e-10)
        if not changed.size:
            raise ValueError("path contains no advancing waypoint")
        prefix = int(changed[0])
        if not prefix:
            return 0.0, self
        points = np.vstack((self.points[0], self.points[prefix + 1:]))
        return prefix * self.period_s, JointPath(points, self.period_s)


def return_home_path(held_position: np.ndarray, speed: float) -> JointPath:
    """SDK example 8's six-axis zero target and time-scaled minimum jerk."""
    if not 0 < speed < math.inf:
        raise ValueError("home speed cap must be finite and positive")
    duration = max(0.2, 2 * float(np.max(np.abs(held_position))) / speed)
    return JointPath.min_jerk(held_position, np.zeros(6), duration, rate_hz=50).limit_speed(speed)


@dataclass(frozen=True)
class JointFeedback:
    q_rad: np.ndarray
    t_s: float


@dataclass(frozen=True)
class ReadyLimits:
    start_tolerance_rad: float = 0.01
    tracking_tolerance_rad: float = 0.06
    arrival_tolerance_rad: float = 0.015
    feedback_max_age_s: float = 0.15
    settle_s: float = 0.2
    arrival_timeout_s: float = 2.0
    static_stability_rad: float = 0.002

    def __post_init__(self) -> None:
        if any(not 0 < value < math.inf for value in vars(self).values()):
            raise ValueError("ready limits must be finite and positive")
        if self.arrival_tolerance_rad > self.tracking_tolerance_rad or self.settle_s >= self.arrival_timeout_s:
            raise ValueError("arrival must fit within the tracking tolerance and settle timeout")
        if self.static_stability_rad > self.start_tolerance_rad:
            raise ValueError("stationary drift tolerance must fit within the start tolerance")


class ReadyMove:
    """Advance checked targets for a drive that continuously holds its last target.

    The drive owns holding and hardware shutdown. This module never enables or
    disables motors. ``publish`` must submit a target to the holding controller
    without blocking on the motion. Feedback and ticks share a monotonic clock.
    """

    def __init__(
        self,
        path: JointPath,
        approve: Callable[[np.ndarray, np.ndarray, float], bool],
        publish: Callable[[np.ndarray], None],
        limits: ReadyLimits = ReadyLimits(),
    ) -> None:
        self.path = path
        self.approve = approve
        self.publish = publish
        self.limits = limits
        self.status = "idle"
        self.reason: str | None = None
        self._lock = Lock()
        self._checked_waypoints = 0
        self._index = 0
        self._last_target: np.ndarray | None = None
        self._sent_at = 0.0
        self._in_tolerance_since: float | None = None
        self._last_feedback_t = -math.inf

    def stop(self) -> None:
        """Latch stop and leave the drive holding the last submitted target."""
        with self._lock:
            if self.status in {"idle", "checking_path", "moving", "settling", "holding"}:
                self.status, self.reason = "stopped", "stop_requested"

    def tick(self, now_s: float, feedback: JointFeedback | None) -> str:
        with self._lock:
            if self.status not in {"idle", "checking_path", "moving", "settling", "holding"}:
                return self.status
            if not math.isfinite(now_s) or (self._last_target is not None and now_s < self._sent_at):
                return self._fault("invalid_clock")
            if feedback is None or not math.isfinite(feedback.t_s) or not (
                0 <= now_s - feedback.t_s <= self.limits.feedback_max_age_s
            ):
                return self._fault("joint_feedback_stale")
            if feedback.t_s < self._last_feedback_t:
                return self._fault("joint_feedback_out_of_order")
            q = np.asarray(feedback.q_rad, dtype=float)
            if q.shape != (6,) or not np.isfinite(q).all():
                return self._fault("joint_feedback_invalid")
            self._last_feedback_t = feedback.t_s

            if self.status in {"idle", "checking_path"}:
                if np.max(np.abs(q - self.path.points[0])) > self.limits.start_tolerance_rad:
                    return self._fault("start_pose_changed")
                # Yield between batches so the caller keeps refreshing hold and feedback.
                points = self.path.points
                last = min(self._checked_waypoints + PATH_CHECKS_PER_TICK, len(points) - 1)
                for index in range(self._checked_waypoints + 1, last + 1):
                    if not self.approve(points[index - 1], points[index], self.path.period_s):
                        return self._fault("path_precheck_rejected")
                self._checked_waypoints = last
                if last < len(points) - 1:
                    self.status = "checking_path"
                    return self.status
                # The drive already holds this target. Measured feedback can jitter
                # around it and must not replace the planned start command.
                self._last_target, self._sent_at = self.path.points[0].copy(), now_s
                self.status = "moving"
                return self.status

            error = float(np.max(np.abs(q - self._last_target)))
            if error > self.limits.tracking_tolerance_rad:
                axis = int(np.argmax(np.abs(q - self._last_target)))
                return self._fault(f"tracking_error: waypoint {self._index}, joint{axis + 1}, "
                                   f"error {error:.5f} rad, feedback age {now_s - feedback.t_s:.3f} s")
            if self.status == "holding":
                return self._fault("hold_position_error") if error > self.limits.arrival_tolerance_rad else self.status
            if self.status == "settling":
                if now_s - self._sent_at > self.limits.arrival_timeout_s:
                    return self._fault("arrival_timeout")
                if error > self.limits.arrival_tolerance_rad:
                    self._in_tolerance_since = None
                elif feedback.t_s > self._sent_at:
                    if self._in_tolerance_since is None:
                        self._in_tolerance_since = feedback.t_s
                    if feedback.t_s - self._in_tolerance_since >= self.limits.settle_s:
                        self.status = "holding"
                return self.status

            elapsed = now_s - self._sent_at
            if elapsed + 1e-9 < self.path.period_s:
                return self.status
            index = self._index + 1
            point = self.path.points[index]
            if not self.approve(self._last_target, point, max(self.path.period_s, elapsed)):
                return self._fault(f"waypoint_rejected:{index}")
            self._index = index
            if index == len(self.path.points) - 1:
                self.status = "settling"
            return self._send(point, now_s)

    def _send(self, q: np.ndarray, now_s: float) -> str:
        try:
            self.publish(q.copy())
        except (OSError, RuntimeError):
            return self._fault("target_submission_failed")
        self._last_target, self._sent_at = q.copy(), now_s
        return self.status

    def _fault(self, reason: str) -> str:
        self.status, self.reason = "fault", reason
        return self.status
