"""Single-cycle supervision for a drive that has already taken over a held arm."""

from collections.abc import Callable
from dataclasses import dataclass
from threading import Event

import numpy as np

from .joint_feedback import JointRead
from .ready_motion import JointFeedback, JointPath, ReadyLimits, ReadyMove
from .rs_drive import RsSixAxisDrive


@dataclass(frozen=True)
class ReadyDriveStatus:
    state: str
    cause: str | None = None


class ReadyDriveLoop:
    """Own the target updates, not the hardware's enable and release lifecycle.

    The caller runs one cycle at a time and keeps calling it during holds.
    One feedback query is made between successive hold refreshes.
    """

    def __init__(
        self, drive: RsSixAxisDrive, path: JointPath, initial: JointRead,
        approve: Callable[[np.ndarray, np.ndarray, float], bool],
        gravity_at: Callable[[np.ndarray], np.ndarray], initial_dwell_s: float,
        limits: ReadyLimits = ReadyLimits(), *, auto_start: bool = True,
    ) -> None:
        if not 0 <= initial_dwell_s < float("inf"):
            raise ValueError("initial dwell must be finite and nonnegative")
        self.drive = drive
        self.gravity_at = gravity_at
        self.feedback = JointFeedback(initial.q_rad.copy(), initial.start_s)
        self.initial_pose = initial.q_rad.copy()
        self.initial_dwell_s = initial_dwell_s
        self.limits = limits
        self.motion = ReadyMove(path, approve, self._submit, limits)
        self._first_cycle_at: float | None = None
        self._hold_observed_since: float | None = None
        self._hold_observed_pose: np.ndarray | None = None
        self._hold_verified = False
        self._move_requested = auto_start
        self._stop = Event()
        self._fault: str | None = None

    def stop(self) -> None:
        self._stop.set()

    def request_move(self, path: JointPath) -> bool:
        """Allow one ready move after stationary takeover has been observed."""
        if (self._stop.is_set() or self._fault or not self._hold_verified or self._move_requested
                or self.motion.status != "idle" or not np.array_equal(path.points[0], self.initial_pose)):
            return False
        self.motion.path = path
        self._move_requested = True
        return True

    def cycle(self, now: Callable[[], float]) -> ReadyDriveStatus:
        if self._first_cycle_at is None:
            self._first_cycle_at = now()
        if self._stop.is_set():
            self.motion.stop()
        try:
            self.drive.flush_hold()
            sample = self.drive.poll_positions()
        except Exception as exc:
            self.motion.stop()
            self._fault = self._fault or str(exc)
        else:
            if sample is not None:
                # Use the oldest sample in the sweep for the freshness check.
                self.feedback = JointFeedback(sample.q_rad.copy(), sample.start_s)

        if self._fault is not None:
            return ReadyDriveStatus("fault", self._fault)
        if self._stop.is_set():
            self.motion.stop()
            return ReadyDriveStatus(self.motion.status, self.motion.reason)

        t = now()
        if self.motion.status == "idle":
            # The initial positions are from before the motors were enabled.
            # Give the live loop one feedback interval to collect its own sweep.
            if sample is None and self._hold_observed_since is None:
                if t - self._first_cycle_at > self.limits.feedback_max_age_s:
                    return self._stop_with_fault("joint_feedback_stale_during_takeover")
                return ReadyDriveStatus("checking_initial_hold")
            if not 0 <= t - self.feedback.t_s <= self.limits.feedback_max_age_s:
                return self._stop_with_fault("joint_feedback_stale_during_takeover")
            error = np.abs(self.feedback.q_rad - self.initial_pose)
            axis = int(np.argmax(error))
            if error[axis] > self.limits.start_tolerance_rad:
                return self._stop_with_fault(
                    f"hold_moved_before_ready: joint{axis + 1} error {error[axis]:.5f} rad "
                    f"(limit {self.limits.start_tolerance_rad:.5f} rad)"
                )
            if sample is None:
                return ReadyDriveStatus("holding_start" if self._hold_verified else "checking_initial_hold")
            if self._hold_observed_pose is None or np.max(
                np.abs(self.feedback.q_rad - self._hold_observed_pose)
            ) > self.limits.static_stability_rad:
                if self._hold_verified and self._move_requested:
                    return self._stop_with_fault("arm_moved_after_ready_request")
                self._hold_observed_since = sample.start_s
                self._hold_observed_pose = self.feedback.q_rad.copy()
                self._hold_verified = False
            if sample.start_s - self._hold_observed_since < self.initial_dwell_s:
                return ReadyDriveStatus("checking_initial_hold")
            self._hold_verified = True
            if not self._move_requested:
                return ReadyDriveStatus("holding_start")
        try:
            return ReadyDriveStatus(self.motion.tick(t, self.feedback), self.motion.reason)
        except Exception as exc:
            return self._stop_with_fault(f"motion supervision failed: {exc}")

    def _stop_with_fault(self, cause: str) -> ReadyDriveStatus:
        self.motion.stop()
        self._fault = cause
        return ReadyDriveStatus("fault", cause)

    def _submit(self, target_q: np.ndarray) -> None:
        if self._stop.is_set():
            raise RuntimeError("stop requested")
        torque = self.gravity_at(self.feedback.q_rad)
        self.drive.set_hold_target(target_q, torque)
