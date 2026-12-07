"""Park an empty gripper at zero before releasing a freshly homed arm."""

import numpy as np

from .gripper_cycle import GripperCommand
from .ready_drive_loop import ReadyDriveStatus
from .ready_motion import JointFeedback
from .rs_drive import HOME_TOLERANCE_RAD


class HomeRelease:
    def __init__(self, drive, gripper, feedback: JointFeedback, limits) -> None:
        self.drive, self.gripper = drive, gripper
        self.feedback, self.limits = feedback, limits
        self.phase = "starting" if gripper is not None else "release_arm"
        self.fault = None
        self.gripper_position_rad = None
        self._started_at = None
        self._settled_at = None
        self._last_jaw = None

    def stop(self) -> None:
        self.fault = "home_release_stopped"

    def retry(self) -> None:
        # Reset acknowledgement may arrive late. A blocked closing motion needs
        # onsite handling rather than repeatedly restarting its timeout.
        if self.phase in {"reset_gripper", "release_arm"}:
            self.fault = None

    def cycle(self, now) -> ReadyDriveStatus:
        try:
            if self.phase == "release_arm" and self.fault is None:
                self.drive.release_at_home(self.limits.feedback_max_age_s)
                return ReadyDriveStatus("released", None)
            self.drive.flush_hold()
            sample = self.drive.poll_positions()
            if sample is not None:
                self.feedback = JointFeedback(sample.q_rad, sample.start_s)
            if self.fault is not None:
                return ReadyDriveStatus("fault", self.fault)
            held = self.drive.held_position
            if (held is None or np.any(held) or not 0 <= now() - self.feedback.t_s <= self.limits.feedback_max_age_s
                    or np.max(np.abs(self.feedback.q_rad)) > HOME_TOLERANCE_RAD):
                raise RuntimeError("gripper parking requires fresh arm feedback at mechanical zero")
            if self.phase == "starting":
                if self.gripper.may_be_enabled:
                    raise RuntimeError("gripper parking requires prior Reset after release or empty closure")
                self.gripper.begin_enable()
                self._started_at = now()
                self.phase = "close_gripper"
            if self.phase == "reset_gripper":
                if self.gripper.poll_reset():
                    self.phase = "release_arm"
                return ReadyDriveStatus("parking_gripper", None)

            cfg = self.gripper.settings
            if now() - self._started_at > cfg.parking_timeout_s:
                raise RuntimeError("gripper_parking_timeout")
            sample = self.gripper.poll_feedback()
            if sample is None:
                return ReadyDriveStatus("parking_gripper", None)
            jaw, _ = sample
            self.gripper.send(GripperCommand(0.0, cfg.position_kp, cfg.position_kd, 0.0))
            fresh = self._last_jaw is None or jaw.sampled_at_s > self._last_jaw.sampled_at_s
            if fresh:
                stable = abs(jaw.position_rad) <= cfg.parking_tolerance_rad and abs(jaw.velocity_rad_s) <= cfg.settling_velocity_rad_s
                drift = self._last_jaw is not None and abs(jaw.position_rad - self._last_jaw.position_rad) > cfg.stall_position_tolerance_rad
                gap = self._last_jaw is not None and jaw.sampled_at_s - self._last_jaw.sampled_at_s > cfg.feedback_max_age_s
                if not stable:
                    self._settled_at = None
                elif self._settled_at is None or drift or gap:
                    self._settled_at = jaw.sampled_at_s
                elif jaw.sampled_at_s - self._settled_at >= cfg.stall_confirm_s:
                    self.gripper_position_rad = jaw.position_rad
                    self.gripper.begin_disable()
                    self.phase = "reset_gripper"
                self._last_jaw = jaw
            return ReadyDriveStatus("parking_gripper", None)
        except Exception as exc:
            self.fault = str(exc)
            return ReadyDriveStatus("fault", self.fault)
