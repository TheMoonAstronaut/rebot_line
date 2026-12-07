"""Run a freshly checked wrist skill using the existing shared CAN owner."""

from collections.abc import Callable, Mapping

import numpy as np

from ...gripper_cycle import GripperCommand, GripperCycle
from .lift_sequence import EMPTY_PICKUP_LOWER, EMPTY_RETURN_STAGES, LiftLeg, LiftSequence
from ...ready_drive_loop import ReadyDriveStatus
from ...ready_motion import JointFeedback, ReadyLimits
from ...rs_drive import RsSixAxisDrive
from ...rs_gripper_drive import RsGripperDrive


class LiveLift:
    """Service both actuators in one tick. The host owns operator stop and CAN shutdown."""

    def __init__(
        self, drive: RsSixAxisDrive, gripper: RsGripperDrive, legs: Mapping[str, LiftLeg], opening_m: float,
        initial: JointFeedback, gravity_at: Callable[[np.ndarray], np.ndarray], limits: ReadyLimits,
        *, hold_open_during_retreat: bool = False, payload_gravity=None, verify_pickup=False,
        wait_for_transport=False,
    ) -> None:
        self.drive, self.gripper = drive, gripper
        self.feedback = initial
        self.gravity_at, self.limits = gravity_at, limits
        self._start_q = legs["pregrasp"].path.points[0]
        self._disabling = False
        self._started = False
        self._hold_open_during_retreat = hold_open_during_retreat
        self._awaiting_placement_check = False
        self._placement_checked = False
        self._payload = payload_gravity
        self._payload_fraction = 0.0
        self._payload_last_s = None
        self._transport_jaw_sample = None
        self._transport_jaw_settled = False
        self.sequence = LiftSequence(legs, GripperCycle(gripper.settings), opening_m, self._publish, limits,
                                     verify_pickup=verify_pickup, wait_for_transport=wait_for_transport)

    def transport_hold_stamp(self, now, settings):
        if self.sequence.state != "await_transport" or self.sequence.gripper.state != "holding":
            return None
        jaw = self.sequence.gripper.feedback
        contact = self.sequence.gripper.contact_position_rad
        held = self.drive.held_position
        if (jaw is None or contact is None or held is None
                or not 0 <= now - self.feedback.t_s <= self.limits.feedback_max_age_s
                or not 0 <= now - jaw.sampled_at_s <= self.gripper.settings.feedback_max_age_s
                or np.max(np.abs(self.feedback.q_rad-held)) > self.limits.arrival_tolerance_rad
                or np.max(np.abs(self.feedback.q_rad-settings["hold_q_rad"])) > self.limits.arrival_tolerance_rad
                or abs(jaw.position_rad - contact) > self.gripper.settings.stall_position_tolerance_rad
                or -jaw.torque_nm < settings["minimum_holding_torque_nm"]):
            return None
        previous = self._transport_jaw_sample
        if previous is not None and jaw.sampled_at_s < previous.sampled_at_s:
            return None
        if previous is None or jaw.sampled_at_s > previous.sampled_at_s:
            limit = self.gripper.settings.settling_velocity_rad_s
            settled = abs(jaw.velocity_rad_s) <= limit
            if not settled and previous is not None:
                # An isolated velocity spike can be checked against consecutive measured angles.
                elapsed = jaw.sampled_at_s - previous.sampled_at_s
                settled = (elapsed <= self.gripper.settings.feedback_max_age_s
                           and abs(jaw.position_rad - previous.position_rad) <= limit * elapsed)
            self._transport_jaw_sample = jaw
            self._transport_jaw_settled = settled
        if not self._transport_jaw_settled:
            return None
        return min(self.feedback.t_s, jaw.sampled_at_s)

    def confirm_pickup(self) -> bool:
        return self.sequence.confirm_pickup()

    def confirm_empty_pickup(self) -> bool:
        import time
        return self.sequence.confirm_empty_pickup(time.monotonic())

    def confirm_support(self) -> bool:
        return self.sequence.confirm_support()

    def confirm_release(self) -> bool:
        return self.sequence.confirm_release()

    def confirm_placement(self) -> bool:
        if not self._awaiting_placement_check or self.sequence.state != "retreat":
            return False
        if self._payload_fraction > 0:
            return False
        self._awaiting_placement_check = False
        self._placement_checked = True
        return True

    def stop(self, reason: str = "stop_requested") -> None:
        self.sequence.stop(reason)

    def cycle(self, now: Callable[[], float]) -> ReadyDriveStatus:
        try:
            self.drive.flush_hold()
            sample = self.drive.poll_positions()
            if sample is not None:
                self.feedback = JointFeedback(sample.q_rad, sample.start_s)
        except Exception as exc:
            self.stop(str(exc))

        try:
            self._cycle_gripper_and_sequence(now)
            self._refresh_payload(now())
        except Exception as exc:
            self.stop(str(exc))
        state = ("await_placement_check" if self._awaiting_placement_check and self.sequence.state != "fault"
                 else self.sequence.state)
        return ReadyDriveStatus(state, self.sequence.cause)

    def _cycle_gripper_and_sequence(self, now: Callable[[], float]) -> None:
        if not self._started:
            if self.sequence.state == "fault":
                return
            held = self.drive.held_position
            if (held is None or not np.array_equal(held, self._start_q)
                    or not 0 <= now() - self.feedback.t_s <= self.limits.feedback_max_age_s
                    or np.max(np.abs(self.feedback.q_rad - held)) > self.limits.start_tolerance_rad):
                raise RuntimeError("start pose changed before gripper enable")
            self._started = True
            self.gripper.begin_enable()

        if self._disabling:
            if not self.gripper.poll_reset():
                return  # Keep the arm's current hold target until the gripper is in Reset.
            self._disabling = False
            self.sequence.confirm_empty_reset()

        jaw = None
        if self.gripper.may_be_enabled:
            sample = self.gripper.poll_feedback()
            if sample is None and self.sequence.state == "checking_start":
                return
            if sample is not None:
                jaw, _ = sample

        empty_open_hold = self.sequence.empty_pickup and self.sequence.state in {
            EMPTY_PICKUP_LOWER, *EMPTY_RETURN_STAGES, 'complete', 'fault'}
        if ((self._hold_open_during_retreat or empty_open_hold) and self.sequence.gripper.state == "released"
                and (self.sequence.state == "retreat" or empty_open_hold) and jaw is not None
                and abs(jaw.position_rad - self.gripper.settings.angle_for_opening(
                    self.gripper.settings.max_commanded_opening_m)) > self.gripper.settings.arrival_error_rad):
            self.stop("release_opening_changed")
        if self._awaiting_placement_check and self.sequence.state != "fault":
            if jaw is not None:
                cfg = self.gripper.settings
                self.gripper.send(GripperCommand(cfg.angle_for_opening(cfg.max_commanded_opening_m),
                                                 cfg.position_kp, cfg.position_kd))
            return
        state = self.sequence.tick(now(), self.feedback, jaw)
        empty_open_hold = self.sequence.empty_pickup and self.sequence.state in {
            EMPTY_PICKUP_LOWER, *EMPTY_RETURN_STAGES, 'complete', 'fault'}
        gripper = self.sequence.gripper
        if (self._hold_open_during_retreat and gripper.state == "released"
                and self.sequence.state == "retreat" and not self._placement_checked):
            self._awaiting_placement_check = True
        # Opening timeout happens before any pregrasp motion or closing command.
        # Reset the known-empty jaw so a supervised shutdown can return home;
        # unknown faults and a possibly suspended load keep their existing hold.
        finished = gripper.state in {"released", "empty_grasp"} or gripper.cause in {
            "gripper_close_timeout", "gripper_open_timeout",
        }
        if (gripper.state == "released" and (empty_open_hold or
                (self._hold_open_during_retreat and self.sequence.state in {"retreat", "fault"}))):
            if jaw is not None:
                cfg = gripper.settings
                self.gripper.send(GripperCommand(cfg.angle_for_opening(cfg.max_commanded_opening_m),
                                                 cfg.position_kp, cfg.position_kd))
            return
        if finished and self.gripper.may_be_enabled:
            self.gripper.begin_disable()
            self._disabling = True
        elif self.sequence.gripper_command is not None and jaw is not None:
            self.gripper.send(self.sequence.gripper_command)

    def _publish(self, q: np.ndarray) -> None:
        self.drive.set_hold_target(q, self._torque())

    def _torque(self):
        torque = self.gravity_at(self.feedback.q_rad)
        if self._payload is not None:
            torque = self._payload.combine(torque, self.feedback.q_rad, self._payload_fraction)
        return torque

    def _refresh_payload(self, now_s):
        if self._payload is None or self.sequence.state == "fault":
            return  # Preserve the last hold on a fault; never infer an unloaded jaw.
        if not 0 <= now_s - self.feedback.t_s <= self.limits.feedback_max_age_s:
            raise RuntimeError("payload requires fresh arm feedback")
        dt = 0.0 if self._payload_last_s is None else min(.05, max(0.0, now_s - self._payload_last_s))
        self._payload_last_s = now_s
        gripper = self.sequence.gripper
        if gripper.state == "holding":
            goal = 1.0
        elif gripper.state == "releasing" and not gripper.release_separated:
            goal = self._payload_fraction
        else:
            goal = 0.0
        # Ramp in over one second. Once jaw feedback confirms separation,
        # blend out over 350 ms without moving the joint position target.
        self._payload_fraction += float(np.clip(goal - self._payload_fraction, -dt / .35, dt))
        self.drive.set_hold_target(self.drive.held_position, self._torque())
