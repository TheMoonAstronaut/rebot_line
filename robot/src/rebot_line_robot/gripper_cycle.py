"""Feedback-driven RS parallel-gripper steps shared by the pick-and-place plan."""

from dataclasses import dataclass
import math
from statistics import median


_RELEASE_SEPARATION_CONFIRM_S = 0.05


@dataclass(frozen=True)
class GripperSettings:
    max_opening_m: float
    open_angle_rad: float = 5.0
    opening_limit_ratio: float = 0.98
    close_torque_nm: float = -1.5
    hold_torque_nm: float = -0.30
    brake_torque_nm: float = -0.30
    position_kp: float = 5.0
    position_kd: float = 1.0
    close_kd: float = 0.5
    arrival_error_rad: float = 0.12
    closed_angle_rad: float = 0.05
    min_closing_travel_rad: float = 0.30
    stall_velocity_rad_s: float = 0.05
    settling_velocity_rad_s: float = 0.10
    stall_position_tolerance_rad: float = 0.015
    stall_confirm_s: float = 0.25
    min_close_time_s: float = 0.40
    torque_rise_noise_factor: float = 4.0
    torque_rise_min_fraction: float = 0.10
    settled_hold_torque_fraction: float = 0.50
    feedback_max_age_s: float = 0.15
    opening_timeout_s: float = 3.0
    release_timeout_s: float = 4.5
    closing_timeout_s: float = 5.0
    parking_timeout_s: float = 5.0
    parking_tolerance_rad: float = 0.08

    def __post_init__(self) -> None:
        if not all(math.isfinite(value) for value in vars(self).values()):
            raise ValueError("gripper settings must be finite")
        if not -1.5 <= self.close_torque_nm <= self.hold_torque_nm < 0:
            raise ValueError("RS gripper closing and holding torque must be negative and bounded")
        if not self.close_torque_nm <= self.brake_torque_nm < 0:
            raise ValueError("RS gripper braking torque must be negative and bounded")
        positive = (value for name, value in vars(self).items() if name not in {"close_torque_nm", "hold_torque_nm", "brake_torque_nm"})
        if not all(value > 0 for value in positive) or self.opening_limit_ratio > 1:
            raise ValueError("gripper settings must be positive and the soft opening ratio cannot exceed one")
        if max(self.min_close_time_s, self.stall_confirm_s) >= self.closing_timeout_s:
            raise ValueError("grasp confirmation must fit within the closing timeout")
        if self.torque_rise_min_fraction >= 1:
            raise ValueError("minimum torque rise must be a fraction of the commanded closing torque")
        if self.settled_hold_torque_fraction >= 1:
            raise ValueError("settled contact effort must be a fraction of the holding torque")

    @property
    def max_commanded_opening_m(self) -> float:
        return self.max_opening_m * self.opening_limit_ratio

    def angle_for_opening(self, opening_m: float) -> float:
        if not 0 < opening_m <= self.max_commanded_opening_m:
            raise ValueError("opening must be within the gripper soft limit")
        return self.open_angle_rad * opening_m / self.max_opening_m


@dataclass(frozen=True)
class GripperFeedback:
    position_rad: float
    velocity_rad_s: float
    sampled_at_s: float
    torque_nm: float = 0.0


@dataclass(frozen=True)
class GripperCommand:
    position_rad: float
    kp: float
    kd: float
    torque_nm: float = 0.0


class GripperCycle:
    """Advance only on fresh drive feedback. The caller owns the motor lifecycle."""

    def __init__(self, settings: GripperSettings) -> None:
        self.settings = settings
        self.state = "idle"
        self.cause: str | None = None
        self.command: GripperCommand | None = None
        self.feedback: GripperFeedback | None = None
        self.contact_position_rad: float | None = None
        self._open_target_rad = 0.0
        self._closing_start_rad = 0.0
        self._open_torque_nm = 0.0
        self._moving_torques_nm: list[float] = []
        self._torque_reference: tuple[float, float] | None = None
        self._stage_started_s = 0.0
        self._stall_since_s: float | None = None
        self._stall_position_rad = 0.0
        self._stall_result: str | None = None
        self._seen_closed_angle = False
        self._load_lost_since_s: float | None = None
        self._release_start_rad = 0.0
        self._release_clear_since_s: float | None = None
        self.release_separated = False

    def start(self, opening_m: float, now_s: float) -> None:
        if self.state != "idle":
            raise RuntimeError("the gripper cycle has already started")
        if not math.isfinite(now_s):
            raise ValueError("opening requires a finite start time")
        self._open_target_rad = self.settings.angle_for_opening(opening_m)
        self._set_opening("opening", now_s)

    def request_close(self, now_s: float) -> bool:
        if self.state != "open" or not self._fresh(now_s):
            return False
        self._closing_start_rad = self.feedback.position_rad
        self._open_torque_nm = self.feedback.torque_nm
        self._stage_started_s = now_s
        self._stall_since_s = None
        self.state = "closing"
        self.command = GripperCommand(0.0, 0.0, self.settings.close_kd, self.settings.close_torque_nm)
        return True

    def request_release(self, now_s: float) -> bool:
        if self.state != "holding" or not self._fresh(now_s):
            return False
        self._open_target_rad = self.settings.angle_for_opening(self.settings.max_commanded_opening_m)
        self._release_start_rad = self.feedback.position_rad
        self._release_clear_since_s = None
        self.release_separated = False
        self._set_opening("releasing", now_s)
        return True

    def update(self, now_s: float, feedback: GripperFeedback | None) -> str:
        if self.state in {"idle", "released", "empty_grasp", "fault"}:
            return self.state
        fresh_update = feedback is not None and (self.feedback is None or feedback.sampled_at_s > self.feedback.sampled_at_s)
        if feedback is not None:
            if not all(math.isfinite(value) for value in vars(feedback).values()):
                return self._fault("invalid_gripper_feedback")
            if self.feedback is not None and feedback.sampled_at_s < self.feedback.sampled_at_s:
                return self._fault("out_of_order_gripper_feedback")
            if fresh_update:
                if self.feedback is not None:
                    gap = feedback.sampled_at_s - self.feedback.sampled_at_s
                    if gap > self.settings.feedback_max_age_s:
                        self._stall_since_s = None
                    if gap > _RELEASE_SEPARATION_CONFIRM_S:
                        self._release_clear_since_s = None
                self.feedback = feedback
        if not self._fresh(now_s):
            if self.feedback is None and now_s - self._stage_started_s <= self.settings.feedback_max_age_s:
                return self.state
            return self._fault("stale_gripper_feedback")

        elapsed = now_s - self._stage_started_s
        if self.state in {"opening", "releasing"}:
            releasing = self.state == "releasing"
            timeout = self.settings.release_timeout_s if releasing else self.settings.opening_timeout_s
            if elapsed > timeout:
                return self._fault("gripper_release_timeout" if releasing else "gripper_open_timeout")
            if releasing and fresh_update and self.feedback.sampled_at_s > self._stage_started_s:
                self._check_release_separation()
            if fresh_update and self.feedback.sampled_at_s >= self._stage_started_s and abs(
                self.feedback.position_rad - self._open_target_rad
            ) <= self.settings.arrival_error_rad and abs(self.feedback.velocity_rad_s) <= self.settings.stall_velocity_rad_s:
                self.state = "open" if self.state == "opening" else "released"
                if self.state == "released":
                    self.release_separated = True
                    self.command = None
        elif self.state == "closing":
            if elapsed > self.settings.closing_timeout_s:
                return self._fault("gripper_close_timeout")
            if fresh_update and self.feedback.sampled_at_s >= self._stage_started_s:
                self._check_contact()
        elif self.state == 'preloading':
            if elapsed > self.settings.closing_timeout_s:
                return self._fault('gripper_close_timeout')
            if fresh_update:
                fb,cfg=self.feedback,self.settings
                loaded=(fb.torque_nm<=cfg.hold_torque_nm*cfg.settled_hold_torque_fraction and
                        abs(fb.velocity_rad_s)<=cfg.settling_velocity_rad_s)
                if not loaded:self._stall_since_s=None
                elif self._stall_since_s is None or abs(fb.position_rad-self._stall_position_rad)>cfg.stall_position_tolerance_rad:
                    self._stall_since_s=fb.sampled_at_s;self._stall_position_rad=fb.position_rad
                elif fb.sampled_at_s-self._stall_since_s>=cfg.stall_confirm_s:
                    self.contact_position_rad = self._stall_position_rad
                    self.state = 'holding'
        elif self.state=='holding' and self.settings.hold_torque_nm<self.settings.brake_torque_nm:
            if fresh_update:
                if self.feedback.torque_nm<=self.settings.hold_torque_nm*self.settings.settled_hold_torque_fraction:
                    self._load_lost_since_s=None
                elif self._load_lost_since_s is None:self._load_lost_since_s=self.feedback.sampled_at_s
                elif self.feedback.sampled_at_s-self._load_lost_since_s>=self.settings.stall_confirm_s:
                    return self._fault('grasp_load_lost')
        return self.state

    def _check_contact(self) -> None:
        fb = self.feedback
        cfg = self.settings
        if (not self._seen_closed_angle and fb.position_rad > cfg.closed_angle_rad
                and fb.velocity_rad_s < -cfg.settling_velocity_rad_s
                and fb.sampled_at_s - self._stage_started_s <= cfg.min_close_time_s):
            self._moving_torques_nm.append(fb.torque_nm)
            self._torque_reference = None
        if self._closing_start_rad - fb.position_rad < cfg.min_closing_travel_rad:
            self._stall_since_s = None
            return
        near_zero = abs(fb.position_rad) <= cfg.closed_angle_rad
        if fb.position_rad <= cfg.closed_angle_rad and not self._seen_closed_angle:
            self._seen_closed_angle = True
            self._stall_since_s = None
            # Preserve calibrated braking when a task needs a stronger grasp hold.
            self.command = GripperCommand(0.0, cfg.position_kp, cfg.close_kd, cfg.brake_torque_nm)
        if abs(fb.velocity_rad_s) > cfg.settling_velocity_rad_s:
            self._stall_since_s = None
            return
        candidate = None
        # Thin objects can reach the braking range before stalling. Their static
        # load is then bounded by the smaller holding command, not close torque.
        settled_hold_load = (near_zero and self._seen_closed_angle and
                             fb.torque_nm <= cfg.brake_torque_nm * cfg.settled_hold_torque_fraction)
        if self._closing_torque_rose(fb.torque_nm) or settled_hold_load:
            candidate = "holding"
        elif near_zero:
            candidate = "empty_grasp"
        if candidate is None:
            self._stall_since_s = None
        elif (self._stall_since_s is None
              or candidate != self._stall_result
              or abs(fb.position_rad - self._stall_position_rad) > cfg.stall_position_tolerance_rad):
            self._stall_since_s = fb.sampled_at_s
            self._stall_position_rad = fb.position_rad
            self._stall_result = candidate
        elif (fb.sampled_at_s - self._stall_since_s >= cfg.stall_confirm_s
                and fb.sampled_at_s - self._stage_started_s >= cfg.min_close_time_s):
            if candidate == "empty_grasp":
                self.state = "empty_grasp"
                self.command = None
            else:
                self.state = 'preloading' if cfg.hold_torque_nm<cfg.brake_torque_nm else "holding"
                if self.state == "holding":
                    self.contact_position_rad = self._stall_position_rad
                self.command = GripperCommand(max(0.0, fb.position_rad), cfg.position_kp, cfg.position_kd, cfg.hold_torque_nm)
                self._stall_since_s=None

    def _closing_torque_rose(self, torque_nm: float) -> bool:
        if self._torque_reference is None:
            samples = self._moving_torques_nm
            baseline = median(samples) if len(samples) >= 5 else self._open_torque_nm
            noise = median(abs(sample - baseline) for sample in samples) if len(samples) >= 5 else 0.0
            minimum_rise = max(
                self.settings.torque_rise_noise_factor * noise,
                self.settings.torque_rise_min_fraction * abs(self.settings.close_torque_nm),
            )
            self._torque_reference = baseline, minimum_rise
        baseline, minimum_rise = self._torque_reference
        return baseline - torque_nm >= minimum_rise

    def _set_opening(self, state: str, now_s: float) -> None:
        self.state = state
        self._stage_started_s = now_s
        self.command = GripperCommand(self._open_target_rad, self.settings.position_kp, self.settings.position_kd)

    def _check_release_separation(self) -> None:
        if self.release_separated:
            return
        feedback, settings = self.feedback, self.settings
        travelled = feedback.position_rad - self._release_start_rad
        if (travelled < settings.min_closing_travel_rad or feedback.velocity_rad_s < 0
                or abs(feedback.torque_nm) > abs(settings.brake_torque_nm)):
            self._release_clear_since_s = None
            return
        if self._release_clear_since_s is None:
            self._release_clear_since_s = feedback.sampled_at_s
        elif feedback.sampled_at_s - self._release_clear_since_s >= _RELEASE_SEPARATION_CONFIRM_S:
            self.release_separated = True

    def _fresh(self, now_s: float) -> bool:
        return self.feedback is not None and 0 <= now_s - self.feedback.sampled_at_s <= self.settings.feedback_max_age_s

    def _fault(self, cause: str) -> str:
        self.state, self.cause, self.command = "fault", cause, None
        return self.state


def rehearse_gripper(settings: GripperSettings, opening_m: float, object_width_m: float) -> dict:
    """Exercise the plan with simulated contact, empty closure and lost feedback."""
    outcomes = {}
    for scenario in ("object_contact", "empty", "feedback_loss"):
        cycle = GripperCycle(settings)
        cycle.start(opening_m, 0.0)
        opened_angle = cycle.command.position_rad
        opened_at = 0.30
        cycle.update(opened_at, GripperFeedback(opened_angle, 0.0, opened_at))
        close_allowed = cycle.request_close(opened_at)

        if scenario in {"object_contact", "empty"}:
            contact_at = opened_at + 0.10
            settled_at = max(contact_at + settings.stall_confirm_s, opened_at + settings.min_close_time_s) + 0.01
            period = min(0.02, settings.feedback_max_age_s / 2)
            intervals = math.ceil((settled_at - contact_at) / period)
            contact = settings.open_angle_rad * object_width_m / settings.max_opening_m if scenario == "object_contact" else 0.0
            torque = settings.close_torque_nm if scenario == "object_contact" else 0.0
            for step in range(intervals + 1):
                time_s = contact_at + step * (settled_at - contact_at) / intervals
                cycle.update(time_s, GripperFeedback(contact, 0.0, time_s, torque))
            close_result = cycle.state
            if cycle.state=='preloading':
                for step in range(1,math.ceil((settings.stall_confirm_s+.1)/period)+1):
                    preload_at=settled_at+step*period
                    cycle.update(preload_at,GripperFeedback(contact,0.,preload_at,settings.hold_torque_nm))
                settled_at=preload_at
                close_result=cycle.state
            release_allowed = cycle.request_release(settled_at)
            if release_allowed:
                reopened_at = settled_at + 0.30
                cycle.update(reopened_at, GripperFeedback(cycle.command.position_rad, 0.0, reopened_at))
        else:
            cycle.update(opened_at + settings.feedback_max_age_s + 0.01, None)
            close_result = cycle.state
            release_allowed = cycle.request_release(opened_at + settings.feedback_max_age_s + 0.01)
        outcomes[scenario] = {
            "close_command_accepted": close_allowed, "grasp_result": close_result,
            "lift_allowed": close_result == "holding", "release_command_accepted": release_allowed,
            "final_state": cycle.state, "cause": cycle.cause,
        }
    passed = (
        outcomes["object_contact"]["final_state"] == "released"
        and outcomes["empty"]["final_state"] == "empty_grasp"
        and outcomes["feedback_loss"]["cause"] == "stale_gripper_feedback"
    )
    return {"source": "simulated_gripper_feedback", "status": "passed" if passed else "rejected", "cases": outcomes}
