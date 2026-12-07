"""Coordinate arm waypoints and gripper feedback for a supervised pick and release."""

from collections.abc import Callable, Mapping
from dataclasses import dataclass, replace
import math

import numpy as np

from ...gripper_cycle import GripperCommand, GripperCycle, GripperFeedback
from ...line_docking.transport import PLACEMENT_STAGES
from ...ready_motion import JointFeedback, JointPath, ReadyLimits, ReadyMove
from ...rs_drive import HOME_TOLERANCE_RAD


EMPTY_RETURN_STAGES = ("empty_back_to_pregrasp", "empty_back_to_ready", "empty_return_to_mechanical_zero")
EMPTY_PICKUP_LOWER = "empty_pickup_lower_to_grasp"
TRANSPORT_PREGRASP_TOLERANCE_RAD = 0.025


@dataclass(frozen=True)
class LiftLeg:
    path: JointPath
    guard: object


class LiftSequence:
    """Advance one stage at a time using feedback on a shared monotonic clock.

    The caller owns the torque lifecycle. A fault keeps the arm target and
    any verified grasp held, and never authorizes opening or unloading.
    """

    def __init__(
        self, legs: Mapping[str, LiftLeg], gripper: GripperCycle, opening_m: float,
        publish_arm: Callable[[np.ndarray], None], limits: ReadyLimits = ReadyLimits(), *,
        verify_pickup=False, wait_for_transport=False,
    ) -> None:
        self.legs = legs
        self.gripper = gripper
        self.publish_arm = publish_arm
        self.limits = limits
        self.state = "checking_start"
        self.cause: str | None = None
        self._motion: ReadyMove | None = None
        self._guard = None
        self._grasp_hold: GripperCommand | None = None
        self._open_angle: float | None = None
        self._support_confirmed = False
        self._opening_m = opening_m
        self._placing = "transfer" in legs
        self._verify_pickup = verify_pickup
        self._wait_for_transport = wait_for_transport
        self._pickup_confirmed = False
        self.empty_pickup = False
        if verify_pickup and (not self._placing or EMPTY_PICKUP_LOWER not in legs
                              or any(name not in legs for name in EMPTY_RETURN_STAGES)):
            raise ValueError('pickup verification requires the checked empty rollback paths')
        if wait_for_transport and not self._placing:
            raise ValueError("transport hold requires a placement sequence")

    @property
    def gripper_command(self) -> GripperCommand | None:
        return self._grasp_hold if self.state == "fault" else self.gripper.command

    def confirm_support(self) -> bool:
        if self.state != "await_support":
            return False
        self._support_confirmed = True
        return True

    def confirm_release(self) -> bool:
        if self.state != "await_release":
            return False
        self._support_confirmed = True
        return True

    def confirm_pickup(self) -> bool:
        if self.state != 'await_pickup_check':
            return False
        self._pickup_confirmed = True
        return True

    def confirm_empty_pickup(self, now_s) -> bool:
        if self.state != 'await_pickup_check' or self._pickup_confirmed:
            return False
        if not self.gripper.request_release(now_s):
            return False
        self.empty_pickup = True
        self._grasp_hold = None
        self.state = 'empty_pickup_releasing'
        return True

    def confirm_empty_reset(self) -> None:
        if self.state == "await_empty_reset":
            self._move(EMPTY_RETURN_STAGES[0])
        elif self.state == 'await_empty_pickup_reset':
            self.state, self.cause = 'complete','empty_grasp'

    def resume_after_transport(self, legs: Mapping[str, LiftLeg]) -> bool:
        if self.state != "await_transport" or set(legs) != set(PLACEMENT_STAGES):
            return False
        previous = self.legs["transfer"].path.points[-1]
        for name in PLACEMENT_STAGES:
            if not np.array_equal(legs[name].path.points[0], previous):
                return False
            previous = legs[name].path.points[-1]
        if np.any(previous):
            return False
        self.legs = {**self.legs, **legs}
        self._move("lower")
        return self.state == "lower"

    def tick(self, now_s: float, arm: JointFeedback | None, jaw: GripperFeedback | None) -> str:
        if self.state in {"complete", "fault"}:
            return self.state
        if self.state == "checking_start":
            q = None if arm is None else np.asarray(arm.q_rad, dtype=float)
            if (arm is None or not math.isfinite(arm.t_s) or not 0 <= now_s - arm.t_s <= self.limits.feedback_max_age_s
                    or q.shape != (6,) or not np.isfinite(q).all()):
                return self.stop("initial_arm_feedback_unavailable")
            if np.max(np.abs(q - self.legs["pregrasp"].path.points[0])) > self.limits.start_tolerance_rad:
                return self.stop("start_pose_changed")
            self.gripper.start(self._opening_m, now_s)
            self.state = "opening"
            return self.state
        jaw_state = self.gripper.update(now_s, jaw)
        if jaw_state == "fault" or (jaw_state == "empty_grasp" and EMPTY_RETURN_STAGES[0] not in self.legs):
            return self.stop(self.gripper.cause or jaw_state)
        if self.state in {"pregrasp", "grasp"} and abs(
            self.gripper.feedback.position_rad - self._open_angle
        ) > self.gripper.settings.arrival_error_rad:
            return self.stop("gripper_opening_changed")
        if self.state in {"lift", "transfer", "await_transport", "lower", "await_support", "await_release", "await_pickup_check"} and abs(
            self.gripper.feedback.position_rad - self._grasp_hold.position_rad
        ) > self.gripper.settings.arrival_error_rad:
            return self.stop("grasp_position_changed")

        arm_state = self._motion.tick(now_s, arm) if self._motion is not None else "idle"
        if arm_state in {"fault", "stopped"}:
            return self.stop(self._motion.reason or arm_state)
        if self.state == "opening" and jaw_state == "open":
            self._open_angle = self.gripper.feedback.position_rad
            self._move("pregrasp")
        elif self.state == "pregrasp" and arm_state == "holding":
            self._move("grasp")
        elif self.state == "grasp" and arm_state == "holding":
            if not self.gripper.request_close(now_s):
                return self.stop("close_rejected")
            self.state = "closing"
        elif self.state == "closing" and jaw_state == "holding":
            self._grasp_hold = self.gripper.command
            self._move("lift")
        elif self.state == 'closing' and jaw_state == 'preloading':
            self._grasp_hold=self.gripper.command
        elif self.state == "closing" and jaw_state == "empty_grasp":
            self.state = "await_empty_reset"
        elif self.state == "lift" and arm_state == "holding":
            if self._verify_pickup:
                self.state = 'await_pickup_check'
            else:
                self._move("transfer" if self._placing else "lower")
        elif self.state == 'await_pickup_check' and arm_state == 'holding' and self._pickup_confirmed:
            self._move('transfer')
        elif self.state == 'empty_pickup_releasing' and jaw_state == 'released':
            self._move(EMPTY_PICKUP_LOWER)
        elif self.state == EMPTY_PICKUP_LOWER and arm_state == 'holding':
            self._move(EMPTY_RETURN_STAGES[0])
        elif self.state == "transfer" and arm_state == "holding":
            if self._wait_for_transport:
                self.state = "await_transport"
            else:
                self._move("lower")
        elif self.state == "lower" and arm_state == "holding":
            self.state = "await_release" if self._placing else "await_support"
        elif self.state in {"await_support", "await_release"} and self._support_confirmed:
            if not self.gripper.request_release(now_s):
                return self.stop("release_rejected")
            self._grasp_hold = None
            self.state = "releasing"
        elif self.state == "releasing" and jaw_state == "released":
            self._grasp_hold = None
            self._move("retreat")
        elif self.state == "retreat" and arm_state == "holding":
            self._move("return_to_mechanical_zero")
        elif self.state == "return_to_mechanical_zero" and arm_state == "holding":
            self._guard.end_motion()
            self.state = "complete"
        elif self.state in EMPTY_RETURN_STAGES and arm_state == "holding":
            next_stage = EMPTY_RETURN_STAGES.index(self.state) + 1
            if next_stage == len(EMPTY_RETURN_STAGES):
                self._guard.end_motion()
                self.state, self.cause = (('await_empty_pickup_reset','empty_grasp')
                                         if self.empty_pickup else ('complete','empty_grasp'))
            else:
                self._move(EMPTY_RETURN_STAGES[next_stage])
        return self.state

    def stop(self, cause: str = "stop_requested") -> str:
        if self.state in {"complete", "fault"}:
            return self.state
        if self._motion is not None:
            self._motion.stop()
        if self._guard is not None:
            self._guard.end_motion()
        self.state, self.cause = "fault", cause
        return self.state

    def _move(self, name: str) -> None:
        if self._guard is not None:
            self._guard.end_motion()
        leg = self.legs[name]
        self._guard = leg.guard
        try:
            self._guard.heartbeat()
            self._guard.begin_motion()
        except RuntimeError as exc:
            self.stop(str(exc))
            return
        limits = self.limits
        if name.endswith("return_to_mechanical_zero"):
            limits = replace(limits, arrival_tolerance_rad=HOME_TOLERANCE_RAD)
        elif self._wait_for_transport and name in {"pregrasp", "grasp"}:
            # The open-jaw approach settles above the object. Match the start
            # tolerance on the next leg while keeping its contact arrival precise.
            if name == "pregrasp":
                limits = replace(limits, arrival_tolerance_rad=TRANSPORT_PREGRASP_TOLERANCE_RAD)
            else:
                limits = replace(limits, start_tolerance_rad=TRANSPORT_PREGRASP_TOLERANCE_RAD)
        self._motion = ReadyMove(leg.path, self._guard.approve, self.publish_arm, limits)
        self.state = name
