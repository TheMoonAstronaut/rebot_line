"""RS00 gripper on a caller-owned MotorBridge controller and CAN lease."""

import math
from pathlib import Path
import struct
import time

import yaml

from .gripper_cycle import GripperCommand, GripperFeedback, GripperSettings
from .joint_feedback import MECHANICAL_POSITION, MIT_RUN_MODE, RUN_MODE
from .robstride_run_feedback import RobStrideRunFeedback, RobStrideState


def load_rs_gripper_joint(path: Path, arm_motor_ids: set[int]) -> dict:
    with path.open(encoding="utf-8") as file:
        hardware = yaml.safe_load(file)
    names = hardware["groups"].get("gripper", {}).get("joints", [])
    grippers = [joint for joint in hardware["joints"] if joint["name"] in names]
    if len(names) != 1 or len(grippers) != 1:
        raise ValueError("exactly one separately addressed RS gripper is required")
    gripper = grippers[0]
    if gripper["motor_id"] in arm_motor_ids or gripper["vendor"] != "robstride" or gripper["model"] != "rs-00":
        raise ValueError("this drive requires a separately addressed RobStride RS00 gripper")
    return gripper


def decode_rs00_feedback(state: RobStrideState) -> tuple[GripperFeedback, float]:
    """RobStride RS00 manual, private CAN communication type 2."""
    angle, speed, torque, temperature = struct.unpack(">4H", state.data)
    pos = (2 * angle / 65535 - 1) * 4 * math.pi
    velocity = (2 * speed / 65535 - 1) * 33.0
    torque_nm = (2 * torque / 65535 - 1) * 14.0
    return GripperFeedback(pos, velocity, state.received_at_s, torque_nm), temperature / 10


class RsGripperDrive:
    def __init__(
        self, controller, channel: str, joint: dict, settings: GripperSettings, *, allow_enable,
        feedback_factory=RobStrideRunFeedback, now=time.monotonic,
    ) -> None:
        self.address = joint["motor_id"], joint["feedback_id"]
        self.channel = channel
        self.settings = settings
        self._motor = controller.add_robstride_motor(*self.address, joint["model"])
        self._allow_enable = allow_enable
        self._feedback_factory = feedback_factory
        self._now = now
        self._watcher = None
        self._inspected = False
        self._enabled_at: float | None = None
        self._disable_requested_at: float | None = None
        self._sample: GripperFeedback | None = None

    @property
    def may_be_enabled(self) -> bool:
        return self._enabled_at is not None

    def inspect(self) -> float:
        if self.may_be_enabled:
            raise RuntimeError("inspect the gripper before enabling it")
        position = self._motor.robstride_get_param_f32(MECHANICAL_POSITION, timeout_ms=120)
        self._check_position(position)
        if self._motor.robstride_get_param_i8(RUN_MODE, timeout_ms=120) != MIT_RUN_MODE:
            raise RuntimeError("the gripper must already be configured for MIT control")
        self._inspected = True
        return position

    def begin_enable(self) -> None:
        if not self._inspected or self.may_be_enabled or not self._allow_enable():
            raise RuntimeError("gripper enable requires inspection and an authorized CAN owner")
        self._watcher = self._feedback_factory(self.channel, [self.address])
        self._enabled_at = self._now()
        self._motor.enable()

    def poll_feedback(self) -> tuple[GripperFeedback, float] | None:
        if self._enabled_at is None or self._disable_requested_at is not None:
            raise RuntimeError("gripper drive is not in an active control session")
        self._sample = None
        if not self._watcher.check(self._enabled_at, 1):
            if self._now() - self._enabled_at > self.settings.feedback_max_age_s:
                raise RuntimeError("no fresh gripper Run feedback")
            return None
        feedback, temperature = decode_rs00_feedback(self._watcher.latest(self.address))
        self._check_position(feedback.position_rad)
        self._sample = feedback
        return feedback, temperature

    def send(self, command: GripperCommand) -> None:
        feedback = self._sample
        cfg = self.settings
        if (not self.may_be_enabled or self._disable_requested_at is not None or feedback is None
                or not 0 <= self._now() - feedback.sampled_at_s <= cfg.feedback_max_age_s):
            raise RuntimeError("gripper command requires fresh Run feedback")
        target = command.position_rad
        if (not all(math.isfinite(value) for value in vars(command).values()) or not 0 <= target <= cfg.open_angle_rad
                or not 0 <= command.kp <= cfg.position_kp or not 0 <= command.kd <= max(cfg.position_kd, cfg.close_kd)
                or not cfg.close_torque_nm <= command.torque_nm <= 0):
            raise ValueError("gripper command is outside the configured limits")
        if command.kp > 0:
            # Bound the positional effort while the jaws move toward the target.
            error_limit = abs(cfg.close_torque_nm) / command.kp
            target = max(feedback.position_rad - error_limit, min(target, feedback.position_rad + error_limit))
        self._motor.send_mit(target, 0.0, command.kp, command.kd, command.torque_nm)

    def begin_disable(self) -> None:
        if self.may_be_enabled:
            self._sample = None
            self._disable_requested_at = self._now()
            self._motor.disable()

    def poll_reset(self) -> bool:
        if not self.may_be_enabled:
            return True
        if self._disable_requested_at is None:
            raise RuntimeError("request gripper disable before checking for Reset")
        self._watcher.read()
        state = self._watcher.latest(self.address)
        if state is not None and state.received_at_s >= self._disable_requested_at and state.mode == 0:
            self._enabled_at = self._disable_requested_at = None
            self._watcher.close()
            self._watcher = None
            return True
        if self._now() - self._disable_requested_at > self.settings.feedback_max_age_s:
            raise RuntimeError(f"fresh Reset feedback not confirmed for motor {self.address[0]}")
        return False

    def _check_position(self, position_rad: float) -> None:
        tolerance = self.settings.arrival_error_rad
        if not math.isfinite(position_rad) or not -tolerance <= position_rad <= self.settings.open_angle_rad + tolerance:
            raise RuntimeError("gripper position is outside its calibrated opening range")
