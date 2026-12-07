"""Single-owner MotorBridge adapter for the arm motors, separate from the gripper."""

from collections.abc import Callable
from pathlib import Path
import time

import numpy as np

from .can_lease import CanLease
from .gripper_cycle import GripperSettings
from .joint_feedback import JointRead, MECHANICAL_POSITION, MIT_RUN_MODE, RUN_MODE, load_six_axis_hardware
from .robstride_run_feedback import RobStrideRunFeedback, wait_for_reset
from .rs_gripper_drive import RsGripperDrive, load_rs_gripper_joint


HOME_TOLERANCE_RAD = 0.02


def verify_arm_zero(motors, *, settle_s: float = 0.0, pause=time.sleep, tolerance_rad=HOME_TOLERANCE_RAD) -> float:
    tolerance = np.broadcast_to(np.asarray(tolerance_rad, dtype=float), (len(motors),))
    if not np.isfinite(tolerance).all() or np.any(tolerance <= 0):
        raise ValueError("zero position tolerances must be finite and positive")
    first = [motor.robstride_get_param_f32(MECHANICAL_POSITION, timeout_ms=120) for motor in motors]
    if settle_s > 0:
        pause(settle_s)
    second = [motor.robstride_get_param_f32(MECHANICAL_POSITION, timeout_ms=120) for motor in motors]
    samples = np.array([first, second])
    error = float(np.max(np.abs(samples)))
    if not np.isfinite(samples).all() or np.any(np.abs(samples) > tolerance) or np.max(np.ptp(samples, axis=0)) > 0.003:
        raise RuntimeError(f"the six arm axes must be stationary at mechanical zero (max error {error:.5f} rad)")
    return error


class RsSixAxisDrive:
    """Read and send setpoints for six individually addressed arm motors.

    Connecting and inspecting only register handles and query feedback.
    The execution service must own the bus, update approved targets and call
    ``flush_hold`` on its control cycle. This class does not manage shutdown
    of a load-bearing, enabled arm.
    """

    def __init__(self, hardware_config: Path, joint_names: list[str], *, run_feedback_factory=RobStrideRunFeedback) -> None:
        self._hardware_config = hardware_config
        self.channel, self.joints = load_six_axis_hardware(hardware_config, joint_names)
        self.joint_names = tuple(joint_names)
        gains = np.asarray([[j["MIT"]["kp"], j["MIT"]["kd"]] for j in self.joints], dtype=float)
        if not np.isfinite(gains).all() or np.any(gains <= 0):
            raise ValueError("arm MIT gains must be finite and positive")
        self._gains = gains
        self._lease = CanLease(self.channel)
        self._controller = None
        self._gripper: RsGripperDrive | None = None
        self._motors = ()
        self._positions = np.zeros(6)
        self._positions_sampled_at = np.full(6, -np.inf)
        self._next_sample_axis = 0
        self._may_be_enabled = 0
        self._release_requested = False
        self._hold: tuple[np.ndarray, np.ndarray] | None = None
        self._latest_feedback: JointRead | None = None
        self._run_feedback_factory = run_feedback_factory
        self._run_feedback = None
        self._run_verified = False
        self._run_requested_at = 0.0
        self.fault: str | None = None
        self.operating_limits = None

    def open(self, controller_factory=None) -> None:
        if self._controller is not None:
            raise RuntimeError("CAN driver is already open")
        if controller_factory is None:
            from motorbridge import Controller

            controller_factory = Controller
        self._lease.acquire()
        controller = None
        try:
            controller = controller_factory(self.channel)
            self._motors = tuple(
                controller.add_robstride_motor(j["motor_id"], j["feedback_id"], j["model"])
                for j in self.joints
            )
        except Exception:
            try:
                if controller is not None:
                    controller.close()
            finally:
                self._lease.release()
            raise
        self._controller = controller

    def close_read_only(self) -> None:
        if self._may_be_enabled:
            raise RuntimeError("cannot close a drive that may be holding the arm")
        self._require_gripper_reset()
        if self._controller is not None:
            try:
                self._controller.close()  # Controller.shutdown() can send disable commands.
            finally:
                self._controller = None
                self._gripper = None
                self._motors = ()
                self._positions_sampled_at.fill(-np.inf)
                self._next_sample_axis = 0
                self._latest_feedback = None
                self._release_requested = False
                if self._run_feedback is not None:
                    self._run_feedback.close()
                    self._run_feedback = None
                self._lease.release()

    @property
    def may_be_enabled(self) -> bool:
        return self._may_be_enabled > 0

    @property
    def held_position(self) -> np.ndarray | None:
        return None if self._hold is None else self._hold[0].copy()

    def release_at_home(self, max_feedback_age_s: float) -> None:
        """Disable only after reaching zero and retain CAN until all drives confirm Reset."""
        self._require_open()
        self._require_gripper_reset()
        if not self._release_requested:
            sample = self._latest_feedback
            if (self.fault or not self._run_verified or self._hold is None or np.any(self._hold[0]) or sample is None
                    or not 0 <= time.monotonic() - sample.start_s <= max_feedback_age_s
                    or np.max(np.abs(sample.q_rad)) > HOME_TOLERANCE_RAD):
                raise RuntimeError("release requires fresh feedback confirming mechanical zero")
            self._release_requested = True
            self._run_verified = False

        self._run_feedback.read()
        requested_at = time.monotonic()
        indices = range(self._may_be_enabled - 1, -1, -1)
        addresses = [(self.joints[i]["motor_id"], self.joints[i]["feedback_id"]) for i in indices]
        transport_errors = []
        for index in indices:
            try:
                self._motors[index].disable()
            except (OSError, RuntimeError) as exc:
                transport_errors.append(f"{self.joint_names[index]}: {exc}")
        try:
            wait_for_reset(self._run_feedback, addresses, requested_at, 0.25)
        except RuntimeError as exc:
            detail = ", ".join(transport_errors)
            raise RuntimeError(f"{exc} ({detail})" if detail else str(exc)) from exc
        self._may_be_enabled = 0
        self._lease.mark_motion_closed()
        self._hold = None
        self.close_read_only()

    def attach_gripper(self, settings: GripperSettings) -> RsGripperDrive:
        """Register the gripper under the arm's existing CAN owner, initially read-only."""
        self._require_open()
        if self._gripper is not None:
            raise RuntimeError("the CAN owner already has a gripper adapter")
        joint = load_rs_gripper_joint(self._hardware_config, {joint["motor_id"] for joint in self.joints})
        self._gripper = RsGripperDrive(
            self._controller, self.channel, joint, settings,
            allow_enable=lambda: self._may_be_enabled == 6 and self._run_verified and not self.fault,
            feedback_factory=self._run_feedback_factory,
        )
        return self._gripper

    def _require_gripper_reset(self) -> None:
        if self._gripper is not None and self._gripper.may_be_enabled:
            raise RuntimeError("gripper Reset must be confirmed before releasing the CAN owner")

    def _require_open(self) -> None:
        if self._controller is None:
            raise RuntimeError("CAN driver is not open")

    def read_positions(self) -> JointRead:
        self._require_open()
        start = time.monotonic()
        measured = _finite_vector([
            motor.robstride_get_param_f32(MECHANICAL_POSITION, timeout_ms=120) for motor in self._motors
        ])
        if self.operating_limits is not None:
            self.operating_limits.check(measured)
        return JointRead(start, time.monotonic(), measured)

    def read_modes(self) -> tuple[int, ...]:
        self._require_open()
        return tuple(motor.robstride_get_param_i8(RUN_MODE, timeout_ms=120) for motor in self._motors)

    def poll_positions(self) -> JointRead | None:
        """Read one motor and return the latest six positions once each is known.

        Keep refreshing the snapshot as each response arrives. ``start_s``
        remains the oldest request time among the six positions.
        """
        self._require_open()
        if self._release_requested:
            return None
        axis = self._next_sample_axis
        started_at = time.monotonic()
        try:
            angle = self._motors[axis].robstride_get_param_f32(MECHANICAL_POSITION, timeout_ms=120)
            if not np.isfinite(angle):
                raise ValueError("non-finite joint feedback")
            if self.operating_limits is not None:
                probe = self._positions.copy()
                probe[axis] = angle
                self.operating_limits.check(probe)
        except Exception:
            self._positions_sampled_at.fill(-np.inf)
            self._next_sample_axis = 0
            self._latest_feedback = None
            raise
        self._positions[axis] = angle
        self._positions_sampled_at[axis] = started_at
        self._next_sample_axis = (axis + 1) % len(self._motors)
        oldest = float(np.min(self._positions_sampled_at))
        if not np.isfinite(oldest):
            return None
        sample = JointRead(oldest, time.monotonic(), self._positions.copy())
        self._latest_feedback = sample
        if self._run_feedback is not None and not self._run_verified:
            return None
        return sample

    def begin_hold(
        self, expected_q: np.ndarray, gravity_at: Callable[[np.ndarray], np.ndarray],
        *, stop_requested: Callable[[], bool] = lambda: False, recover_interrupted_home: bool = False,
    ) -> JointRead:
        """Explicitly enable only the six arm motors at a newly measured pose."""
        self._require_open()
        if self._may_be_enabled or self.fault:
            raise RuntimeError("use the existing hold session")
        if any(mode != MIT_RUN_MODE for mode in self.read_modes()):
            raise RuntimeError("all six arm motors must already be in MIT control mode")
        expected_q = _finite_vector(expected_q)
        measured = self.read_positions()
        if np.max(np.abs(measured.q_rad - expected_q)) > 0.01:
            raise RuntimeError("joint position changed since path preparation")
        torque = _finite_vector(gravity_at(measured.q_rad.copy()))
        if time.monotonic() - measured.start_s > 0.15:
            raise RuntimeError("joint read too old to take over the arm")
        self._hold = measured.q_rad.copy(), torque
        if stop_requested():
            raise RuntimeError("stop requested before hold takeover")
        self._run_feedback = self._run_feedback_factory(
            self.channel, [(j["motor_id"], j["feedback_id"]) for j in self.joints],
        )
        created_marker = self._lease.mark_motion_active(recover_interrupted_home=recover_interrupted_home)
        self._run_requested_at = time.monotonic()

        for index, motor in enumerate(self._motors):
            if stop_requested():
                if not self._may_be_enabled and created_marker:
                    self._lease.mark_motion_closed()
                self.fault = "stop requested during hold takeover"
                raise RuntimeError(self.fault)
            try:
                # An enable that times out can have reached the motor.
                self._may_be_enabled = index + 1
                motor.enable()
                self._send_one(index, *self._hold)
            except Exception as exc:
                self.fault = f"hold takeover failed on {self.joint_names[index]}: {exc}"
                raise RuntimeError(self.fault) from exc
        return measured

    def set_hold_target(self, q_rad: np.ndarray, gravity_nm: np.ndarray) -> None:
        """Buffer a target already checked by the motion supervisor."""
        if self._release_requested or self.fault or self._may_be_enabled != 6 or not self._run_verified:
            raise RuntimeError("target update requires a healthy six-axis hold session")
        q_rad = _finite_vector(q_rad)
        if self.operating_limits is not None:
            self.operating_limits.check(q_rad, planned=True)
        self._hold = q_rad, _finite_vector(gravity_nm)

    def flush_hold(self) -> None:
        """Refresh the current hold without changing its target or torque mode."""
        if self._release_requested:
            return
        if self._hold is None or not self._may_be_enabled:
            raise RuntimeError("no current hold")
        hold = self._hold
        errors = []
        for index in range(self._may_be_enabled):
            try:
                self._send_one(index, *hold)
            except Exception as exc:
                errors.append(f"{self.joint_names[index]}: {exc}")
        if errors:
            self.fault = "hold send failure: " + "; ".join(errors)
            raise RuntimeError(self.fault)
        try:
            self._run_verified = self._run_feedback.check(self._run_requested_at, self._may_be_enabled)
        except Exception as exc:
            self._run_verified = False
            self.fault = f"hold feedback failure: {exc}"
            raise RuntimeError(self.fault) from exc

    def _send_one(self, index: int, q_rad: np.ndarray, torque_nm: np.ndarray) -> None:
        kp, kd = map(float, self._gains[index])
        self._motors[index].send_mit(float(q_rad[index]), 0.0, kp, kd, float(torque_nm[index]))


def _finite_vector(values) -> np.ndarray:
    q = np.array(values, dtype=float, copy=True)
    if q.shape != (6,) or not np.isfinite(q).all():
        raise ValueError("expected six finite arm values")
    return q
