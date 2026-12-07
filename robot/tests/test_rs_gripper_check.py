import math
from pathlib import Path
import struct

import pytest

from rebot_line_robot.can_lease import CanLease
from rebot_line_robot.commissioning.reconcile_parked_arm import reconcile_parked_arm
from rebot_line_robot.robstride_run_feedback import RobStrideState
from rebot_line_robot.commissioning.rs_gripper_check import check_gripper


ROOT = Path(__file__).resolve().parents[1] / "configs"


class TestBus:
    __test__ = False

    t = 0.0

    def __init__(self):
        self.writes = []
        self.gripper_mode = 0
        self.gripper_pos = 0.0
        self.gripper_torque = 0.0
        self.arm_pos = 0.0
        self.base_angle = None
        self.confirm_reset = True
        self.disabled_ids = set()
        self.missing_reset_id = None
        self.contact_position = 0.0
        self.torques = []

    def add_robstride_motor(self, motor_id, _feedback_id, _model):
        return TestMotor(self, motor_id)

    def close(self):
        pass

    def pause(self, interval):
        self.t += interval

    def check(self, *_):
        return self.gripper_mode == 2

    def read(self):
        pass

    def latest(self, address):
        assert address[1] == 0xFD
        if address[0] in self.disabled_ids:
            if not self.confirm_reset or self.missing_reset_id == address[0]:
                return None
            return RobStrideState(self.t, 0, 0, b"\0" * 8)
        if address[0] != 7:
            return None
        angle = round((self.gripper_pos / (4 * math.pi) + 1) * 65535 / 2)
        torque = round((self.gripper_torque / 14 + 1) * 65535 / 2)
        return RobStrideState(self.t, self.gripper_mode, 0, struct.pack(">4H", angle, 32768, torque, 251))


class TestMotor:
    __test__ = False

    def __init__(self, bus, motor_id):
        self.bus, self.id = bus, motor_id

    def robstride_get_param_f32(self, _register, timeout_ms):
        if self.id == 1 and self.bus.base_angle is not None:
            return self.bus.base_angle
        return self.bus.gripper_pos if self.id == 7 else self.bus.arm_pos

    def robstride_get_param_i8(self, _register, timeout_ms):
        return 0

    def enable(self):
        self.bus.writes.append((self.id, "enable"))
        self.bus.gripper_mode = 2

    def disable(self):
        self.bus.writes.append((self.id, "disable"))
        self.bus.disabled_ids.add(self.id)
        if self.bus.confirm_reset:
            self.bus.gripper_mode = 0

    def send_mit(self, position, _velocity, kp, _kd, torque):
        self.bus.writes.append((self.id, "mit"))
        self.bus.torques.append(torque)
        self.bus.gripper_torque = torque if self.bus.contact_position else 0.0
        self.bus.gripper_pos = position if kp else self.bus.contact_position
        if not kp:
            assert torque < 0


def run_check(bus, live, expect="empty"):
    return check_gripper(
        ROOT / "arm_rs.yaml", ROOT / "skills/wrist_pick_and_place.yaml", 0.0473,
        live=live, expect=expect, stop_requested=lambda: False, controller_factory=lambda _: bus,
        feedback_factory=lambda *_: bus, now=lambda: bus.t, pause=bus.pause,
    )


def test_empty_gripper_check_only_commands_the_gripper_and_verifies_reset(monkeypatch, tmp_path):
    monkeypatch.setattr("rebot_line_robot.can_lease.LOCK_DIRECTORY", tmp_path)
    bus = TestBus()
    assert run_check(bus, False)["status"] == "preflight_passed"
    assert bus.writes == []
    report = run_check(bus, True)
    assert report["status"] == "empty_gripper_check_passed"
    assert report["gripper_reset_confirmed"]
    assert report["peak_gripper_temperature_c"] == 25.1
    assert {motor_id for motor_id, _ in bus.writes} == {7}
    assert bus.writes[0] == (7, "enable") and bus.writes[-1] == (7, "disable")
    assert next(tmp_path.glob("*.lock")).read_bytes() == b""


def test_gripper_check_requires_arm_zero_and_preserves_an_unconfirmed_shutdown(monkeypatch, tmp_path):
    monkeypatch.setattr("rebot_line_robot.can_lease.LOCK_DIRECTORY", tmp_path)
    bus = TestBus()
    bus.arm_pos = 0.021
    with pytest.raises(RuntimeError, match="stationary at mechanical zero"):
        run_check(bus, True)
    assert not bus.writes
    bus.arm_pos = 0.0
    bus.confirm_reset = False
    with pytest.raises(RuntimeError, match="not confirmed"):
        run_check(bus, True)
    assert next(tmp_path.glob("*.lock")).read_bytes() == b"needs-home\n"


def test_only_the_parked_base_yaw_has_the_gripper_check_tolerance(monkeypatch, tmp_path):
    monkeypatch.setattr("rebot_line_robot.can_lease.LOCK_DIRECTORY", tmp_path)
    bus = TestBus()
    bus.base_angle = -0.02067
    assert run_check(bus, False)["status"] == "preflight_passed"
    bus.arm_pos = 0.021
    with pytest.raises(RuntimeError, match="stationary at mechanical zero"):
        run_check(bus, True)
    assert bus.writes == []


def test_loaded_check_holds_then_reopens_only_the_gripper(monkeypatch, tmp_path):
    monkeypatch.setattr("rebot_line_robot.can_lease.LOCK_DIRECTORY", tmp_path)
    bus = TestBus()
    bus.contact_position = 2.0
    report = run_check(bus, True, "contact")
    assert report["status"] == "loaded_gripper_check_passed"
    assert report["contact_angle_rad"] == pytest.approx(2.0, abs=0.001)
    assert report["contact_torque_nm"] == pytest.approx(-1.5, abs=0.001)
    assert report["verified_hold_s"] >= 0.25
    assert report["release_open_confirmed"] and report["gripper_reset_confirmed"]
    assert report["final_gripper_position_rad"] == pytest.approx(4.9, abs=0.001)
    assert -0.30 in bus.torques
    assert {motor_id for motor_id, _ in bus.writes} == {7}


def test_loaded_check_rejects_empty_closure_and_disables_the_gripper(monkeypatch, tmp_path):
    monkeypatch.setattr("rebot_line_robot.can_lease.LOCK_DIRECTORY", tmp_path)
    bus = TestBus()
    report = run_check(bus, True, "contact")
    assert report["status"] == "gripper_check_failed"
    assert report["cause"] == "no_contact_before_closed_position"
    assert report["grasp_feedback"] == "empty_grasp"
    assert "verified_hold_s" not in report
    assert report["gripper_reset_confirmed"]
    assert bus.torques[-1] == -0.30  # Reduced torque while confirming closure.


def test_open_only_observation_never_commands_closure(monkeypatch, tmp_path):
    monkeypatch.setattr("rebot_line_robot.can_lease.LOCK_DIRECTORY", tmp_path)
    bus = TestBus()
    report = run_check(bus, True, "open")
    assert report["status"] == "motor_open_check_passed"
    assert report["open_observed_until_s"] - report["open_confirmed_at_s"] >= 0.45
    assert report["gripper_reset_confirmed"]
    assert bus.torques and set(bus.torques) == {0.0}
    assert {motor_id for motor_id, _ in bus.writes} == {7}


def test_interrupted_home_can_be_confirmed_while_parked_without_enabling_any_motor(monkeypatch, tmp_path):
    monkeypatch.setattr("rebot_line_robot.can_lease.LOCK_DIRECTORY", tmp_path)
    lease = CanLease("can0")
    lease.acquire()
    lease.mark_motion_active()
    lease.release()
    bus = TestBus()

    def reconcile(confirm_stopped):
        return reconcile_parked_arm(
            ROOT / "arm_rs.yaml", confirm_stopped=confirm_stopped, controller_factory=lambda *_: bus,
            feedback_factory=lambda *_: bus, now=lambda: bus.t, pause=bus.pause,
        )

    assert reconcile(False)["pending_home"]
    assert not bus.writes
    bus.missing_reset_id = 6
    with pytest.raises(RuntimeError, match=r"motor IDs \[6\]"):
        reconcile(True)
    assert lease.path.read_bytes() == b"needs-home\n"

    bus.missing_reset_id = None
    result = reconcile(True)
    assert result["confirmed_reset_motor_ids"] == list(range(1, 8))
    assert lease.path.read_bytes() == b""
    assert {event for _, event in bus.writes} == {"disable"}
