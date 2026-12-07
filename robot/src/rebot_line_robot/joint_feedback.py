"""Read six RobStride position registers around one stationary camera observation."""

from dataclasses import dataclass
from pathlib import Path
import socket
import struct
import time

import numpy as np
import yaml

from .can_lease import CanLease, CanLeaseBusy


CAN_FRAME = struct.Struct("=IB3x8s")
MECHANICAL_POSITION = 0x7019
RUN_MODE = 0x7005
MIT_RUN_MODE = 0  # RobStride register encoding, not MotorBridge's Mode enum.
MECH_POSITION_REPLY = b"\x19\x70\x00\x00"
STATIC_HOST_BRACKET = "static_bracket_at_host_receipt"


@dataclass(frozen=True)
class JointRead:
    start_s: float
    end_s: float
    q_rad: np.ndarray


def load_six_axis_hardware(hardware_config: Path, joint_names: list[str]) -> tuple[str, list[dict]]:
    with hardware_config.open(encoding="utf-8") as file:
        config = yaml.safe_load(file)
    if config["groups"]["arm"]["joints"] != joint_names or len(set(joint_names)) != 6 or len(joint_names) != 6:
        raise ValueError("arm profile must match the SDK's six configured arm joints")
    by_name = {entry["name"]: entry for entry in config["joints"]}
    joints = [by_name[name] for name in joint_names]
    if any(joint["vendor"] != "robstride" for joint in joints):
        raise ValueError("the six-axis driver requires RobStride joints")
    ids = {joint["motor_id"] for joint in joints}
    gripper_names = config["groups"].get("gripper", {}).get("joints", [])
    gripper_ids = {by_name[name]["motor_id"] for name in gripper_names}
    if len(ids) != 6 or ids & gripper_ids:
        raise ValueError("arm motor IDs must be unique and separate from the gripper")
    return config["channel"], joints


def static_pose(
    before: JointRead, after: JointRead, frame_t_s: float,
    max_distance_s: float, max_change_rad: float,
) -> tuple[np.ndarray | None, str, dict]:
    """Use bracketing samples only for a stationary estimate at host receipt time."""
    diagnostics = {
        "method": STATIC_HOST_BRACKET,
        "before_sample_distance_s": frame_t_s - before.start_s,
        "after_sample_distance_s": after.end_s - frame_t_s,
        "max_joint_change_rad": float(np.max(np.abs(after.q_rad - before.q_rad))),
    }
    if not before.start_s <= before.end_s <= frame_t_s <= after.start_s <= after.end_s:
        return None, "pose_does_not_bracket_frame", diagnostics
    if max(diagnostics["before_sample_distance_s"], diagnostics["after_sample_distance_s"]) > max_distance_s:
        return None, "pose_samples_too_far_from_frame", diagnostics
    if diagnostics["max_joint_change_rad"] > max_change_rad:
        return None, "arm_not_stationary", diagnostics
    return (before.q_rad + after.q_rad) / 2, "static_pose_available", diagnostics


class JointReadWindow:
    """Sample mechPos before and after capture without competing with a bus owner."""

    def __init__(self, hardware_config: Path, joint_names: list[str]) -> None:
        self.channel, self.joints = load_six_axis_hardware(hardware_config, joint_names)
        self.before: JointRead | None = None
        self.after: JointRead | None = None
        self.error: str | None = None
        self._controller = None
        self._listener: socket.socket | None = None
        self._reply_ids = [0x91000000 | joint["motor_id"] << 8 | joint["feedback_id"] for joint in self.joints]
        self.source = "direct_can"
        self._lease = CanLease(self.channel)

    def __enter__(self):
        try:
            self._lease.acquire()
        except CanLeaseBusy:
            try:
                self.source = "passive_can"
                self._listener = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
                filters = b"".join(struct.pack("=II", address, 0xDFFFFFFF) for address in self._reply_ids)
                self._listener.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
                self._listener.bind((self.channel,))
                self.before = self._read_passive()
            except Exception as exc:
                self.error = str(exc)
            return self
        except Exception as exc:
            self.error = str(exc)
            return self

        try:
            from motorbridge import Controller

            self._controller = Controller(self.channel)
            self._motors = [
                self._controller.add_robstride_motor(joint["motor_id"], joint["feedback_id"], joint["model"])
                for joint in self.joints
            ]
            self.before = self._read()
        except Exception as exc:
            self.error = str(exc)
        return self

    def _read(self) -> JointRead:
        start = time.monotonic()
        positions = np.array([motor.robstride_get_param_f32(MECHANICAL_POSITION, timeout_ms=120) for motor in self._motors])
        end = time.monotonic()
        if not np.isfinite(positions).all():
            raise RuntimeError("non-finite joint feedback")
        return JointRead(start, end, positions)

    def _read_passive(self) -> JointRead:
        # Drop any responses queued before this side of the camera capture.
        self._listener.setblocking(False)
        for _ in range(128):
            try:
                self._listener.recv(CAN_FRAME.size)
            except BlockingIOError:
                break
        else:
            raise RuntimeError("could not clear queued CAN feedback before observation")

        start = time.monotonic()
        positions: dict[int, float] = {}
        while len(positions) < len(self._reply_ids):
            remaining = 0.16 - (time.monotonic() - start)
            if remaining <= 0:
                raise TimeoutError("timed out receiving six passive mechanical position replies")
            self._listener.settimeout(remaining)
            address, length, data = CAN_FRAME.unpack(self._listener.recv(CAN_FRAME.size))
            if address in self._reply_ids and length == 8 and data.startswith(MECH_POSITION_REPLY):
                positions[address] = struct.unpack_from("<f", data, 4)[0]
        q = np.array([positions[address] for address in self._reply_ids])
        if not np.isfinite(q).all():
            raise RuntimeError("non-finite passive joint feedback")
        return JointRead(start, time.monotonic(), q)

    def __exit__(self, exc_type, exc, traceback) -> None:
        try:
            if exc_type is None and self.before is not None:
                self.after = self._read_passive() if self._listener is not None else self._read()
        except Exception as error:
            self.error = str(error)
        finally:
            try:
                if self._controller is not None:
                    self._controller.close()
                if self._listener is not None:
                    self._listener.close()
            finally:
                self._lease.release()
