"""Passively record RobStride MIT targets and drive responses on the same clock."""

import argparse
import json
import math
from pathlib import Path
import socket
import struct
import time

from ..joint_feedback import load_six_axis_hardware
from ..perception.observe import read_config
from ..robstride_run_feedback import CAN_EXTENDED, CAN_FILTER, CAN_FRAME, CAN_REMOTE, TYPE_AND_ADDRESSES, TYPE_2
from ..rs_gripper_drive import load_rs_gripper_joint


# RobStride RS00 and RS06 private CAN protocol encoding ranges.
MODEL_RANGES = {"rs-00": (33.0, 14.0), "rs-06": (50.0, 36.0)}
MIT_COMMAND = 0x01000000
TYPE_AND_MOTOR = 0x1F0000FF


def scaled(value: int, limit: float) -> float:
    return (2.0 * value / 65535 - 1.0) * limit


def decode_feedback(arbitration: int, data: bytes, model: str) -> dict:
    position, velocity, torque, temperature = struct.unpack(">4H", data)
    velocity_range, torque_range = MODEL_RANGES[model]
    return {
        "position_rad": scaled(position, 4 * math.pi),
        "velocity_rad_s": scaled(velocity, velocity_range),
        "drive_torque_nm": scaled(torque, torque_range),
        "temperature_c": temperature / 10,
        "mode": (arbitration >> 22) & 3,
        "fault_bits": (arbitration >> 16) & 0x3F,
    }


def capture(channel: str, joints: list[dict], duration: float, output) -> int:
    by_id = {joint["motor_id"]: joint for joint in joints}
    filters = []
    for joint in joints:
        motor, host = joint["motor_id"], joint["feedback_id"]
        filters.extend((
            (MIT_COMMAND | motor, TYPE_AND_MOTOR),
            (TYPE_2 | (motor << 8) | host, TYPE_AND_ADDRESSES),
        ))
    recent_targets = {}
    count = 0
    with socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as listener:
        flags = CAN_EXTENDED | CAN_REMOTE
        listener.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, b"".join(
            CAN_FILTER.pack(CAN_EXTENDED | identifier, flags | mask) for identifier, mask in filters
        ))
        listener.bind((channel,))
        print("Passive CAN listener ready", flush=True)
        deadline = time.monotonic() + duration
        while (remaining := deadline - time.monotonic()) > 0:
            listener.settimeout(remaining)
            try:
                arbitration, length, data = CAN_FRAME.unpack(listener.recv(CAN_FRAME.size))
            except TimeoutError:
                break
            timestamp = time.monotonic()
            if length != 8:
                continue
            kind = arbitration & 0x1F000000
            if kind == MIT_COMMAND:
                motor = arbitration & 0xFF
                position = scaled(struct.unpack_from(">H", data)[0], 4 * math.pi)
                feedforward = scaled((arbitration >> 8) & 0xFFFF, MODEL_RANGES[by_id[motor]["model"]][1])
                recent_targets[motor] = timestamp, position, feedforward
                continue
            motor = (arbitration >> 8) & 0xFF
            joint = by_id[motor]
            sample = {"t_s": timestamp, "joint": joint["name"], "motor_id": motor}
            sample.update(decode_feedback(arbitration, data, joint["model"]))
            target = recent_targets.get(motor)
            if target is not None and sample["mode"] == 2 and timestamp - target[0] <= 0.05:
                sample.update(target_rad=target[1], feedforward_nm=target[2], target_age_s=timestamp - target[0])
            elif sample["mode"] != 2:
                recent_targets.pop(motor, None)
            output.write(json.dumps(sample, separators=(",", ":")) + "\n")
            count += 1
    return count


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm-profile", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=90.0)
    parser.add_argument("--include-gripper", action="store_true", help="also record the RS00 jaw")
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("--seconds must be finite and positive")
    arm = read_config(args.arm_profile)
    hardware = args.arm_profile.parent / arm["hardware_config"]
    channel, joints = load_six_axis_hardware(hardware, arm["joint_names"])
    if args.include_gripper:
        joints.append(load_rs_gripper_joint(hardware, {joint["motor_id"] for joint in joints}))
    if any(joint["model"] not in MODEL_RANGES for joint in joints):
        parser.error("passive torque decoding supports the installed RS00 and RS06 models")
    # Keep disk output and CAN decoding out of the arm control process.
    with args.output.open("x", encoding="utf-8") as output:
        count = capture(channel, joints, args.seconds, output)
    print(json.dumps({"samples": count, "output": str(args.output)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
