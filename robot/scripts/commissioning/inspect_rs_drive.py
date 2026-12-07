"""Inspect the six-axis drive over CAN without enabling it."""

import argparse
import json
from pathlib import Path

import numpy as np

from rebot_line_robot.perception.observe import read_config
from rebot_line_robot.rs_drive import MIT_RUN_MODE, RsSixAxisDrive


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--arm-config", type=Path, required=True)
    args = parser.parse_args()
    arm = read_config(args.arm_config)
    config_path = args.arm_config.resolve().parent / arm["hardware_config"]
    drive = RsSixAxisDrive(config_path, arm["joint_names"])
    drive.open()
    try:
        modes = drive.read_modes()
        samples = [drive.read_positions() for _ in range(3)]
    finally:
        drive.close_read_only()
    positions = np.asarray([sample.q_rad for sample in samples])
    print(json.dumps({
        "channel": drive.channel,
        "motor_ids": [j["motor_id"] for j in drive.joints],
        "joint_position_rad": dict(zip(drive.joint_names, positions[-1].tolist(), strict=True)),
        "run_mode": dict(zip(drive.joint_names, modes, strict=True)),
        "all_in_mit": all(mode == MIT_RUN_MODE for mode in modes),
        "sweep_duration_ms": [round(1000 * (s.end_s - s.start_s), 2) for s in samples],
        "max_position_span_rad": float(np.ptp(positions, axis=0).max()),
    }, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
