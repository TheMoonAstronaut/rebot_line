"""Read the migrated reBot 102 leader without configuring or commanding either arm.

Uses the original LeRobot mapping and FashionStar transport. Unlike the upstream
teleoperation get_action(), cached/unreliable samples are never recycled as fresh.
"""

from __future__ import annotations

import argparse
from contextlib import contextmanager
from dataclasses import asdict
import hashlib
import json
import math
import fcntl
import os
from pathlib import Path
import signal
import sys
import subprocess
import time
import uuid

SDK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SDK / "src"))

from lerobot.teleoperators.rebot_102_leader import (  # noqa: E402
    RebotArm102Leader,
    RebotArm102LeaderTeleopConfig,
)
from motorbridge_smart_servo import FashionStarServo  # noqa: E402


@contextmanager
def serial_lease(port):
    """Coordinate local producers and refuse an already-open serial device."""
    key = hashlib.sha256(str(Path(port).resolve()).encode()).hexdigest()[:20]
    path = Path('/tmp') / f'rebot-leader-{os.getuid()}-{key}.lock'
    fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        busy = subprocess.run(['fuser', str(port)], capture_output=True)
        if busy.returncode != 1:
            raise RuntimeError(f'leader UART is occupied or cannot be checked: {port}')
        yield
    finally:
        os.close(fd)


def metadata(config, calibration_file=None):
    """Describe source and mapping without opening a device or rewriting zero."""
    calibration = None
    if calibration_file is not None:
        data = Path(calibration_file).read_bytes()
        values = json.loads(data)
        if set(values) != set(config.joint_ids) or any(
            type(values[name].get("id")) is not int or values[name]["id"] != servo_id
            for name, servo_id in config.joint_ids.items()
        ):
            raise ValueError("leader calibration joint names/IDs do not match the migrated driver")
        calibration = {"path": str(Path(calibration_file).resolve()),
                       "sha256": hashlib.sha256(data).hexdigest()}
    origin = json.loads((SDK / "REBOT_LINE_IMPORT.json").read_text())
    return {"type": "leader_metadata", "schema_version": 1,
            "source": "live_rebot_102_uart_read_only", "session_id": uuid.uuid4().hex,
            "source_commit": origin["source_commit"],
            "driver_path": str(SDK / "src/lerobot/teleoperators/rebot_102_leader/rebot_102_leader.py"),
            "joint_names": list(config.joint_ids), "config": asdict(config),
            "angle_unit": "degree", "timestamp_kind": "host_monotonic_query_interval",
            "host_boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
            "calibration": calibration, "device_zero_verified": False,
            "enable_or_motion_commands_allowed": False,
            "follower_target_convention": "RS raw motor radians = -LeRobot public degrees * pi/180"}


def read_sample(bus, config, seq, session_id):
    """Read one complete fresh seven-servo cycle; preserve unclipped requests."""
    started = time.monotonic()
    monitors = bus.sync_monitor(list(config.joint_ids.values()))
    ended = time.monotonic()
    if set(monitors) != set(config.joint_ids.values()):
        raise RuntimeError("incomplete leader servo response set")
    raw, unwrapped, requests, clipped, reliable = {}, {}, {}, {}, {}
    for name, servo_id in config.joint_ids.items():
        monitor = monitors[servo_id]
        if monitor is None or monitor.reliable is not True:
            raise RuntimeError(f"leader {name} has missing or cached feedback")
        angle = float(monitor.angle_deg)
        if not math.isfinite(angle):
            raise RuntimeError(f"leader {name} angle is not finite")
        lo, hi = config.joint_ranges[name]
        direction = config.joint_directions[name]
        sign = 1.0 if direction >= 0 else -1.0
        value, _ = RebotArm102Leader._round_to_valid_range(angle, lo * sign, hi * sign)
        raw[name], unwrapped[name], requests[name] = angle, value, value * direction
        clipped[name] = max(float(lo), min(float(hi), requests[name]))
        reliable[name] = True
    return {"type": "leader_sample", "session_id": session_id, "seq": seq,
            "request_t_s": started, "reply_t_s": ended,
            "raw_servo_deg": raw, "unwrapped_servo_deg": unwrapped,
            "public_unclipped_deg": requests, "public_action_deg": clipped,
            "clipped_joints": [name for name in requests if requests[name] != clipped[name]],
            "reliable": reliable}


def stream(config, *, fps, seconds, calibration_file=None, emit=None, bus_factory=FashionStarServo,
           should_stop=None):
    """Ping/read/close only. No upstream connect(), configure(), or calibrate()."""
    emit = emit or (lambda value: print(json.dumps(value, allow_nan=False, default=str), flush=True))
    should_stop = should_stop or (lambda: False)
    header = metadata(config, calibration_file)
    emit(header)
    lease = serial_lease(config.port)
    lease.__enter__()
    try:
        bus = bus_factory(config.port, baudrate=config.baudrate)
    except BaseException:
        lease.__exit__(*sys.exc_info())
        raise
    count, start = 0, time.monotonic()
    try:
        for name, servo_id in config.joint_ids.items():
            if not bus.ping(servo_id):
                raise RuntimeError(f"leader {name} (id={servo_id}) is not responding")
        while not should_stop() and time.monotonic() - start < seconds:
            cycle = time.monotonic()
            sample = read_sample(bus, config, count, header["session_id"])
            emit(sample)
            count += 1
            time.sleep(max(0., 1. / fps - (time.monotonic() - cycle)))
    except Exception as exc:
        emit({"type": "leader_error", "error": str(exc), "t_s": time.monotonic(),
              "session_id": header["session_id"]})
        raise
    finally:
        try:
            bus.close()
        finally:
            lease.__exit__(None, None, None)
        emit({"type": "leader_closed", "samples": count, "t_s": time.monotonic(),
              "session_id": header["session_id"], "no_enable_or_motion_commands_sent": True})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="explicit reBot 102 UART device; never auto-select C3")
    parser.add_argument("--calibration-file", type=Path)
    parser.add_argument("--fps", type=float, default=20.)
    parser.add_argument("--seconds", type=float, default=1800.)
    parser.add_argument("--describe", action="store_true", help="print mapping/source without opening devices")
    args = parser.parse_args()
    if not math.isfinite(args.fps) or not 1 <= args.fps <= 60:
        parser.error("--fps must be in [1, 60]")
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 1800:
        parser.error("--seconds must be in (0, 1800]")
    if not args.describe and not args.port:
        parser.error("--port is required for live reading")
    config = RebotArm102LeaderTeleopConfig(port=args.port or "not_opened")
    if args.describe:
        print(json.dumps(metadata(config, args.calibration_file), default=str, indent=2))
        return
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    stream(config, fps=args.fps, seconds=args.seconds, calibration_file=args.calibration_file,
           should_stop=lambda: stopped)


if __name__ == "__main__":
    main()
