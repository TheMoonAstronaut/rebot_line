"""Read-only warm Gemini stream, atomically publishing a single fresh frame."""

import argparse
from dataclasses import replace
import json
import os
from pathlib import Path
import signal
import time

from .observe import read_config
from .rgbd import load_replay, save_frame


def boot_id():
    return Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def read_live_stream(path, *, now=time.monotonic):
    frame, pose = load_replay(Path(path))
    metadata = (frame.capture_metadata or {}).get('live_top_stream', {})
    if (pose is not None or metadata.get('version') != 1 or metadata.get('boot_id') != boot_id()
            or frame.timestamp_kind != 'host_receipt' or frame.camera_model != 'Gemini 305'
            or frame.frame_t_s is None or not 0 <= now() - frame.frame_t_s <= 2.):
        raise ValueError('top stream is not a fresh live frame from this boot')
    pid = metadata.get('pid')
    if type(pid) is not int or pid <= 1:
        raise ValueError('top stream producer identity is missing')
    try:
        os.kill(pid, 0)
    except OSError as exc:
        raise ValueError('top stream producer is no longer running') from exc
    return frame


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-profile', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=600)
    args = parser.parse_args()
    if not 0 < args.seconds <= 3600:
        parser.error('stream lifetime must be in (0, 3600] seconds')
    args.output.mkdir(parents=True, exist_ok=False, mode=0o700)
    stopped = False
    def stop(*_):
        nonlocal stopped
        stopped = True
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, stop)
    from .orbbec import open_gemini305
    deadline = time.monotonic() + args.seconds
    count = 0
    with open_gemini305(read_config(args.camera_profile)) as capture:
        while not stopped and time.monotonic() < deadline:
            frame = capture()
            frame = replace(frame, capture_metadata={**(frame.capture_metadata or {}),
                'live_top_stream': {'version': 1, 'pid': os.getpid(), 'boot_id': boot_id()}})
            temporary = args.output / 'next.npz'
            save_frame(temporary, frame)
            temporary.replace(args.output / 'latest.npz')
            count += 1
            if count == 1:
                print(json.dumps({'status': 'live_top_stream_ready', 'pid': os.getpid(),
                                  'frame_t_s': frame.frame_t_s}), flush=True)
    print(json.dumps({'status': 'live_top_stream_closed', 'frames': count}), flush=True)


if __name__ == '__main__':
    main()
