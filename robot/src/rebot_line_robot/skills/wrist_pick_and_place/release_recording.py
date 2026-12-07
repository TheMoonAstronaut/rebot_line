"""Record release/retreat images in a separate camera-only process."""

import argparse
import json
import math
from pathlib import Path
import time

import cv2

from ...perception.observe import read_config
from ...perception.realsense import open_d405
from ...perception.rgbd import save_frame


def record_release(camera, output, *, seconds=8.0, period_s=.2,
                   open_camera=open_d405, now=time.monotonic, pause=time.sleep):
    if not math.isfinite(seconds) or not 0 < seconds <= 15 or not math.isfinite(period_s) or not .1 <= period_s <= 1:
        raise ValueError('recording requires 0–15 seconds and 0.1–1 second period')
    output.mkdir(parents=True, exist_ok=False)
    frames = []
    report = {'source': 'live_d405', 'judgment': 'pending_post_action_review',
              'pose_source': 'camera_only_no_joint_pose', 'started_t_s': now(), 'frames': frames}
    try:
        with (output / 'frames.jsonl').open('x', encoding='utf-8') as index:
            with open_camera(read_config(camera)) as capture:
                deadline = now() + seconds
                while True:
                    start = now()
                    frame = capture()
                    if frame.camera_model != 'D405' or frame.frame_t_s is None or not math.isfinite(frame.frame_t_s):
                        raise ValueError('release recording requires timestamped D405 frames')
                    path = output / f'{len(frames):04d}.jpg'
                    if not cv2.imwrite(str(path), frame.bgr, [cv2.IMWRITE_JPEG_QUALITY, 85]):
                        raise OSError('could not save release image')
                    if not frames:
                        save_frame(output / 'first.npz', frame)
                    item = {'image': path.name, 'frame_t_s': frame.frame_t_s,
                            'serial': frame.serial, 'optical_frame': frame.optical_frame}
                    frames.append(item)
                    index.write(json.dumps(item, allow_nan=False) + '\n')
                    index.flush()
                    if now() >= deadline:
                        save_frame(output / 'last.npz', frame)
                        break
                    pause(max(0., min(period_s - (now() - start), deadline - now())))
        report['status'] = 'recorded_release_and_retreat'
    except Exception as exc:
        report.update(status='recording_failed', cause=str(exc))
        raise
    finally:
        report['finished_t_s'] = now()
        (output / 'recording.json').write_text(json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False))
    return {'source': report['source'], 'recording': str(output / 'recording.json'),
            'frames': len(frames), 'first_frame_t_s': frames[0]['frame_t_s'],
            'last_frame_t_s': frames[-1]['frame_t_s'], 'judgment': report['judgment']}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--camera-profile', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    print(json.dumps(record_release(args.camera_profile, args.output), allow_nan=False))


if __name__ == '__main__':
    main()
