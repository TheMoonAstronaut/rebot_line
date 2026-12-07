from dataclasses import replace
import os

import numpy as np
import pytest

from rebot_line_robot.perception.rgbd import RgbdFrame, save_frame
from rebot_line_robot.perception.top_stream import boot_id, read_live_stream


def frame():
    return RgbdFrame(np.zeros((5, 7, 3), np.uint8), np.ones((5, 7), np.float32), np.eye(3),
                     camera_model='Gemini 305', timestamp_kind='host_receipt', frame_t_s=10.,
                     capture_metadata={'live_top_stream': {'version': 1, 'pid': os.getpid(), 'boot_id': boot_id()}})


def test_stream_uses_its_own_fresh_frame_metadata(tmp_path):
    path = tmp_path / 'frame.npz'
    save_frame(path, frame())
    assert read_live_stream(path, now=lambda: 11.).frame_t_s == 10.


@pytest.mark.parametrize('bad', ['legacy_replay', 'expired', 'future', 'boot', 'dead_producer'])
def test_saved_or_expired_frames_cannot_claim_live_stream(tmp_path, bad):
    f = frame()
    now = 11.
    if bad == 'legacy_replay':
        f = replace(f, capture_metadata=None)
    elif bad == 'expired':
        now = 12.001
    elif bad == 'future':
        now = 9.
    elif bad == 'boot':
        f.capture_metadata['live_top_stream']['boot_id'] = 'other_boot'
    else:
        f.capture_metadata['live_top_stream']['pid'] = 99999999
    path = tmp_path / 'frame.npz'
    save_frame(path, f)
    with pytest.raises(ValueError):
        read_live_stream(path, now=lambda: now)
