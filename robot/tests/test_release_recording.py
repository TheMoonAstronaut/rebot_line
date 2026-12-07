from contextlib import contextmanager
import json

import numpy as np
import pytest

from rebot_line_robot.perception.rgbd import RgbdFrame
from rebot_line_robot.skills.wrist_pick_and_place.release_recording import record_release
from rebot_line_robot.skills.wrist_pick_and_place.support_surface import release_policy


@pytest.mark.parametrize('value', [True, False, None, 'later', [], {}])
def test_unknown_release_policy_is_rejected(value):
    with pytest.raises(ValueError):
        release_policy({'placement': {'release_policy': value}})


def test_release_defaults_to_on_arrival_with_explicit_confirmation_option():
    assert release_policy({}) == 'on_arrival'
    assert release_policy({'placement': {'release_policy': 'confirmed'}}) == 'confirmed'


def test_automatic_live_entry_requires_evidence_directory_before_opening_devices(tmp_path, monkeypatch, capsys):
    import yaml
    from rebot_line_robot import ready_session
    config = tmp_path / 'skill.yaml'
    config.write_text(yaml.safe_dump({'yolo': {'model': 'unused.pt', 'text_encoder': 'unused.ts',
        'device': 'cpu', 'classes': ['yellow banana', 'box']},
        'detection': {'conf_threshold': .5, 'iou_threshold': .45}}))

    def forbidden(*args, **kwargs):
        raise AssertionError('CAN must not open before entry validation')
    monkeypatch.setattr(ready_session, 'RsSixAxisDrive', forbidden)
    with pytest.raises(SystemExit) as exc:
        ready_session.main(['--live', '--pick-place', '--lift-config', str(config),
                            '--camera-profile', 'unused-camera', '--arm-config', 'unused-arm',
                            '--wrc-config', 'unused-wrc'])
    assert exc.value.code == 2
    assert 'arrival release requires --record-dir' in capsys.readouterr().err


@pytest.mark.parametrize('camera_fails', [False, True])
def test_recording_persists_timestamped_images_without_claiming_placement_success(tmp_path, camera_fails):
    clock = [10.]
    calls = []
    camera = tmp_path / 'camera.yaml'
    camera.write_text('model: D405\n')

    @contextmanager
    def open_camera(config):
        assert config == {'model': 'D405'}

        def capture():
            if camera_fails and calls:
                raise RuntimeError('camera disconnected')
            calls.append(1)
            clock[0] += .1
            return RgbdFrame(np.zeros((20, 30, 3), dtype=np.uint8), np.ones((20, 30), dtype=np.float32),
                             np.array([[20., 0, 15], [0, 20, 10], [0, 0, 1]]), camera_model='D405',
                             frame_t_s=clock[0], timestamp_kind='host_receipt', serial='test')
        yield capture

    def pause(seconds):
        clock[0] += seconds

    out = tmp_path / 'capture'
    kwargs = dict(seconds=.6, period_s=.2, open_camera=open_camera, now=lambda: clock[0], pause=pause)
    if camera_fails:
        with pytest.raises(RuntimeError, match='disconnected'):
            record_release(camera, out, **kwargs)
    else:
        result = record_release(camera, out, **kwargs)
        assert result['frames'] >= 3
        assert (out / 'first.npz').is_file() and (out / 'last.npz').is_file()
    report = json.loads((out / 'recording.json').read_text())
    assert report['judgment'] == 'pending_post_action_review'
    assert report['status'] == ('recording_failed' if camera_fails else 'recorded_release_and_retreat')
    assert report['pose_source'] == 'camera_only_no_joint_pose'
    for frame in report['frames']:
        assert (out / frame['image']).is_file()
        assert frame['frame_t_s'] >= report['started_t_s']
