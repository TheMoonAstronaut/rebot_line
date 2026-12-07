from contextlib import nullcontext
import json
from types import SimpleNamespace

import pytest

from rebot_line import leader_reader as reader
from rebot_line.recording_leader import RecordingLeader, RecordingLeaderConfig
from lerobot.teleoperators.rebot_102_leader import RebotArm102LeaderTeleopConfig, RebotArm102Leader
from lerobot.teleoperators.utils import make_teleoperator_from_config


class ReadBus:
    def __init__(self):
        self.calls=[]
        raw=[-10.,20.,-30.,-5.,6.,7.,25.]
        self.monitors={i:SimpleNamespace(angle_deg=v,reliable=True) for i,v in enumerate(raw)}

    def ping(self,servo_id):self.calls.append(('ping',servo_id));return True
    def sync_monitor(self,ids):self.calls.append(('sync_monitor',tuple(ids)));return self.monitors
    def close(self):self.calls.append(('close',))


def test_readonly_stream_has_no_configure_unlock_origin_reset_or_follower_calls(monkeypatch):
    monkeypatch.setattr(reader,'serial_lease',lambda _:nullcontext())
    bus=ReadBus();rows=[]
    reader.stream(RebotArm102LeaderTeleopConfig(port='fake'),fps=60,seconds=.001,
                  bus_factory=lambda *a,**kw:bus,emit=rows.append)
    assert rows[0]['type']=='leader_metadata' and rows[-1]['type']=='leader_closed'
    assert set(name for name,*_ in bus.calls)=={'ping','sync_monitor','close'}
    sample=next(r for r in rows if r['type']=='leader_sample')
    assert sample['public_action_deg']==dict(zip(reader.RebotArm102LeaderTeleopConfig(port='fake').joint_ids,
                                                [10.,-20.,-30.,-5.,6.,-7.,-150.]))


@pytest.mark.parametrize('fault',['missing','cached','nan','exception'])
def test_failed_query_does_not_return_held_angles(fault):
    bus=ReadBus();cfg=RebotArm102LeaderTeleopConfig(port='fake')
    reader.read_sample(bus,cfg,0,'a')
    if fault=='missing':del bus.monitors[2]
    if fault=='cached':bus.monitors[2].reliable=False
    if fault=='nan':bus.monitors[2].angle_deg=float('nan')
    if fault=='exception':bus.sync_monitor=lambda _:(_ for _ in ()).throw(RuntimeError('timeout'))
    with pytest.raises(RuntimeError):reader.read_sample(bus,cfg,1,'a')


def test_upstream_clipping_is_visible_and_unclipped_values_survive():
    bus=ReadBus();bus.monitors[2].angle_deg=20.
    row=reader.read_sample(bus,RebotArm102LeaderTeleopConfig(port='fake'),0,'a')
    assert row['public_action_deg']['elbow_flex']==1.
    assert row['public_unclipped_deg']['elbow_flex']==20.
    assert 'elbow_flex' in row['clipped_joints']


def test_calibration_is_inspected_not_rewritten(tmp_path):
    cfg=RebotArm102LeaderTeleopConfig(port='fake');path=tmp_path/'cal.json'
    values={n:{'id':i} for n,i in cfg.joint_ids.items()};path.write_text(json.dumps(values));before=path.read_bytes()
    info=reader.metadata(cfg,path)
    assert info['calibration']['sha256'] and not info['device_zero_verified']
    assert path.read_bytes()==before
    values['gripper']['id']=12;path.write_text(json.dumps(values))
    with pytest.raises(ValueError):reader.metadata(cfg,path)


def test_event_tap_factory_and_uart_owner_log_actual_requests(monkeypatch,tmp_path):
    import rebot_line.recording_leader as tap
    monkeypatch.setattr(tap,'serial_lease',lambda _:nullcontext())
    bus=ReadBus()
    monkeypatch.setattr(RebotArm102Leader,'connect',lambda self,calibrate=True:setattr(self,'bus',bus))
    monkeypatch.setattr(RebotArm102Leader,'disconnect',lambda self:setattr(self,'bus',None))
    path=tmp_path/'events.jsonl'
    cfg=RecordingLeaderConfig(port='fake',event_path=str(path),id='offline',calibration_dir=tmp_path)
    leader=make_teleoperator_from_config(cfg)
    assert isinstance(leader,RecordingLeader)
    leader.connect(calibrate=False);action=leader.get_action();leader.disconnect()
    rows=[json.loads(line) for line in path.read_text().splitlines()]
    assert rows[0]['source']=='live_rebot_102_teleoperation_events'
    assert rows[1]['public_action_deg']['gripper']==action['gripper.pos']==-150.
    assert rows[-1]['type']=='leader_closed'


def test_existing_event_output_is_rejected_before_device_connect(monkeypatch,tmp_path):
    path=tmp_path/'exists';path.write_text('preserve')
    def forbidden(*a,**kw):raise AssertionError('device access')
    monkeypatch.setattr(RebotArm102Leader,'connect',forbidden)
    leader=RecordingLeader(RecordingLeaderConfig(port='fake',event_path=str(path),calibration_dir=tmp_path))
    with pytest.raises(FileExistsError):leader.connect(calibrate=False)
    assert path.read_text()=='preserve'


def test_event_disk_error_does_not_prevent_disconnect_cleanup(monkeypatch,tmp_path):
    leader=RecordingLeader(RecordingLeaderConfig(port='fake',event_path='not-opened',calibration_dir=tmp_path))
    bus=ReadBus();leader.bus=bus
    monkeypatch.setattr(RebotArm102Leader,'disconnect',lambda self:setattr(self,'bus',None))
    class BrokenLog:
        closed=False
        def write(self,row):raise OSError('disk full')
        def close(self):self.closed=True
    log=BrokenLog();leader.events=log
    leader.disconnect()
    assert log.closed and leader.bus is None and leader.events is None
