from copy import deepcopy
import json
import math
from pathlib import Path
import sys
import time

import pytest

from rebot_line_robot.commissioning.leader_capture import LeaderCapture, NAMES, FOLLOWER_NAMES, follower_request
from rebot_line_robot.commissioning.leader_capture import teaching_provenance


def header():
    return {'type':'leader_metadata','schema_version':1,'source':'live_rebot_102_uart_read_only',
            'session_id':'test-session','joint_names':list(NAMES),'angle_unit':'degree',
            'timestamp_kind':'host_monotonic_query_interval','enable_or_motion_commands_allowed':False,
            'host_boot_id':Path('/proc/sys/kernel/random/boot_id').read_text().strip()}


def sample():
    now=time.monotonic()
    return {'type':'leader_sample','session_id':'test-session','seq':0,
            'request_t_s':now-.02,'reply_t_s':now-.01,'raw_servo_deg':dict.fromkeys(NAMES,0.),
            'public_unclipped_deg':dict.fromkeys(NAMES,0.),'clipped_joints':[],
            'reliable':dict.fromkeys(NAMES,True)}


def capture(tmp_path, **kw):
    limits={n:(-math.pi,math.pi) for n in FOLLOWER_NAMES}
    limits['joint1']=(-math.radians(79),math.radians(79))
    limits['gripper']=(0,math.radians(270))
    return LeaderCapture([],tmp_path,limits,**kw)


def test_rs_conversion_and_gripper_scale_are_not_follower_feedback(tmp_path):
    c=capture(tmp_path);row=sample()
    row['public_unclipped_deg'].update(shoulder_pan=-10,shoulder_lift=-30,gripper=-150)
    result=follower_request(row,c.limits)
    assert result['q_rad'][0]==pytest.approx(math.radians(10))
    assert result['q_rad'][1]==pytest.approx(math.radians(30))
    assert result['q_rad'][6]==pytest.approx(math.radians(150))
    assert not result['motion_authorized'] and not result['actual_follower_feedback']


@pytest.mark.parametrize('kind',['joint1','clip','nan','missing','unreliable','old_boot','unit','future','sequence','reverse_time','restart'])
def test_invalid_or_out_of_range_requests_are_not_accepted_for_execution(tmp_path,kind):
    c=capture(tmp_path);h=header();r=sample()
    if kind=='old_boot':h['host_boot_id']='other-boot'
    if kind=='unit':h['angle_unit']='radian'
    if kind in ('old_boot','unit'):
        with pytest.raises(ValueError):c.accept(h)
        return
    c.accept(h)
    if kind=='joint1':r['public_unclipped_deg']['shoulder_pan']=-85.
    if kind=='clip':r['clipped_joints']=['gripper']
    if kind=='nan':r['raw_servo_deg']['gripper']=float('nan')
    if kind=='missing':del r['raw_servo_deg']['gripper']
    if kind=='unreliable':r['reliable']['wrist_roll']=False
    if kind=='future':r['reply_t_s']=time.monotonic()+1
    if kind=='sequence':r['seq']=2
    if kind=='reverse_time':r['reply_t_s']=r['request_t_s']-.1
    if kind=='restart':
        with pytest.raises(ValueError):c.accept(h)
        return
    if kind in ('joint1','clip'):
        c.accept(r)
        assert c.snapshot(time.monotonic())['sample']['follower_request_preview']['mapping_status']=='rejected'
    else:
        with pytest.raises(ValueError):c.accept(r)


def test_snapshot_never_uses_a_future_sample_or_stale_cache(tmp_path):
    c=capture(tmp_path);c.accept(header());r=sample();c.accept(r)
    assert not c.snapshot(r['request_t_s'])['fresh']
    assert c.snapshot(r['reply_t_s']+.01)['fresh']
    stale=c.snapshot(r['reply_t_s']+.2)
    assert not stale['fresh'] and stale['sample'] is None
    c.error='connection lost'
    assert not c.snapshot(r['reply_t_s']+.01)['fresh']


def test_teleoperation_event_source_requires_events_mode(tmp_path):
    h=header();h.update(source='live_rebot_102_teleoperation_events',enable_or_motion_commands_allowed=True)
    with pytest.raises(ValueError):capture(tmp_path).accept(h)
    capture(tmp_path,input_events=tmp_path/'source.jsonl').accept(h)


def test_real_subprocess_boundary_closes_and_persists_raw_events(tmp_path):
    rows=[header(),sample(),{'type':'leader_closed'}]
    code='import sys,time; time.sleep(.01); print('+repr(json.dumps(rows[0]))+',flush=True); print('+repr(json.dumps(rows[1]))+',flush=True); print('+repr(json.dumps(rows[2]))+',flush=True)'
    c=capture(tmp_path);c.command=[sys.executable,'-c',code];c.start()
    c.thread.join(timeout=3);c.stop()
    assert c.closed and c.count==1
    assert [json.loads(x)['type'] for x in (tmp_path/'leader.jsonl').read_text().splitlines()]==[r['type'] for r in rows]


def test_event_tail_waits_for_complete_json_line_without_opening_uart(tmp_path):
    path=tmp_path/'external.jsonl';path.write_text(json.dumps(header())+'\n')
    c=capture(tmp_path,input_events=path);c.start()
    row=json.dumps(sample())
    with path.open('a') as f:
        f.write(row[:20]);f.flush();time.sleep(.03)
        assert c.count==0
        f.write(row[20:]+'\n');f.flush()
    deadline=time.monotonic()+2
    while c.count<1 and time.monotonic()<deadline:time.sleep(.01)
    c.stop();assert c.count==1 and c.process is None and c.error is None


def test_analysis_provenance_preserves_manual_data_and_never_uses_leader_as_actual_pose():
    old=teaching_provenance({}, {})
    assert old['source']=='recorded_operator_drag_demonstration'
    assert not old['leader_request_used_as_follower_pose']
    m={'demonstration_source':'external_teleoperation_events','leader_source':header()}
    f={'leader':{'fresh':True,'age_upper_bound_s':.03,'sample':sample()}}
    p=teaching_provenance(m,f)
    assert p['leader_sample_seq']==0 and not p['leader_request_used_as_follower_pose']
    f['leader']['age_upper_bound_s']=.2
    with pytest.raises(ValueError):teaching_provenance(m,f)
    f['leader']['fresh']=False
    with pytest.raises(ValueError):teaching_provenance(m,f)
