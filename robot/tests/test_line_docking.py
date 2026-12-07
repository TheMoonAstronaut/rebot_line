"""Synthetic input only: no device, camera, physical-success or calibration evidence."""
from copy import deepcopy
from concurrent.futures import Future
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from rebot_line_robot.line_docking.core import DockingController, DockingError, make_reference, plan_docking
from rebot_line_robot.line_docking.bridge import DockingInbox
from rebot_line_robot.line_docking import transport
from rebot_line_robot.line_docking.vision import observe_objects
from rebot_line_robot.gripper_cycle import GripperFeedback
from rebot_line_robot.perception.rgbd import RgbdFrame
from rebot_line_robot.perception.yolo import Detection
from rebot_line_robot.ready_motion import ReadyLimits
from rebot_line_robot.skills.wrist_pick_and_place.live_lift import LiveLift


def axis(pos=1000, t=10., **changes):
    return dict(type='AXIS',device_id='TEST_C3',received_at_s=t,pos=pos,zero=7,zeroed=1,
                linked=1,fault=0,recovery=0,raw=7,state=3,hz=0,target=0,move_id=0,move_state=0,**changes)


def observation(x=400.,t=10.,stage='pick',source='live_top'):
    return dict(label='yellow banana' if stage=='pick' else 'box',status='unique',x_mm=x,
                confidence=.8,frame_id='line_x',registration_id='TEST_ONLY',source=source,
                captured_at_s=t,clock='host_monotonic')


def profile():
    p=yaml.safe_load((Path(__file__).resolve().parents[1]/'configs/line_docking.yaml').read_text())
    p.update(commissioned=True,axis_id='TEST_C3',registration_id='TEST_ONLY',mm_per_pulse=.1,
             soft_limits_mm=[-700.,700.],max_move_mm=1000.)
    for stage,x in [('pick',400.),('place',200.)]:
        p['references'][stage]=make_reference(p,stage,observation(x,stage=stage),axis(),10.,
                                            evidence='SYNTHETIC_FIXTURE_NOT_REAL',physical_success=True,positive_x_confirmed=True)
    return p


def settled(p):
    c=DockingController(p)
    for t in (10.,10.15,10.3):c.observe(axis(t=t),t)
    return c


CAPS=dict(position_move=1,max_hz=854,max_pulses=128000)
GUARD=dict(valid=True,state='transport_parked',t_s=10.3)


@pytest.mark.parametrize(('obj','stage','target','direction'),[(650.,'pick',350.,'positive'),
    (250.,'pick',-50.,'negative'),(400.,'pick',100.,'none'),(-100.,'place',-200.,'negative')])
def test_reference_docking_targets(obj,stage,target,direction):
    d=plan_docking(profile(),stage,observation(obj,stage=stage),axis(),10.)
    assert d['target_x_mm']==pytest.approx(target)
    assert d['delta_mm']==pytest.approx(target-100)
    assert d['direction']==direction


def test_loaded_hold_checks_a_jaw_velocity_spike_against_measured_positions():
    lift = LiveLift.__new__(LiveLift)
    pose = np.zeros(6)
    lift.drive = SimpleNamespace(held_position=pose)
    lift.feedback = SimpleNamespace(q_rad=pose, t_s=1.0)
    lift.limits = ReadyLimits()
    lift.gripper = SimpleNamespace(settings=SimpleNamespace(feedback_max_age_s=.15, settling_velocity_rad_s=.1,
                                                           stall_position_tolerance_rad=.015))
    jaw = SimpleNamespace(state="holding", contact_position_rad=-.0044,
                          feedback=GripperFeedback(-.0044, .02, 1.0, -.32))
    lift.sequence = SimpleNamespace(state="await_transport", gripper=jaw)
    lift._transport_jaw_sample = None
    lift._transport_jaw_settled = False
    settings = dict(hold_q_rad=pose, minimum_holding_torque_nm=.23)
    assert lift.transport_hold_stamp(1.001, settings) == 1.0
    jaw.feedback = GripperFeedback(-.0044, .117, 1.01, -.32)
    assert lift.transport_hold_stamp(1.011, settings) == 1.0
    jaw.feedback = GripperFeedback(-.016, .12, 1.02, -.32)
    assert lift.transport_hold_stamp(1.021, settings) is None
    jaw.feedback = GripperFeedback(-.0044, 0, 1.03, -.15)
    assert lift.transport_hold_stamp(1.031, settings) is None
    jaw.feedback = GripperFeedback(-.021, 0, 1.04, -.32)
    assert lift.transport_hold_stamp(1.041, settings) is None


def test_fixed_base_offset_cancels_without_requiring_a_base_center():
    p=profile()
    for offset in (-500,-20,100,500):
        # Actual successful banana is +300 mm from base; base offset stays unknown.
        ref=observation(100+offset+300)
        p['references']['pick']=make_reference(p,'pick',ref,axis(),10.,evidence='SYNTHETIC',physical_success=True,positive_x_confirmed=True)
        d=plan_docking(p,'pick',observation(ref['x_mm']+60),axis(pos=1300),10.)
        assert d['delta_mm']==pytest.approx(30.)


def test_nullable_host_cap_allows_a_long_dock_but_preserves_limits():
    p = profile()
    p["max_move_mm"] = 200.0
    with pytest.raises(DockingError, match="move_distance_exceeded"):
        plan_docking(p, "pick", observation(700.0), axis(), 10.0)
    p["max_move_mm"] = None
    controller = settled(p)
    command = controller.start("pick", observation(700.0, t=10.3), 10.3, CAPS, GUARD)
    assert command["budget"] == 3000
    with pytest.raises(DockingError, match="target_outside_soft_limits"):
        plan_docking(p, "pick", observation(1200.0), axis(), 10.0)
    with pytest.raises(DockingError, match="firmware_capability_mismatch"):
        settled(p).start("pick", observation(700.0, t=10.3), 10.3, {**CAPS, "max_pulses": 2000}, GUARD)


@pytest.mark.parametrize(('part','key','value','reason'),[
 ('profile','commissioned',False,'profile_not_commissioned'),
 ('profile','references',{'pick':None},'reference_not_recorded'),
 ('profile','soft_limits_mm',None,'soft_limits_not_configured'),
 ('profile','max_move_mm',1.,'move_distance_exceeded'),
 ('profile','max_speed_mm_s',1000.,'speed_exceeds_firmware_cap'),
 ('obs','status','ambiguous','object_missing_or_ambiguous'),
 ('obs','label','box','object_missing_or_ambiguous'),
 ('obs','source','rgbd_replay','historical_observation_cannot_execute'),
 ('obs','captured_at_s',0.,'observation_stale'),
 ('obs','captured_at_s',11.,'observation_stale'),
 ('obs','clock','device_clock','unsupported_clock'),
 ('obs','registration_id','OTHER','visual_registration_mismatch'),
 ('obs','confidence',.1,'confidence_too_low'),
 ('obs','x_mm',float('nan'),'invalid_object_x'),
 ('obs','x_mm',2000.,'target_outside_soft_limits'),
 ('axis','zero',8,'reference_zero_changed'),
 ('axis','zeroed',0,'axis_not_zeroed'),
 ('axis','fault',1,'axis_not_ready'),
 ('axis','raw',3,'end_limit_active'),
 ('axis','received_at_s',0.,'axis_stale'),
 ('axis','device_id','OTHER','axis_identity_mismatch'),
])
def test_execution_rejects_invalid_or_uncommissioned_context(part,key,value,reason):
    p,o,a=profile(),observation(650),axis()
    {'profile':p,'obs':o,'axis':a}[part][key]=value
    with pytest.raises(DockingError,match=reason):plan_docking(p,'pick',o,a,10.,execute=True)


def test_preview_and_simulation_do_not_authorize_real_execution():
    p=profile();p['commissioned']=False
    assert plan_docking(p,'pick',observation(source='simulation'),axis(),10.)['mode']=='preview'
    c=settled(profile())
    with pytest.raises(DockingError,match='historical_observation'):c.start('pick',observation(t=10.3,source='simulation'),10.3,CAPS,GUARD)


def test_reference_must_include_a_positive_side_success_and_consistent_raw_values():
    p=profile()
    with pytest.raises(DockingError,match='successful_action_evidence'):make_reference(p,'pick',observation(),axis(),10.,evidence='x')
    with pytest.raises(DockingError,match='positive_x'):make_reference(p,'pick',observation(),axis(),10.,evidence='x',physical_success=True)
    p['references']['pick']['relative_x_mm']+=1
    with pytest.raises(DockingError,match='reference_inconsistent'):plan_docking(p,'pick',observation(),axis(),10.)


def test_native_move_arrival_requires_matching_id_and_three_new_settled_reports():
    c=settled(profile());command=c.start('pick',observation(450,t=10.3),10.3,CAPS,GUARD)
    assert command==dict(cmd='MOVE',id=1,zero=7,target=1500,hz=100,budget=500)
    for t in (10.4,10.55):
        a=axis(pos=1500,t=t);a.update(move_id=1,move_state=2)
        assert c.observe(a,t) is None
        assert c.state=='moving'
    a=axis(pos=1500,t=10.7);a.update(move_id=1,move_state=2)
    assert c.observe(a,10.7) is None and c.state=='arrived'


@pytest.mark.parametrize(('change','reason'),[({'zero':8},'zero_changed_during_move'),
    ({'fault':1},'axis_not_ready'),({'move_state':3},'firmware_move_aborted'),
    ({'move_id':2},'move_identity_lost'),({'move_state':2,'pos':1400},'arrival_position_mismatch')])
def test_faults_and_false_arrival_stop_without_retry(change,reason):
    c=settled(profile());c.start('pick',observation(450,t=10.3),10.3,CAPS,GUARD)
    a=axis(t=10.4);a.update(move_id=1,move_state=1);a.update(change)
    assert c.observe(a,10.4)=={'cmd':'STOP'} and c.reason==reason
    assert c.active is None
    with pytest.raises(DockingError,match='restart'):c.start('pick',observation(t=10.4),10.4,CAPS,GUARD)


def test_stale_feedback_timeout_missing_caps_and_unsafe_arm():
    c=settled(profile())
    with pytest.raises(DockingError,match='firmware_position_move'):c.start('pick',observation(t=10.3),10.3,{},GUARD)
    with pytest.raises(DockingError,match='arm_clearance_required'):c.start('pick',observation(t=10.3),10.3,CAPS,{})
    c.start('pick',observation(450,t=10.3),10.3,CAPS,GUARD)
    assert c.tick(11)=={'cmd':'STOP'} and c.reason=='axis_stale'
    p=profile();p['move_timeout_s']=.1;c=settled(p);c.start('pick',observation(450,t=10.3),10.3,CAPS,GUARD)
    assert c.tick(10.45)=={'cmd':'STOP'} and c.reason=='move_timeout'


def test_cached_telemetry_cannot_fake_settling_and_noop_sends_nothing():
    c=DockingController(profile());a=axis();c.observe(a,10.);c.observe(a,10.1);c.observe(a,10.3)
    with pytest.raises(DockingError,match='slide_not_settled'):c.start('pick',observation(t=10.3),10.3,CAPS,GUARD)
    c=settled(profile());assert c.start('pick',observation(t=10.3),10.3,CAPS,GUARD) is None
    assert c.state=='arrived'


@pytest.mark.parametrize("failure", [None, "grasp_lost", "hold_stale", "old_frame"])
def test_loaded_transport_handoff_through_bridge(tmp_path, monkeypatch, failure):
    p = profile()
    p["loaded_transport"] = dict(clearance_evidence="SYNTHETIC ONLY", hold_q_rad=[0.0]*6,
                                 verified_slide_interval_mm=[0, 300], minimum_jaw_position_rad=.01,
                                 minimum_holding_torque_nm=.25)
    bridge = DockingInbox(p, tmp_path)
    bridge.capabilities = CAPS
    now = 10.3

    def report_axis(t, position=1000, **changes):
        feedback = axis(pos=position, t=t)
        feedback.update(changes)
        return bridge.axis(feedback, "TEST_C3", t)

    def enqueue(request):
        with bridge.requests.open("a") as stream:
            stream.write(json.dumps(request)+"\n")

    for t in (10., 10.15, now):
        assert report_axis(t) is None
    enqueue(dict(cmd="DOCK", stage="pick", request_id="pick-1", observation=observation(t=now), arm_clearance=GUARD))
    assert bridge.poll(now) is None and bridge.controller.state=="arrived"
    now = 10.4
    report_axis(now)
    monkeypatch.setattr(transport.time, "monotonic", lambda: now)

    def refresh_while_locking(_):
        nonlocal now
        now += 0.01
        report_axis(now)

    monkeypatch.setattr(transport.time, "sleep", refresh_while_locking)
    frame_time = 10.4 if failure=="old_frame" else 10.80
    drop = dict(frame_t_s=frame_time, source="live_d405", status="transport_release_preflight_passed")
    lowered = []
    lift = SimpleNamespace(transport_hold_stamp=lambda t, settings: t,
                           drive=SimpleNamespace(held_position=np.zeros(6)),
                           sequence=SimpleNamespace(resume_after_transport=lambda legs: not lowered.append(legs)))

    def submit(call, *args):
        task = Future()
        task.set_result(call(*args))
        return task

    coordinator = transport.ArmTransport(p, tmp_path,
                                        lambda: observation(230., t=now, stage="place"),
                                        lambda q, payload: (drop, {"checked_path": True}, None))
    coordinator.begin()
    assert bridge.forwarded_keys(2) == 0
    planner = SimpleNamespace(submit=submit)
    pickup = {"carried_vertices_tcp_m": [[0, 0, 0]]*8}
    coordinator.tick(lift, now, planner, pickup)
    now = 10.44
    coordinator.tick(lift, now, planner, pickup)
    command = bridge.poll(now)
    assert command["cmd"] == "MOVE" and command["target"] == 1300
    assert not lowered

    if failure in {"grasp_lost", "hold_stale"}:
        if failure == "grasp_lost":
            coordinator.invalidate(now)
        assert bridge.poll(now + (.01 if failure == "grasp_lost" else .21)) == {"cmd": "STOP"}
        assert bridge.controller.state=="aborted" and not lowered
        assert bridge.controller.reason == ("transport_hold_lost" if failure == "grasp_lost" else "transport_hold_stale")
        bridge.close()
        return

    for now in (10.50, 10.65, 10.80):
        coordinator.tick(lift, now, planner, pickup)
        assert report_axis(now, 1300, move_id=command["id"], move_state=2) is None
        coordinator.check_axis(now)
        assert not lowered
    assert bridge.controller.state=="arrived"
    now = 10.82
    coordinator.tick(lift, now, planner, pickup)
    now = 10.86
    if failure == "old_frame":
        with pytest.raises(DockingError, match="no_fresh_verified_transport_release"):
            coordinator.tick(lift, now, planner, pickup)
        assert not lowered
    else:
        assert coordinator.tick(lift, now, planner, pickup) == drop
        assert lowered == [{"checked_path": True}]
        coordinator.finish()
        bridge.poll(now)
        assert bridge.forwarded_keys(2) == 2
    bridge.close()


def test_inbox_skips_previous_commands_and_operator_cancel_is_a_stop(tmp_path):
    (tmp_path/'requests.jsonl').write_text('{"cmd":"DOCK"}\n')
    b=DockingInbox(profile(),tmp_path);b.capabilities=CAPS
    assert b.poll(10.) is None
    for t in (10.,10.15,10.3):
        a=axis(t=t);a.pop('device_id');a.pop('received_at_s');b.axis(a,'TEST_C3',t)
    request=dict(cmd='DOCK',stage='pick',observation=observation(450,t=10.3),arm_clearance=GUARD,request_id='test')
    with (tmp_path/'requests.jsonl').open('a') as f:f.write(json.dumps(request)+'\n')
    assert b.poll(10.3)['cmd']=='MOVE'
    assert b.panel(4)=={'cmd':'STOP'} and b.controller.state=='aborted'
    b.close()


def test_depth_projection_does_not_treat_a_raised_object_as_a_tabletop_pixel():
    frame=RgbdFrame(np.zeros((10,10,3),np.uint8),np.full((10,10),2.),np.array([[10.,0,0],[0,10.,0],[0,0,1.]]),
        camera_model='Gemini 336',serial='TEST336',optical_frame='top',frame_t_s=10.,timestamp_kind='host_receipt')
    mask=np.zeros((10,10),bool);mask[2:8,2:8]=True
    d=Detection('yellow banana',.8,(2,2,8,8),mask)
    p=dict(version=1,commissioned=True,registration_id='TEST_ONLY',frame_id='line_x',camera_model='Gemini 336',
           serial='TEST336',optical_frame='top',image_wh=[10,10],K=frame.intrinsics.tolist(),axis_camera_unit=[1,0,0],
           origin_camera_m=[.1,0,0],labels=['yellow banana','box'],confidence_thresholds={'yellow banana':.5,'box':.35},
           depth_window_m=[.3,3.],minimum_depth_pixels=30)
    result=observe_objects(frame,[d],p,source='rgbd_replay')
    assert result['observations'][0]['x_mm']==pytest.approx(800.)
    assert result['observations'][1]['status']=='no_match'
    assert result['observations'][0]['source']=='rgbd_replay'
    p['commissioned']=False
    assert observe_objects(frame,[d],p,source='rgbd_replay')['observations']==[]


def test_rgb_only_camera_projects_known_height_and_never_guesses_missing_height():
    frame=RgbdFrame(np.zeros((10,10,3),np.uint8),np.zeros((10,10),np.float32),np.array([[10.,0,0],[0,10.,0],[0,0,1.]]),
        camera_model='Gemini 336',serial='TEST336',optical_frame='top',frame_t_s=10.,timestamp_kind='host_receipt')
    mask=np.zeros((10,10),bool);mask[2:8,2:8]=True;d=Detection('yellow banana',.8,(2,2,8,8),mask)
    p=dict(version=1,commissioned=True,registration_id='TEST',frame_id='line_x',camera_model='Gemini 336',serial='TEST336',
           optical_frame='top',image_wh=[10,10],K=frame.intrinsics.tolist(),axis_camera_unit=[1,0,0],origin_camera_m=[.1,0,2],
           labels=['yellow banana'],confidence_thresholds={'yellow banana':.5},projection_mode='known_height_plane',
           table_normal_camera_unit=[0,0,-1],object_reference_height_m={'yellow banana':.1})
    result=observe_objects(frame,[d],p,source='rgbd_replay')['observations'][0]
    assert result['x_mm']==pytest.approx(755.) and result['source']=='rgbd_replay'
    p['object_reference_height_m']['yellow banana']=None
    result=observe_objects(frame,[d],p,source='rgbd_replay')['observations'][0]
    assert result['x_mm'] is None and result['status']=='reference_height_not_configured'


def test_negative_raw_axis_direction_is_converted_once():
    p=profile();p['axis_sign']=-1
    p['references']['pick']=make_reference(p,'pick',observation(200),axis(),10.,physical_success=True,positive_x_confirmed=True,evidence='SYNTHETIC')
    d=plan_docking(p,'pick',observation(250),axis(),10.)
    assert d['target_pulses']==500 and d['delta_mm']==50


@pytest.mark.parametrize('obj',[350.,250.])
def test_pc_move_command_roundtrips_through_real_firmware_with_fake_timer(tmp_path,obj):
    import shutil,subprocess
    if shutil.which('g++') is None:pytest.skip('g++ required for firmware integration')
    root=Path(__file__).resolve().parents[2];tests=root/'XIAO/XIAO_ESP32C3/tests';binary=tmp_path/'fake_axis'
    subprocess.run(['g++','-std=c++17','-Wall','-Wextra','-Werror','-I'+str(tests/'mock'),str(tests/'axis_position_exchange.cpp'),'-o',str(binary)],check=True,timeout=20)
    c=DockingController(profile())
    for t in (10.,10.15,10.3):c.observe(axis(pos=0,t=t),t)
    command=c.start('pick',observation(obj,t=10.3),10.3,CAPS,GUARD)
    native=json.loads(subprocess.run([str(binary)],input=json.dumps(command,separators=(',',':'))+'\n',text=True,capture_output=True,check=True,timeout=20).stdout)
    assert native['move_state']==2 and native['pos']==command['target']
    assert native['total']==abs(command['target']) and native['enabled']==1 and native['fault']==0
    for t in (10.4,10.55,10.7):
        a=axis(pos=native['pos'],t=t);a.update(move_id=native['move_id'],move_state=2)
        assert c.observe(a,t) is None
    assert c.state=='arrived'


def test_rgb_adapter_requires_the_explicit_336_serial_and_keeps_305_entry_separate():
    from rebot_line_robot.perception.orbbec import validate_profile,open_gemini305
    p=yaml.safe_load((Path(__file__).resolve().parents[1]/'configs/cameras/gemini336_rgb.yaml').read_text())
    validate_profile(p)
    with pytest.raises(ValueError,match='305'):
        with open_gemini305(p):pass
    p['serial']=None
    with pytest.raises(ValueError,match='serial'):validate_profile(p)


def test_queue_rejects_bad_json_without_sending_or_replaying_on_restart(tmp_path):
    b=DockingInbox(profile(),tmp_path)
    with (tmp_path/'requests.jsonl').open('a') as f:f.write('not json\n')
    assert b.poll(10) is None
    assert json.loads((tmp_path/'responses.jsonl').read_text())['event']=='rejected'
    b.close();b=DockingInbox(profile(),tmp_path)
    assert b.poll(10) is None
    b.close()


def test_reference_capture_can_be_saved_after_success_without_retimestamping_the_frame():
    p=profile();r=make_reference(p,'pick',observation(),axis(),100.,evidence='SYNTHETIC_SUCCESS',physical_success=True,positive_x_confirmed=True)
    assert r['captured_at_s']==10 and r['recorded_at_s']==100
    assert r['relative_x_mm']==300


def test_mock_336_rgb_capture_preserves_model_and_unknown_depth(monkeypatch):
    import sys
    from types import SimpleNamespace as NS
    from rebot_line_robot.perception.orbbec import open_gemini
    events=[]
    profile=NS(get_intrinsic=lambda:NS(fx=10.,fy=10.,cx=2.,cy=2.),
               get_distortion=lambda:NS(model=NS(name='BROWN_CONRADY_K6'),k1=0,k2=0,k3=0,k4=0,k5=0,k6=0,p1=0,p2=0))
    color=NS(get_stream_profile=lambda:profile,get_width=lambda:6,get_height=lambda:4,get_format=lambda:1,
             get_data=lambda:np.zeros((4,6,3),np.uint8).tobytes(),get_timestamp_us=lambda:1000000,get_index=lambda:1)
    frames=NS(get_color_frame=lambda:color)
    info=NS(get_name=lambda:'Orbbec Gemini 336',get_serial_number=lambda:'TEST336')
    device=NS(get_device_info=lambda:info)
    devices=NS(get_count=lambda:1,get_device_serial_number_by_index=lambda i:'TEST336',get_device_by_index=lambda i:device)
    class Context:
        @staticmethod
        def set_logger_level(level):pass
        def query_devices(self):return devices
    class Pipeline:
        def __init__(self,device):pass
        def get_stream_profile_list(self,sensor):return NS(get_video_stream_profile=lambda *args:profile)
        def start(self,settings):events.append('started')
        def wait_for_frames(self,timeout):return frames
        def stop(self):events.append('stopped')
    settings=lambda:NS(enable_stream=lambda p:None,set_frame_aggregate_output_mode=lambda m:None)
    ob=NS(get_version=lambda:'2.10.6',OBLogLevel=NS(ERROR=1),Context=Context,Pipeline=Pipeline,Config=settings,
          OBSensorType=NS(COLOR_SENSOR=1),OBFormat=NS(BGR=1,RGB=2,YUYV=3,MJPG=4),
          OBFrameAggregateOutputMode=NS(FULL_FRAME_REQUIRE=1))
    monkeypatch.setitem(sys.modules,'pyorbbecsdk',ob)
    p=dict(model='Gemini 336',serial='TEST336',width=6,height=4,fps=8,timeout_ms=1000,warmup_frames=0,
           color_format='BGR',rgb_only=True,optical_frame='top')
    with open_gemini(p) as capture:
        frame=capture()
        assert frame.camera_model=='Gemini 336' and frame.serial=='TEST336'
        assert not frame.depth_m.any() and frame.capture_metadata['output_distortion']=='none'
    assert events==['started','stopped']


def test_simulated_workflow_uses_no_devices():
    from rebot_line_robot.line_docking.simulation import run_simulation
    report=run_simulation()
    assert report['source']=='simulation' and report['hardware_connected'] is False
    assert report['status']=='passed' and report['final_x_mm']==30.
    assert [e['stage'] for e in report['events'] if e['event']=='arrived']==['pick','place']


def test_zero_marker_calibration_is_metric_and_stays_uncommissioned():
    import cv2
    from rebot_line_robot.line_docking.calibration import calibrate_marker
    image=np.full((600,800,3),255,np.uint8)
    marker=cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),0,100)
    image[250:350,350:450]=cv2.cvtColor(marker,cv2.COLOR_GRAY2BGR)
    frame=RgbdFrame(image,np.zeros((600,800),np.float32),np.array([[1000.,0,400],[0,1000.,300],[0,0,1.]]),
                   camera_model='Gemini 336',serial='TEST336',optical_frame='top',frame_t_s=10.,
                   timestamp_kind='host_receipt',capture_metadata={'output_distortion':'none'})
    p=calibrate_marker(frame,marker_id=0,marker_length_m=.08,axis_pixels=[[100,400],[700,400]],registration_id='TEST')
    assert p['commissioned'] is False
    assert p['origin_camera_m'][2]==pytest.approx(.80808,abs=.001)
    assert p['axis_camera_unit'][0]>.999
    assert p['table_normal_camera_unit'][2]<-.999
    assert p['evidence']['physical_zero_alignment_verified'] is False
    assert observe_objects(frame,[],p,source='rgbd_replay')['status']=='awaiting_zero_board_calibration'
    with pytest.raises(ValueError,match='exactly one'):calibrate_marker(frame,marker_id=1,marker_length_m=.08,axis_pixels=[[100,400],[700,400]],registration_id='TEST')


def test_changed_camera_or_projection_geometry_invalidates_learned_reference():
    p=profile();o=observation();o.update(camera_serial='CAM_A',geometry_signature='GEOM_A')
    p['references']['pick']=make_reference(p,'pick',o,axis(),10.,evidence='SYNTHETIC',physical_success=True,positive_x_confirmed=True)
    for key in ('camera_serial','geometry_signature'):
        changed=deepcopy(o);changed[key]='DIFFERENT'
        with pytest.raises(DockingError,match='reference_visual_geometry_changed'):plan_docking(p,'pick',changed,axis(),10.)


def test_cli_reference_pairs_historical_success_with_original_axis_samples(tmp_path):
    from rebot_line_robot.line_docking.cli import main
    import sys
    p=profile();o=observation();(tmp_path/'profile.yaml').write_text(yaml.safe_dump(p));(tmp_path/'object.json').write_text(json.dumps(o))
    rows=[axis(t=9.95),axis(pos=2000,t=12.)];(tmp_path/'history.jsonl').write_text(''.join(json.dumps(row)+'\n' for row in rows))
    output=tmp_path/'bound.yaml'
    from unittest.mock import patch
    with patch.object(sys,'argv',['line_docking','reference','--profile',str(tmp_path/'profile.yaml'),'--stage','pick',
               '--observation',str(tmp_path/'object.json'),'--axis-history',str(tmp_path/'history.jsonl'),'--now','100',
               '--physical-success','--positive-x-confirmed','--evidence','SYNTHETIC','--output',str(output)]):
        assert main()==0
    r=yaml.safe_load(output.read_text())['references']['pick']
    assert r['slide_position_pulses']==1000 and r['captured_at_s']==10. and r['recorded_at_s']==100.
