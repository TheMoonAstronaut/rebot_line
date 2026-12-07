"""Read-only drag demonstration recorder. No enable, stop, torque, or motion API."""
from pathlib import Path
import argparse
from datetime import datetime, timezone
import json
import math
import os
import signal
import socket
import struct
import threading
import time

import cv2
import numpy as np
import pyrealsense2 as rs

from rebot_line_robot.can_lease import CanLease, CanLeaseBusy
from rebot_line_robot.perception.observe import read_config
from rebot_line_robot.perception.realsense import d405_serials, _rectification_map

ROOT=Path(__file__).resolve().parents[3]
parser=argparse.ArgumentParser(description='Record live D405 and seven-axis feedback for operator teaching; no drive enable or motion commands.')
parser.add_argument('--record-dir',type=Path,required=True,help='new recording directory; existing paths are preserved')
parser.add_argument('--arm-profile',type=Path,default=ROOT/'robot/configs/arm_rs_cola_top.yaml')
parser.add_argument('--camera-profile',type=Path,default=ROOT/'robot/configs/cameras/d405.yaml')
parser.add_argument('--max-seconds',type=float,default=1800.)
leader_input=parser.add_mutually_exclusive_group()
leader_input.add_argument('--leader-port',help='read-only reBot 102 UART; must not be owned by a teleoperation process')
leader_input.add_argument('--leader-events',type=Path,help='tail SDK RecordingLeader events; never open its UART again')
parser.add_argument('--leader-profile',type=Path,default=ROOT/'robot/configs/teaching/rebot_102_leader.yaml')
parser.add_argument('--leader-calibration',type=Path,help='existing leader calibration; inspected/hashed, never written')
args=parser.parse_args()
if args.leader_calibration and not args.leader_port:parser.error('--leader-calibration requires --leader-port; events carry their producer calibration')
if not math.isfinite(args.max_seconds) or not 0 < args.max_seconds <= 1800:parser.error('--max-seconds must be finite and in (0, 1800]')
OUT=args.record_dir.resolve()
if OUT.exists():parser.error('--record-dir must not already exist')
ARM=args.arm_profile.resolve();CAMERA=args.camera_profile.resolve()
# Validate profiles before creating a session; devices are opened only in main().
read_config(ARM);read_config(CAMERA)
OUT.mkdir(parents=True)

arm=read_config(ARM);camera=read_config(CAMERA)
hw=read_config(ARM.parent/arm['hardware_config'])
joints=[j for j in hw['joints'] if j['name'] in arm['joint_names']+hw['groups'].get('gripper',{}).get('joints',[])]
names=[j['name'] for j in joints]
leader=None
if args.leader_port or args.leader_events:
    from rebot_line_robot.commissioning.leader_capture import LeaderCapture, source_fingerprint
    import pinocchio as pin
    from rebot_line_robot.operating_limits import apply_operating_limits
    lp=args.leader_profile.resolve();lc=read_config(lp)
    if lc.get('version')!=1 or lc.get('follower_motor_family')!='rs':parser.error('leader profile must declare version 1 and RS follower')
    model=pin.buildModelFromUrdf(str((ARM.parent/arm['urdf']).resolve()));apply_operating_limits(model,arm)
    limits={}
    for name in arm['joint_names']:
        jid=model.getJointId(name)
        if not 0<jid<model.njoints:parser.error('follower joint missing in URDF: '+name)
        joint=model.joints[jid];index=joint.idx_q
        limits[name]=(float(model.lowerPositionLimit[index]),float(model.upperPositionLimit[index]))
    limits['gripper']=tuple(lc['follower_gripper_limits_rad'])
    if set(limits)!=set(names):parser.error('leader acquisition requires the configured six-axis RS arm plus gripper')
    reader=(lp.parent/lc['reader']).resolve()
    command=[lc['python'],str(reader),'--port',args.leader_port or 'not_opened','--fps',str(lc['fps']),'--seconds',str(args.max_seconds)]
    if args.leader_calibration:command+=['--calibration-file',str(args.leader_calibration.resolve())]
    leader=LeaderCapture(command,OUT,limits,max_age_s=float(lc['max_age_s']),input_events=args.leader_events)
stop=threading.Event();lock=threading.Lock()
latest={};counts={'raw_can':0,'joint_sweeps':0,'query_errors':0,'video_frames':0,'keyframes':0}
last_command_t=0.;thread_errors=[];frames_started=None
for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *args:stop.set())

def atomic_json(path,value):
    temp=path.with_suffix(path.suffix+'.tmp')
    temp.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n');temp.replace(path)

def snapshot(now=None):
    now=time.monotonic() if now is None else now
    with lock:rows={k:dict(v) for k,v in latest.items()}
    return {n:({**rows[n],'age_s':now-rows[n]['t_s']} if n in rows else None) for n in names}

def receive_can():
    global last_command_t
    try:
        with socket.socket(socket.AF_CAN,socket.SOCK_RAW,socket.CAN_RAW) as bus,(OUT/'can-raw.jsonl').open('w',buffering=1) as log:
            bus.bind((hw['channel'],));bus.settimeout(.1)
            while not stop.is_set():
                try:raw=bus.recv(16)
                except socket.timeout:continue
                now=time.monotonic();identifier,length,data=struct.unpack('=IB3x8s',raw)
                arbitration=identifier&0x1fffffff;kind=(arbitration>>24)&31
                log.write(json.dumps({'t_s':now,'id':hex(identifier),'data':data[:length].hex()})+'\n')
                counts['raw_can']+=1
                if kind==1:last_command_t=now
                motor=(arbitration>>8)&255;host=arbitration&255
                joint=next((j for j in joints if j['motor_id']==motor and j['feedback_id']==host),None)
                if joint is None or length!=8:continue
                value=None;row={}
                if kind==17 and data.startswith(b'\x19\x70\x00\x00'):
                    value=struct.unpack_from('<f',data,4)[0];row={'source':'mechanical_position_register'}
                elif kind==2:
                    value=(2*struct.unpack_from('>H',data)[0]/65535-1)*4*math.pi
                    row={'source':'passive_type2_quantized_position','mode':(arbitration>>22)&3,
                         'fault_bits':(arbitration>>16)&63}
                if value is not None and math.isfinite(value):
                    with lock:latest[joint['name']]={'t_s':now,'q_rad':value,**row}
    except Exception as exc:
        thread_errors.append('CAN receive: '+repr(exc));stop.set()

def poll_positions():
    # Yield ownership between sweeps so an external drag controller may acquire
    # the normal CAN lease. While an owner/motion stream exists, only listen.
    from motorbridge import Controller
    lease=CanLease(hw['channel']);controller=None;motors=None
    try:
        with (OUT/'joint-sweeps.jsonl').open('w',buffering=1) as log:
            while not stop.is_set():
                started=time.monotonic();row={'start_s':started,'joint_samples':[]}
                try:
                    if started-last_command_t<.3:raise CanLeaseBusy('external motor commands observed')
                    lease.acquire()
                    if controller is None:
                        controller=Controller(hw['channel'])
                        motors=[controller.add_robstride_motor(j['motor_id'],j['feedback_id'],j['model']) for j in joints]
                    row['source']='read_only_parameter_queries'
                    for joint,motor in zip(joints,motors):
                        if stop.is_set():break
                        begin=time.monotonic()
                        try:
                            value=motor.robstride_get_param_f32(0x7019,timeout_ms=180)
                            end=time.monotonic()
                            row['joint_samples'].append({'joint':joint['name'],'request_t_s':begin,'reply_t_s':end,'q_rad':value})
                        except Exception as exc:
                            counts['query_errors']+=1
                            row['joint_samples'].append({'joint':joint['name'],'request_t_s':begin,'error':str(exc)})
                except CanLeaseBusy as exc:row.update(source='passive_only',reason=str(exc))
                finally:lease.release()
                row['end_s']=time.monotonic();row['latest']=snapshot(row['end_s'])
                log.write(json.dumps(row,allow_nan=False)+'\n');counts['joint_sweeps']+=1
                stop.wait(max(0,.05-(time.monotonic()-started)))
    except Exception as exc:
        thread_errors.append('joint read: '+repr(exc));stop.set()
    finally:
        if controller is not None:controller.close()
        lease.release()

def main():
    global frames_started
    context=rs.context();serials=d405_serials(context)
    serial=camera.get('serial')
    matches=[v for v in serials if serial is None or str(serial)==v]
    if len(matches)!=1:raise RuntimeError(f'expected one D405, found {len(matches)}')
    settings=rs.config();settings.enable_device(matches[0])
    w,h,fps=[int(camera[k]) for k in ('width','height','fps')]
    settings.enable_stream(rs.stream.color,w,h,rs.format.bgr8,fps)
    settings.enable_stream(rs.stream.depth,w,h,rs.format.z16,fps)
    settings.enable_record_to_file(str(OUT/'d405.db3'))
    pipeline=rs.pipeline(context);profile=pipeline.start(settings)
    writer=None;threads=[];metadata={};start=time.monotonic()
    try:
        if leader is not None:leader.start()
        writer=cv2.VideoWriter(str(OUT/'color.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),fps,(w,h))
        if not writer.isOpened():raise RuntimeError('video writer unavailable')
        scale=profile.get_device().first_depth_sensor().get_depth_scale();align=rs.align(rs.stream.color)
        for target in (receive_can,poll_positions):
            t=threading.Thread(target=target,daemon=True);t.start();threads.append(t)
        metadata={'source':'live_d405_and_live_can_read_only','pid':os.getpid(),
            'recording_id':str(OUT.relative_to(ROOT)) if OUT.is_relative_to(ROOT) else str(OUT),
            'created_utc':datetime.now(timezone.utc).isoformat(),'host_monotonic_start_s':start,
            'camera_serial':matches[0],'optical_frame':camera['optical_frame'],
            'joint_names':names,'requested_video_fps':fps,'requested_joint_hz':20,
            'enable_or_motion_commands_allowed':False,'max_record_seconds':args.max_seconds,
            'demonstration_source':('external_teleoperation_events' if args.leader_events else 'leader_observation') if leader is not None else 'manual_drag',
            'leader_adapter':('migrated_lerobot_102_events' if args.leader_events else 'migrated_lerobot_102_read_only') if leader is not None else 'not_connected',
            'synchronization':'host monotonic receipt timestamps; per-joint query intervals retained; not hardware synchronized',
            'rgbd_database':'d405.db3; native RGB-D frames and sensor calibration','video':'rectified color pixels',
            'recording_does_not_home_or_change_drive_modes':True}
        atomic_json(OUT/'metadata.json',metadata)
        if leader is not None:
            metadata.update(leader_profile=source_fingerprint(lp),leader_reader=source_fingerprint(reader),
                            leader_input_events=str(args.leader_events.resolve()) if args.leader_events else None,
                            leader_max_age_s=leader.max_age_s,
                            leader_requests_are_actual_follower_feedback=False)
            atomic_json(OUT/'metadata.json',metadata)
        keyframes=OUT/'keyframes';keyframes.mkdir()
        previous_key=-1.;previous_status=-1.;maps=None;intr=None;index=0;ready_printed=False
        with (OUT/'frames.jsonl').open('w',buffering=1) as frames_log:
            while not stop.is_set() and time.monotonic()-start<args.max_seconds and not (OUT/'STOP').exists():
                raw=pipeline.wait_for_frames(3000);received=time.monotonic()
                aligned=align.process(raw);color=aligned.get_color_frame();depth=aligned.get_depth_frame()
                if not color or not depth:continue
                if intr is None:
                    intr=color.profile.as_video_stream_profile().get_intrinsics()
                    k=np.array([[intr.fx,0,intr.ppx],[0,intr.fy,intr.ppy],[0,0,1.]])
                    if np.any(intr.coeffs) and intr.model!=rs.distortion.none:maps=_rectification_map(rs,intr,k)
                    metadata.update(K=k.tolist(),distortion_model=str(intr.model),distortion_coefficients=list(intr.coeffs),depth_scale_m=scale)
                    atomic_json(OUT/'metadata.json',metadata)
                bgr=np.asarray(color.get_data()).copy();depth_m=np.asarray(depth.get_data(),dtype=np.float32)*scale
                if maps is not None:
                    bgr=cv2.remap(bgr,*maps,cv2.INTER_LINEAR);depth_m=cv2.remap(depth_m,*maps,cv2.INTER_NEAREST)
                writer.write(bgr)
                if frames_started is None:frames_started=received
                q=snapshot(received)
                leader_row=leader.snapshot(received) if leader is not None else None
                if leader is not None:
                    if leader.metadata is not None and 'leader_source' not in metadata:
                        metadata['leader_source']=leader.metadata;atomic_json(OUT/'metadata.json',metadata)
                    if leader.closed:stop.set();break
                    if leader.error or (received-start>10 and not leader_row['fresh']):
                        thread_errors.append('leader acquisition stopped or stale: '+str(leader.error));stop.set();break
                frame={'index':index,'host_receipt_t_s':received,'color_sensor_timestamp_ms':color.get_timestamp(),
                    'color_timestamp_domain':str(color.get_frame_timestamp_domain()),'color_frame_number':color.get_frame_number(),
                    'depth_sensor_timestamp_ms':depth.get_timestamp(),'depth_frame_number':depth.get_frame_number(),
                    'joint_latest':q}
                if leader_row is not None:frame['leader']=leader_row
                frames_log.write(json.dumps(frame)+'\n');counts['video_frames']+=1
                mark=OUT/'MARK.json';mark_data=None
                if mark.exists():
                    try:mark_data=json.loads(mark.read_text())
                    except (ValueError,OSError):pass
                if received-previous_key>=1 or mark_data is not None:
                    stem=f'frame-{index:06d}'
                    np.savez_compressed(keyframes/(stem+'.npz'),rgb=bgr,depth_m=depth_m,K=k,frame_t_s=received,
                        timestamp_kind='host_receipt',camera_model='D405',optical_frame=camera['optical_frame'],serial=matches[0])
                    cv2.imwrite(str(keyframes/(stem+'.jpg')),bgr)
                    cv2.imwrite(str(OUT/'latest.jpg'),bgr)
                    atomic_json(keyframes/(stem+'.json'),frame)
                    counts['keyframes']+=1;previous_key=received
                    if mark_data is not None:
                        with (OUT/'markers.jsonl').open('a') as m:m.write(json.dumps({'requested':mark_data,'captured':frame,'keyframe':stem},ensure_ascii=False)+'\n')
                        mark.unlink(missing_ok=True)
                if received-previous_status>=1:
                    six_fresh=all(q[n] is not None and 0<=q[n]['age_s']<.3 for n in arm['joint_names'])
                    seven_fresh=six_fresh and all(q[n] is not None and 0<=q[n]['age_s']<.3 for n in names)
                    state='recording_ready' if six_fresh and counts['video_frames']>=10 else 'recording_waiting_for_joint_feedback'
                    heartbeat={'status':state,'pid':os.getpid(),'t_s':received,'duration_s':received-start,
                        **counts,'six_axis_fresh':six_fresh,'seven_axis_fresh':seven_fresh,'joint_latest':q,'errors':thread_errors}
                    if leader_row is not None:
                        heartbeat.update(leader_fresh=leader_row['fresh'],leader_samples=leader.count)
                        if not leader_row['fresh']:heartbeat['status']='recording_waiting_for_leader_feedback'
                    atomic_json(OUT/'heartbeat.json',heartbeat);previous_status=received
                    if state=='recording_ready' and not ready_printed:
                        print(json.dumps(heartbeat),flush=True);ready_printed=True
                index+=1
    finally:
        stop.set()
        if leader is not None:leader.stop()
        for t in threads:t.join(timeout=3)
        if writer is not None:writer.release()
        pipeline.stop()
        final={'status':'recording_closed','pid':os.getpid(),'ended_t_s':time.monotonic(),**counts,'errors':thread_errors,
            'no_enable_or_motion_commands_sent':True}
        if leader is not None:final.update(leader_samples=leader.count,leader_error=leader.error)
        atomic_json(OUT/'closed.json',final);print(json.dumps(final),flush=True)

if __name__=='__main__':
    try:main()
    except Exception as exc:
        atomic_json(OUT/'fatal.json',{'error':repr(exc),'t_s':time.monotonic()});raise
