"""Observe, record references, preview or queue validated X docking requests."""
import argparse
import json
import os
from pathlib import Path
import time
import yaml

from .core import DockingError, make_reference, plan_docking


def load(path):
    return yaml.safe_load(Path(path).read_text())


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest='operation',required=True)
    s=sub.add_parser('simulate',help='Fake transport only; never opens a device')
    s.add_argument('--output',type=Path)
    s=sub.add_parser('observe',help='Top-camera object X; no axis commands')
    source=s.add_mutually_exclusive_group(required=True);source.add_argument('--replay',type=Path);source.add_argument('--live',action='store_true')
    s.add_argument('--camera-profile',type=Path)
    s.add_argument('--detector-profile',type=Path,required=True);s.add_argument('--calibration',type=Path,required=True)
    s.add_argument('--stage',choices=('pick','place'),help='Observe only the object needed for this stage')
    s.add_argument('--box-reference',type=Path,help='Previously verified live RGB box observation to track')
    s.add_argument('--output',type=Path,required=True,help='New evidence directory')
    s=sub.add_parser('calibrate',help='Offline zero-board candidate; physical alignment is not auto-approved')
    s.add_argument('--frame',type=Path,required=True);s.add_argument('--marker-id',type=int,required=True)
    s.add_argument('--marker-length-mm',type=float,required=True)
    s.add_argument('--axis-pixels',type=float,nargs=4,required=True,metavar=('U1','V1','U2','V2'))
    s.add_argument('--zero-marker-offset-mm',type=float,nargs=2,default=(0.,0.))
    s.add_argument('--registration-id',required=True);s.add_argument('--output',type=Path,required=True)
    for name in ('plan','reference'):
        s=sub.add_parser(name)
        s.add_argument('--profile',type=Path,required=True);s.add_argument('--stage',choices=('pick','place'),required=True)
        s.add_argument('--observation',type=Path,required=True)
        axis_input=s.add_mutually_exclusive_group(required=True)
        axis_input.add_argument('--axis',type=Path)
        if name=='reference':axis_input.add_argument('--axis-history',type=Path,help='Pair original C3 telemetry nearest the original top frame timestamp')
        s.add_argument('--now',type=float,help='Replay time for offline preview; omit for live host time')
        s.add_argument('--output',type=Path,required=True)
        if name=='reference':
            s.add_argument('--evidence',required=True);s.add_argument('--physical-success',action='store_true')
            s.add_argument('--positive-x-confirmed',action='store_true')
    s=sub.add_parser('queue',help='Queue to an already running exclusive S3/C3 bridge')
    s.add_argument('--directory',type=Path,required=True);s.add_argument('--stage',choices=('pick','place'),required=True)
    s.add_argument('--observation',type=Path,required=True);s.add_argument('--arm-clearance',type=Path)
    s.add_argument('--execute',action='store_true',help='Request real movement; omitted means PREVIEW only')
    s=sub.add_parser('cancel');s.add_argument('--directory',type=Path,required=True)
    args=parser.parse_args()
    try:
        if args.operation=='simulate':
            from .simulation import run_simulation
            result=run_simulation()
        elif args.operation=='observe':
            from contextlib import redirect_stdout
            import sys
            from ..perception.rgbd import load_replay,save_frame
            from ..perception.yolo import YoloDetector,YoloConfig
            from ..perception.destination_search import detect_with_destination_search
            from .vision import observe_objects
            args.output.mkdir(parents=True,exist_ok=False)
            if args.box_reference is not None:
                if not args.live or args.stage!='place' or args.camera_profile is None:
                    raise DockingError('box_tracking_requires_a_live_place_observation')
                from ..perception.orbbec import open_gemini
                from .box_tracking import track_box
                with open_gemini(load(args.camera_profile)) as capture:
                    frame=capture()
                    observation=track_box(frame,args.box_reference,load(args.calibration))
                (args.output/'place-observation.json').write_text(json.dumps(observation,indent=2,allow_nan=False))
                save_frame(args.output/'frame.npz',frame)
                print(json.dumps(observation,allow_nan=False))
                return 0
            search=load(args.detector_profile)
            region=search.get('destination_region') or {}
            region_only=(args.stage=='place' and region.get('restrict_to_roi') and region.get('local_search'))
            with redirect_stdout(sys.stderr):detector=YoloDetector(YoloConfig.load(args.detector_profile))
            if args.live:
                if args.camera_profile is None:raise DockingError('camera_profile_required')
                from ..perception.orbbec import open_gemini
                with open_gemini(load(args.camera_profile)) as capture:frame=capture()
                source='live_top'
            else:
                frame,_=load_replay(args.replay);source='rgbd_replay'
            labels={'yellow banana':'pick','box':'place'}
            with redirect_stdout(sys.stderr):
                if args.stage=='pick':
                    detections,box_search=detector.detect(frame.bgr),{'status':'not_requested'}
                else:
                    detections,box_search=detect_with_destination_search(
                        detector,frame.bgr,search,detections=[] if region_only else None,
                    )
            if args.stage is not None:
                detections=[d for d in detections if labels.get(d.label)==args.stage]
            result=observe_objects(frame,detections,load(args.calibration),source=source)
            result['search']={'place':box_search}
            result['detections']=[dict(label=d.label,confidence=d.confidence,bbox_xyxy=d.bbox_xyxy) for d in detections]
            if args.stage is not None:
                result['observations']=[o for o in result['observations'] if labels.get(o['label'])==args.stage]
            (args.output/'objects.json').write_text(json.dumps(result,indent=2,allow_nan=False))
            for observation in result['observations']:
                if observation['label'] in labels:
                    (args.output/(labels[observation['label']]+'-observation.json')).write_text(json.dumps(observation,indent=2,allow_nan=False))
            save_frame(args.output/'frame.npz',frame)
        elif args.operation=='calibrate':
            from .calibration import calibrate_marker
            from ..perception.rgbd import load_replay
            import numpy as np
            frame,_=load_replay(args.frame)
            result=calibrate_marker(frame,marker_id=args.marker_id,marker_length_m=args.marker_length_mm/1000,
                                    axis_pixels=np.array(args.axis_pixels).reshape(2,2),registration_id=args.registration_id,
                                    zero_point_marker_xy_m=np.array(args.zero_marker_offset_mm)/1000)
            with args.output.open('x') as out:out.write(yaml.safe_dump(result,allow_unicode=True,sort_keys=False))
        elif args.operation in ('plan','reference'):
            p=load(args.profile);observation=load(args.observation)
            if args.axis is not None:
                a=load(args.axis);a=a.get('axis',a)
            else:
                rows=[json.loads(line) for line in args.axis_history.read_text().splitlines() if line.strip()]
                if not rows:raise DockingError('no_axis_history')
                a=min(rows,key=lambda row:abs(row['received_at_s']-observation['captured_at_s']))
            now=time.monotonic() if args.now is None else args.now
            if args.operation=='plan':result=plan_docking(p,args.stage,observation,a,now)
            else:
                ref=make_reference(p,args.stage,observation,a,now,evidence=args.evidence,
                                   physical_success=args.physical_success,positive_x_confirmed=args.positive_x_confirmed)
                p['references'][args.stage]=ref;result=p
            with args.output.open('x') as out:out.write(yaml.safe_dump(result,allow_unicode=True,sort_keys=False))
        else:
            result=dict(cmd='CANCEL',request_id=str(time.monotonic_ns()))
            if args.operation=='queue':
                result.update(cmd='DOCK' if args.execute else 'PREVIEW',stage=args.stage,observation=load(args.observation))
                if args.execute:
                    if args.arm_clearance is None:raise DockingError('arm_clearance_required')
                    result['arm_clearance']=load(args.arm_clearance)
            data=(json.dumps(result,separators=(',',':'),allow_nan=False)+'\n').encode()
            if len(data)>4096:raise DockingError('request_too_large')
            fd=os.open(args.directory/'requests.jsonl',os.O_WRONLY|os.O_APPEND)
            try:
                if os.write(fd,data)!=len(data):raise DockingError('short_request_write')
            finally:os.close(fd)
        if args.operation=='simulate' and args.output:
            with args.output.open('x') as out:json.dump(result,out,indent=2)
        print(json.dumps(result,ensure_ascii=False,allow_nan=False))
        return 0
    except (DockingError,ValueError,OSError,KeyError,TypeError) as error:
        print(json.dumps(dict(status='rejected',reason=str(error)),ensure_ascii=False))
        return 1


if __name__=='__main__':raise SystemExit(main())
