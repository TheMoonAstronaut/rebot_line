"""Read-only live images at the checked lift endpoint; never confirms pickup."""
import argparse
import json
from pathlib import Path
import time

import cv2
import numpy as np

from ..perception.observe import WristObserver, read_config
from ..perception.realsense import open_d405
from ..perception.rgbd import save_frame
from ..perception.top_stream import read_live_stream
from ..ready_session import send_command


def validate_sample(report, sample, expected_q, *, now_s):
    stamp=sample.frame.frame_t_s
    if (report.get('verify_pickup') is not True or report['status']!='trajectory_preflight_passed'
            or report['target']!='water bottle' or sample.base_from_optical is None
            or sample.base_status!='nominal_urdf_static' or sample.feedback.get('source')!='passive_can'
            or sample.frame.camera_model!='D405' or sample.frame.timestamp_kind!='host_receipt'
            or stamp is None or not report['frame_t_s']<stamp or not 0<=now_s-stamp<=5.):
        raise ValueError('pickup evidence needs a fresh live registered frame from the active CAN owner')
    q=np.asarray(sample.joints_rad)
    if q.shape!=(6,) or not np.isfinite(q).all() or np.max(np.abs(q-expected_q))>.02:
        raise ValueError('pickup evidence wrist differs from the checked lift endpoint')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    for name in ('socket','preflight','config','arm','camera','output'):
        parser.add_argument('--'+name,type=Path,required=True)
    args=parser.parse_args()
    def phase():
        status=json.loads(send_command(args.socket,'status'))
        if status.get('outcome')!='ok' or status.get('state')!='place_await_pickup_check':
            raise ValueError('controller is not holding for pickup verification')
    phase()
    plan=json.loads(args.preflight.read_text());report=plan['report']
    expected=np.asarray(plan['legs']['lift']['points'][-1])
    observer=WristObserver(args.config,arm_profile=args.arm,camera_profile=args.camera)
    args.output.mkdir(exist_ok=False,parents=True)
    images=[];frames=[]
    with open_d405(read_config(args.camera)) as capture:
        for index in range(2):
            if index:time.sleep(.25)
            phase();sample=observer.capture_live(capture=capture)
            observer.save_live_capture(args.output/f'wrist-{index}.npz',sample)
            cv2.imwrite(str(args.output/f'wrist-{index}.jpg'),sample.frame.bgr)
            validate_sample(report,sample,expected,now_s=time.monotonic());phase()
            images.append(sample.frame.bgr)
            frames.append({'source':'live_d405','frame_t_s':sample.frame.frame_t_s,
                'q_rad':sample.joints_rad.tolist(),'feedback':sample.feedback})
    cv2.imwrite(str(args.output/'pair.jpg'),np.vstack(images))
    setting=read_config(args.config)['placement'].get('top_destination')
    if setting:
        top=read_live_stream(args.config.resolve().parent/setting['live_stream'])
        save_frame(args.output/'top.npz',top);cv2.imwrite(str(args.output/'top.jpg'),top.bgr)
        frames.append({'source':'live_gemini305','frame_t_s':top.frame_t_s})
    phase()
    result={'status':'images_ready_for_visual_pickup_review','pickup_confirmed':False,
        'phase':'place_await_pickup_check','frames':frames,
        'review':'confirm actual bottle pickup before transfer; empty confirmation requires bottle still on source table and empty jaws'}
    (args.output/'evidence.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result))


if __name__=='__main__':
    main()
