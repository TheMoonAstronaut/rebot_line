"""Deterministic fake axis transport; no serial, camera, USB, CAN or sleeps."""
from copy import deepcopy
from pathlib import Path
import yaml

from .core import DockingController


def run_simulation():
    root=Path(__file__).resolve().parents[3]
    p=yaml.safe_load((root/'configs/line_docking.yaml').read_text())
    p.update(axis_id='SIMULATED_C3',registration_id='SIMULATED_ZERO',soft_limits_mm=[-500.,500.])
    # Synthetic reference fixtures; these are never written to an operational profile.
    for stage,label,obj,slide in [('pick','yellow banana',1000.,100.),('place','box',500.,300.)]:
        p['references'][stage]=dict(stage=stage,label=label,object_x_mm=obj,
            slide_position_pulses=round(slide/p['mm_per_pulse']),relative_x_mm=obj-slide,
            axis_id=p['axis_id'],registration_id=p['registration_id'],frame_id=p['frame_id'],axis_sign=1,
            mm_per_pulse=p['mm_per_pulse'],zero=7,positive_x_confirmed=True,
            physical_success=True,evidence='SIMULATION_FIXTURE_NOT_PHYSICAL_EVIDENCE')
        ref=p['references'][stage]
        ref['object_x_mm']=ref['relative_x_mm']+ref['slide_position_pulses']*p['mm_per_pulse']
    c=DockingController(p,simulation=True);now=10.;pos=0;mid=0;ms=0;events=[]
    def feedback():
        return dict(type='AXIS',device_id=p['axis_id'],received_at_s=now,pos=pos,zero=7,zeroed=1,
                    linked=1,fault=0,recovery=0,raw=7,state=3,hz=0,target=0,move_id=mid,move_state=ms)
    for _ in range(4):
        c.observe(feedback(),now);now+=.1
    for stage,x in [('pick',1000.),('place',230.)]:
        obs=dict(label=p['labels'][stage],status='unique',x_mm=x,confidence=.9,frame_id=p['frame_id'],
                 registration_id=p['registration_id'],source='simulation',captured_at_s=now,clock='host_monotonic')
        cmd=c.start(stage,obs,now,dict(position_move=1,max_hz=854,max_pulses=128000),
                    dict(valid=True,state='transport_parked',t_s=now))
        events.append(dict(event='command',stage=stage,command=cmd))
        assert cmd and cmd['cmd']=='MOVE'
        mid=cmd['id'];ms=1
        while c.active and now < 60:
            now+=.1
            step=min(abs(cmd['target']-pos),max(1,round(cmd['hz']*.1)))
            pos+=step if cmd['target']>pos else -step
            a=feedback()
            if pos==cmd['target']:ms=2;a['move_state']=2
            else:a.update(state=5 if cmd['target']>pos else 6,hz=cmd['hz'],target=cmd['hz'])
            assert c.observe(a,now) is None
        assert c.state=='arrived'
        events.append(dict(event='arrived',stage=stage,pos_pulses=pos,x_mm=pos*p['mm_per_pulse']))
    return dict(source='simulation',hardware_connected=False,operational_profile_modified=False,
                status='passed',events=events,final_x_mm=pos*p['mm_per_pulse'])
