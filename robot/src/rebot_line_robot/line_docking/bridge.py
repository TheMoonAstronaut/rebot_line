"""Optional positioning inbox for the existing single-owner S3/C3 USB bridge."""
import json
import os
from pathlib import Path
from uuid import uuid4

from .core import DockingController, DockingError, plan_docking, require
from .transport import HOLD_FILE, load_hold, profile_signature, settings as transport_settings


class DockingInbox:
    def __init__(self, profile, directory):
        self.directory=Path(directory)
        self.directory.mkdir(mode=0o700,parents=True,exist_ok=True)
        self.requests=self.directory/'requests.jsonl'
        self.responses=self.directory/'responses.jsonl'
        fd=os.open(self.requests,os.O_CREAT|os.O_RDONLY,0o600)
        self.stream=os.fdopen(fd,'rb')
        self.stream.seek(0,2)  # Never replay queued commands from an earlier bridge session.
        self.controller=DockingController(profile)
        self.profile_signature=profile_signature(profile)
        self.bridge_session=uuid4().hex
        self.capabilities={}
        self.buffer=b''
        self.last_request=None
        self.last_stage=None
        self.last_target_pulses=None
        self.last_origin=None
        self.transport_cycle=None
        self.transport_axis_zero=None
        self.transport_rejection=None

    def close(self):
        self.stream.close()

    def record(self,event,**fields):
        with self.responses.open('a',encoding='utf-8') as out:
            out.write(json.dumps(dict(event=event,**fields),allow_nan=False)+'\n')

    def axis(self,message,device_id,now):
        axis=dict(message,device_id=device_id,received_at_s=now)
        with (self.directory/'axis-history.jsonl').open('a') as out:
            out.write(json.dumps(axis,allow_nan=False)+'\n')
        previous_state=self.controller.state
        command=self._check_transport_hold(now,axis) or self.controller.observe(axis,now)
        snapshot=dict(axis=axis,state=self.controller.state,reason=self.controller.reason,
                      request_id=self.last_request,stage=self.last_stage,target_pulses=self.last_target_pulses,
                      origin_version=self.last_origin,
                      profile_signature=self.profile_signature,bridge_session=self.bridge_session,
                      transport_cycle=self.transport_cycle,transport_rejection=self.transport_rejection)
        temporary=self.directory/'state.tmp'
        temporary.write_text(json.dumps(snapshot,allow_nan=False))
        temporary.replace(self.directory/'state.json')
        if command or self.controller.state!=previous_state:
            self.record('motion_state',**snapshot)
        return command

    def panel(self,mask):
        if mask and (self.controller.active or
                     (self._arm_owns_station() and self.controller.state!='aborted')):
            self.record('operator_cancel',mask=mask)
            return self.controller.abort('panel_key_pressed')
        return None

    def forwarded_keys(self, mask):
        return 0 if self._arm_owns_station() else mask

    def _arm_owns_station(self):
        return self.transport_cycle is not None or (self.directory/HOLD_FILE).exists()

    def reply(self,message):
        if (message.get('type')=='MOVE' and self.controller.active
                and message.get('id')==self.controller.move_id and message.get('ok')!=1):
            self.record('firmware_rejected',message=message)
            return self.controller.abort('firmware_rejected')
        return None

    def poll(self,now):
        command=self._check_transport_hold(now)
        if command:
            return command
        if (self.transport_cycle is not None and self.controller.state=='arrived'
              and not (self.directory/HOLD_FILE).exists()):
            self.transport_cycle,self.transport_axis_zero=None,None
        command=self.controller.tick(now)
        if command:
            self.record('aborted',reason=self.controller.reason)
            return command
        self.buffer+=self.stream.read(4096)
        if len(self.buffer)>16384:
            self.buffer=b''
            return self.controller.abort('oversize_command_inbox')
        if b'\n' not in self.buffer:
            return None
        line,self.buffer=self.buffer.split(b'\n',1)
        request_id=None
        request_type=None
        try:
            if len(line)>4096:
                raise DockingError('request_too_large')
            request=json.loads(line)
            if not isinstance(request,dict):
                raise DockingError('invalid_request')
            request_id=request.get('request_id')
            request_type=request.get('cmd')
            if request.get('cmd')=='CANCEL':
                command=self.controller.abort('operator_cancel')
            elif request.get('cmd')=='PREVIEW':
                result=plan_docking(self.controller.profile,request['stage'],request['observation'],self.controller.axis,now)
                self.record('preview',request_id=request_id,plan=result)
                return None
            elif request.get('cmd')=='DOCK':
                require(not self._arm_owns_station(), 'loaded_transport_session_active')
                command=self.controller.start(request['stage'],request['observation'],now,self.capabilities,request['arm_clearance'])
                self.last_request,self.last_stage=request_id,request['stage']
                self.last_target_pulses=command['target'] if command else self.controller.axis['pos']
                self.last_origin=self.controller.axis['zero']
            elif request.get('cmd')=='TRANSPORT':
                command=self._start_transport(request,now)
            else:
                raise DockingError('unknown_request')
            self.record('accepted',request_id=request_id,state=self.controller.state,command=command)
            return command
        except (DockingError,ValueError,KeyError,TypeError,AttributeError) as error:
            if request_type=='TRANSPORT':
                self.transport_rejection=dict(request_id=request_id,reason=str(error))
            self.record('rejected',request_id=request_id,reason=str(error))
            # A bad request must never replace an in-flight target.
            return None

    def _transport_hold(self, cycle, zero, now):
        max_age=min(self.controller.profile['arm_guard_max_age_s'], 0.2)
        return load_hold(self.directory,cycle,zero,now,max_age)

    def _check_transport_hold(self, now, axis=None):
        if self.controller.active and self.transport_cycle is not None:
            try:
                self._transport_hold(self.transport_cycle, self.transport_axis_zero, now)
                if axis is not None:
                    p=self.controller.profile
                    position=axis['pos']*p['axis_sign']*p['mm_per_pulse']
                    lo,hi=p['loaded_transport']['verified_slide_interval_mm']
                    require(lo<=position<=hi, 'outside_verified_loaded_transport_interval')
            except DockingError as error:
                self.record('aborted',request_id=self.last_request,reason=str(error))
                return self.controller.abort(str(error))
        return None

    def _start_transport(self, request, now):
        profile=self.controller.profile
        transport=transport_settings(profile)
        cycle=request.get('cycle_id')
        require(isinstance(cycle,str) and bool(cycle) and self.transport_cycle is None
                and isinstance(request.get('request_id'),str) and bool(request['request_id']),
                'invalid_or_repeated_transport_cycle')
        require(self.last_stage=='pick' and self.controller.state=='arrived', 'pick_dock_not_confirmed')
        require(request.get('pick_request_id')==self.last_request, 'pick_dock_context_changed')
        axis=self.controller.axis
        require(axis is not None, 'no_axis_telemetry')
        require(axis['pos']==self.last_target_pulses and axis['zero']==self.last_origin,
                'pick_dock_position_changed')
        hold=self._transport_hold(cycle,axis['zero'],now)
        plan=plan_docking(profile,'place',request['observation'],axis,now,execute=True)
        lo,hi=transport['verified_slide_interval_mm']
        start=plan['target_x_mm']-plan['delta_mm']
        require(lo<=start<=hi and lo<=plan['target_x_mm']<=hi, 'outside_verified_loaded_transport_interval')
        command=self.controller.start('place',request['observation'],now,self.capabilities,hold)
        self.last_request,self.last_stage=request.get('request_id'),'place'
        self.last_target_pulses,self.last_origin=plan['target_pulses'],axis['zero']
        self.transport_cycle,self.transport_axis_zero=cycle,axis['zero']
        self.transport_rejection=None
        return command
