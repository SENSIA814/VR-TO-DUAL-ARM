"""Bounded 100 Hz RAM capture; gzip/file IO happens on a separate worker.

Socket send timestamps measure userspace submission, NOT physical CAN delivery.
Feedback timestamps likewise describe socket draining, not a hardware clock.
No log failure changes the motor mode or delays a command awaiting disk IO.
"""
from collections import deque
import gzip
import json
from pathlib import Path
import queue
import re
import threading
import time
import uuid


class TraceRecorder:
    def __init__(self,folder,config,emit,clock=time.monotonic,simulation=False):
        self.folder=Path(folder);self.config=config;self.emit=emit;self.clock=clock
        self.simulation=simulation
        self.names=list(config['joints']);self.history=deque(maxlen=200)
        self.active=None;self.error='';self.jobs=queue.Queue(maxsize=4)
        self.worker=threading.Thread(target=self._write,daemon=True);self.worker.start()

    def begin(self,goal,path,hold,state):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,100}',goal):
            self.error='Invalid trace id';return
        self._archive('next_goal')
        trajectory=dict(joint_names=path.names,points=[dict(time=t,positions=p[0],velocities=p[1],accelerations=p[2]) for t,p in zip(path.times,path.points)])
        self.active=dict(header=dict(type='header',schema=1,goal=goal,time=time.time(),simulation=self.simulation,
            monotonic=self.clock(),joint_names=self.names,config=self.config,trajectory=trajectory,
            previous_hold=dict(hold),measured_start={n:m['q'] for n,m in state.items()},
            hardware={n:{k:m[k] for k in ('bus','motor_id','limits') if k in m} for n,m in state.items()},
            handover_delta={n:path.points[0][0][i]-hold[n] for i,n in enumerate(path.names)},
            timing_source='userspace monotonic; send completion is not wire delivery',
            sample_fields='q/v/torque/status/feedback_age_ms/feedback_seq/target_q/path_v/path_a/command_step/payload/send_offset_ms/send_us use joint_names order'),
            samples=list(self.history),dropped=0,result=None,until=None)

    def sample(self,now,mode,goal,elapsed,state,desired,steps,transmissions,gain,diagnostic,buses):
        tx=[transmissions.get(n) or {} for n in self.names]
        row=dict(type='sample',monotonic=now,mode=mode,goal=goal,elapsed=elapsed,
            q=[state[n]['q'] for n in self.names],v=[state[n]['v'] for n in self.names],
            torque=[state[n]['torque'] for n in self.names],status=[state[n]['status'] for n in self.names],
            feedback_age_ms=[(now-state[n]['time'])*1000 for n in self.names],
            feedback_seq=[state[n].get('feedback_sequence') for n in self.names],
            target_q=[desired[n][0] for n in self.names],path_v=[desired[n][1] for n in self.names],
            path_a=[desired[n][2] for n in self.names],command_v=0.,gain=gain,
            command_step=[steps[n] for n in self.names],payload=[t.get('payload') for t in tx],
            send_offset_ms=[(t['sent']-now)*1000 if 'sent' in t else None for t in tx],
            send_us=[t.get('send_us') for t in tx],buses=buses,
            loop_ms=diagnostic['loop_last_ms'],send_batch_ms=diagnostic['can_send_batch_ms'],
            heartbeat_age=diagnostic['heartbeat_age'])
        if 'gravity_model_nm' in diagnostic:
            # Same joint_names order as q and torque; fingers receive zero FF.
            row['gravity_model_nm']=[diagnostic['gravity_model_nm'].get(n,0.) for n in self.names]
            row['torque_ff_nm']=[diagnostic['torque_ff_nm'].get(n,0.) for n in self.names]
            row['gravity_ramp']=diagnostic['gravity_ramp']
        if 'arm_phase' in diagnostic:
            row['arm_phase']=diagnostic['arm_phase']
            row['peak_speed_rad_s']=diagnostic['peak_speed_rad_s']
            row['kp_scale']=[diagnostic['kp_scale'].get(n,1.) for n in self.names]
        self.history.append(row)
        if self.active:
            if len(self.active['samples'])<13000:self.active['samples'].append(row)
            else:self.active['dropped']+=1
            if self.active['header'].get('kind')=='vr' and len(self.active['samples'])>=3200:
                token=self.active['header']['session'];self._archive('vr_30s_chunk')
                self.begin_stream(token,{n:desired[n][0] for n in self.names})
            elif self.active['header'].get('kind')=='hand_guiding' and len(self.active['samples'])>=3000:
                session=self.active['header']['session']
                self._archive('hand_guiding_chunk')
                self.begin_guiding({n:desired[n][0] for n in self.names},session)

    def begin_guiding(self,positions,session=None):
        self._archive('new_hand_guiding_session')
        self.active=dict(header=dict(type='header',schema=1,kind='hand_guiding',
            session=session or uuid.uuid4().hex,goal='drag_'+uuid.uuid4().hex,
            simulation=self.simulation,time=time.time(),monotonic=self.clock(),
            joint_names=self.names,config=self.config,initial_command=dict(positions)),
            samples=[],dropped=0,result=None,until=None)

    def end_guiding(self,mode,reason):
        if self.active and self.active['header'].get('kind')=='hand_guiding':
            self.active['result']=dict(mode=mode,message=reason)
            self._archive('hand_guiding_end')

    def begin_stream(self,token,positions):
        self._archive('new_vr_session')
        self.active=dict(header=dict(type='header',schema=1,kind='vr',session=token,
            goal='vr_'+uuid.uuid4().hex,simulation=self.simulation,time=time.time(),monotonic=self.clock(),
            joint_names=self.names,config=self.config,initial_command=dict(positions)),
            samples=list(self.history),dropped=0,result=None,until=None)

    def finish(self,result):
        if self.active and self.active['result'] is None:
            self.active['result']=result;self.active['until']=self.clock()+1.

    def incident(self,reason,diagnostics):
        # Capture faults in HOLD too, including faults long after an action
        # finished. The rolling two seconds never require filesystem writes.
        self._archive('fault_during_tail')
        goal='fault_'+uuid.uuid4().hex
        self.active=dict(header=dict(type='header',schema=1,kind='fault',goal=goal,
            time=time.time(),monotonic=self.clock(),joint_names=self.names,config=self.config,simulation=self.simulation),
            samples=list(self.history),dropped=0,until=None,
            result=dict(status='aborted',mode='FAULT',message=reason,diagnostics=diagnostics))
        self._archive('fault')

    def poll(self,now):
        if self.active and self.active['until'] is not None and now>=self.active['until']:
            self._archive('post_goal_1s')

    def status(self):
        return dict(recording=self.active['header']['goal'] if self.active else None,
            samples=len(self.active['samples']) if self.active else 0,error=self.error)

    def _archive(self,reason):
        if self.active is None:return
        record=self.active;self.active=None
        record['closed']=reason
        try:self.jobs.put_nowait(record)
        except queue.Full:
            self.error='Trace writer backlog; capture could not be saved'
            self.emit('trace_ready',goal=record['header']['goal'],ok=False,error=self.error)

    def _write(self):
        while True:
            record=self.jobs.get()
            if record is None:return
            goal=record['header']['goal'];filename=goal+'.jsonl.gz'
            try:
                self.folder.mkdir(parents=True,exist_ok=True)
                final=self.folder/filename;temp=final.with_suffix('.tmp')
                with gzip.open(temp,'wt',encoding='utf-8',compresslevel=1) as stream:
                    for row in [record['header'],*record['samples'],dict(type='footer',
                            result=record['result'],samples=len(record['samples']),dropped=record['dropped'],closed=record['closed'])]:
                        stream.write(json.dumps(row,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n')
                temp.replace(final)
                self.emit('trace_ready',goal=goal,ok=True,filename=filename,
                    samples=len(record['samples']),dropped=record['dropped'],bytes=final.stat().st_size)
            except Exception as exc:
                self.error=str(exc);self.emit('trace_ready',goal=goal,ok=False,error=self.error)

    def close(self):
        self._archive('session_closed')
        try:self.jobs.put(None,timeout=2.)
        except queue.Full:return
        self.worker.join(timeout=3.)
