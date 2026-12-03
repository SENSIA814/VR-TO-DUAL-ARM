"""Local 100 Hz supervisor. This module never opens CAN itself."""
import math
import time
from .trajectory import Trajectory
from .stream import Stream
from .gripper import GRIPPERS
from .hand_guiding import HandGuiding


class Engine:
    def __init__(self,backend,config,emit,clock=time.monotonic,recorder=None,gravity=None):
        self.io=backend;self.config=config;self.emit=emit;self.clock=clock
        self.mode='DISABLED';self.reason='电机未使能，可规划预览';self.owned=set()
        self.hold={};self.goal=None;self.last_ping=clock();self.last_tick=None
        self.arm_started=0.;self.enabled_seen=False
        self.pending_disable=set();self.disable_retry=0.
        self.diagnostics={};self.last_result=None
        self.loop_last_ms=0.;self.loop_max_ms=0.;self.control_ticks=0
        self.recorder=recorder;self.previous_command={};self.previous_command_time=None
        self.stream=None
        self.vr_resume_token=None
        self.gravity=gravity
        self.guiding=HandGuiding(config) if config.get('command_interface')=='hand_guiding' else None
        if self.guiding and gravity is None:
            raise ValueError('Hand guiding requires gravity feedforward')
        if config.get('gravity_scale',0.) and gravity is None:
            raise ValueError('Requested gravity model is unavailable')

    def state(self):return self.io.state()

    def check(self, require_disabled=False, *, entering_vr=False):
        state=self.state();now=self.clock()
        check_bounds=self.config.get('vr_session',False) or self.stream is not None or entering_vr
        if set(state)!=set(self.config['joints']):raise ValueError('Need all 16 motors')
        for n,m in state.items():
            if now-m['time']>.18 or not m['confirmed'] or not m['bus_ok']:raise ValueError(f'{n}: feedback missing, stale or bus not ready')
            if not all(math.isfinite(m[k]) for k in ('q','v','torque')):raise ValueError(f'{n}: invalid feedback')
            if m['external']:raise ValueError(f'{n}: another CAN controller detected')
            if m['status'] not in (0,1) or (require_disabled and m['status']!=0):raise ValueError(f'{n}: motor state {m["status"]}')
            if max(m['mos_temp'],m['rotor_temp'])>=70:raise ValueError(f'{n}: motor temperature >=70 C')
            if check_bounds:
                lim=self.config['joints'][n]
                if not lim['lower']-.002<=m['q']<=lim['upper']+.002:raise ValueError(f'{n}: outside model position limits')
            stroke=GRIPPERS.get(n)
            if require_disabled and stroke and abs((m['q']-stroke.limit_open(m['q']))*stroke.ratio)>.0004:
                label='左' if '_left_' in n else '右'
                raise ValueError(f'{label}夹爪超过执行开度。请在未使能状态下轻轻合回至电机角 {math.degrees(stroke.motor_position(stroke.working_open)):+.2f}° 的闭合侧')
        return state

    def arm(self, expected):
        if self.mode!='DISABLED':raise ValueError('Disable before arming again')
        state=self.check(require_disabled=True)
        self.pending_disable.clear()
        if set(expected)!=set(state) or any(not math.isfinite(expected[n]) or
                abs((expected[n]-m['q'])*(GRIPPERS[n].ratio if n in GRIPPERS else 1.))>.01 for n,m in state.items()):
            raise ValueError('Pose changed during enable confirmation; review current pose again')
        if not self.stationary(state):raise ValueError('Support the arms and keep them still before enabling')
        if self.clock()-self.last_ping>.5:raise ValueError('PC heartbeat stale')
        self.hold=self.hold_positions(state)
        if self.guiding:
            self.guiding.reset()
        if self.gravity:
            self.gravity.evaluate(state,0.)  # Validate measured pose before the first enable frame.
        self.previous_command={};self.previous_command_time=None
        self.last_result=None;self.diagnostics={};self.loop_max_ms=0.;self.control_ticks=0
        self.emit('audit',operation='arm_requested',positions=self.hold)
        self.mode='ARMING';self.arm_started=self.clock();self.enabled_seen=False
        try:
            # Explicit user request only. Preload current-pose command at zero
            # gains before FC; never command zero/home on activation.
            for n in self.config['joints']:
                self.owned.add(n)
                self.io.command(n,self.hold[n],0.,0.)
                self.io.enable(n)
        except Exception:
            self.disable('Enable failed; disabled motors already addressed',fault=True);raise
        self.reason='正在使能并逐渐建立当前位置保持'
        if self.guiding and self.recorder:
            self.recorder.begin_guiding(self.hold)

    def start(self,goal_id,trajectory):
        if self.mode!='HOLD' or self.goal:raise ValueError('Enable and wait for HOLD before executing; only one trajectory at a time')
        state=self.check()
        if any(m['status']!=1 for m in state.values()):raise ValueError('Not all motors enabled')
        trajectory.check_start({n:m['q'] for n,m in state.items()})
        self.vr_resume_token=None
        self.emit('audit',operation='trajectory',goal=goal_id,joints=trajectory.names,duration=trajectory.duration)
        # Uncommanded arm/gripper retain their existing hold target.
        self.goal=dict(id=goal_id,path=trajectory,start=self.clock())
        if self.recorder:
            self.recorder.begin(goal_id,trajectory,self.hold,state)
        self.last_result=None;self.diagnostics={};self.loop_max_ms=0.;self.control_ticks=0
        self.mode='EXECUTING';self.reason='执行规划轨迹'

    @staticmethod
    def stationary(state):
        return all(abs(m['v']*(GRIPPERS[n].ratio if n in GRIPPERS else 1.))<=.08 for n,m in state.items())

    @staticmethod
    def hold_positions(state):
        return {n:GRIPPERS[n].limit_open(m['q']) if n in GRIPPERS else m['q'] for n,m in state.items()}

    def finish(self,status,message):
        if self.goal:
            self.last_result=dict(goal=self.goal['id'],status=status,message=message,mode='HOLD',diagnostics=self.diagnostics)
            if status=='succeeded':
                self.last_result['completion_policy']='command_timeline'
                self.last_result['accuracy_warning']=any(abs(self.diagnostics['position_errors'][n])>=self.config.get('accuracy_warning_rad',.04) for n in self.goal['path'].names)
            if self.recorder:self.recorder.finish(self.last_result)
            self.emit('audit',operation='trajectory_result',**self.last_result)
            self.emit('result',**self.last_result)
        self.goal=None;self.mode='HOLD';self.reason=message

    def stop(self,goal_id=None):
        self.vr_resume_token=None
        if self.guiding:
            raise ValueError('拖动会话请支撑双臂后失能')
        if self.stream:
            self.stop_stream('VR 已停止，保持最后指令位置');return
        if goal_id and (not self.goal or self.goal['id']!=goal_id):return
        if self.mode not in ('HOLD','EXECUTING','ARMING'):return
        state=self.check();self.hold=self.hold_positions(state)
        self.finish('canceled','已取消轨迹，保持当前位置')
        self.emit('audit',operation='stop_hold',positions=self.hold)

    def start_stream(self,token):
        if self.mode!='HOLD' or self.goal or self.stream:raise ValueError('VR requires HOLD with no trajectory')
        state=self.check(entering_vr=True)
        if any(m['status']!=1 for m in state.values()):raise ValueError('Enable motors before VR output')
        self.vr_resume_token=None
        self.stream=Stream(token,self.hold,self.config,self.clock())
        self.last_result=None;self.loop_max_ms=0.;self.control_ticks=0
        if self.recorder:self.recorder.begin_stream(token,self.hold)
        self.mode='VR';self.reason='VR 已开启；握持对应手柄控制，松开保持'
        self.emit('audit',operation='vr_start',token=token,positions=self.hold)

    def resume_stream(self,token,previous_token,feedback_time):
        if not previous_token or previous_token!=self.vr_resume_token or token==previous_token:
            raise ValueError('VR 恢复请求已过期')
        if not isinstance(feedback_time,(int,float)) or not 0<=self.clock()-feedback_time<.3:
            raise ValueError('VR 恢复请求引用的反馈已过期')
        self.start_stream(token)

    def expire_stream(self,now):
        if self.stream and now-self.stream.updated>.3:
            self.stop_stream('VR 目标断流超过 300 ms，已保持；双手松开后重新侧握可恢复',allow_regrip=True)

    def stop_stream(self,reason,*,allow_regrip=False):
        if self.stream is None and self.vr_resume_token:
            self.reason=reason
        self.vr_resume_token=self.stream.token if self.stream and allow_regrip else None
        if not self.stream:return
        self.hold=dict(self.stream.q)
        if self.recorder:self.recorder.finish(dict(goal=self.stream.token,status='stopped',mode='HOLD',message=reason,diagnostics=self.diagnostics))
        self.stream=None;self.mode='HOLD';self.reason=reason
        self.emit('audit',operation='vr_stop',reason=reason)

    def disable(self,reason='用户失能',fault=False):
        self.vr_resume_token=None
        if self.stream:
            if self.recorder:self.recorder.finish(dict(goal=self.stream.token,status='aborted',mode='FAULT' if fault else 'DISABLED',message=reason,diagnostics=self.diagnostics))
            self.stream=None
        previous=list(self.owned|self.pending_disable)
        result=(dict(goal=self.goal['id'],status='aborted',message=reason,
                     mode='FAULT' if fault else 'DISABLED',diagnostics=self.diagnostics) if self.goal else None)
        self.goal=None;errors=[]
        # Attempt every owned motor, even when a preceding bus fails.
        for _ in range(3):
            for n in previous:
                try:self.io.disable(n)
                except Exception as exc:errors.append(str(exc))
        self.owned.clear();self.mode='FAULT' if fault else 'DISABLED';self.reason=reason
        self.pending_disable=set(previous)
        if previous and self.guiding and self.recorder:
            self.recorder.end_guiding(self.mode, self.reason)
        if errors:self.reason+='; disable transmission not confirmed: '+errors[0]
        if result:
            self.last_result=result
            if self.recorder:self.recorder.finish(result)
            try:self.emit('result',**result)
            except Exception:self.reason+='; result could not be reported'
        if previous:
            try:self.emit('audit',operation='disable',reason=reason,errors=errors,diagnostics=self.diagnostics)
            except Exception:self.reason+='; disable audit could not be written'
        if fault and self.recorder:
            try:self.recorder.incident(reason,self.diagnostics)
            except Exception:pass  # Diagnostics must never prevent a disable.

    def reset(self):
        if self.owned:raise ValueError('Disable first')
        self.check(require_disabled=True);self.pending_disable.clear();self.mode='DISABLED';self.reason='故障已复位，仍未使能'

    def tick(self):
        now=self.clock()
        if self.recorder:self.recorder.poll(now)
        if self.pending_disable:
            state=self.state()
            self.pending_disable={n for n in self.pending_disable if n not in state or state[n]['status']!=0 or now-state[n]['time']>.18}
            if self.pending_disable and now-self.disable_retry>=.1:
                for n in self.pending_disable:
                    try:self.io.disable(n)
                    except Exception:pass
                self.disable_retry=now
            self.last_tick=now
            return
        if not self.owned:self.last_tick=now;return
        try:
            self.loop_last_ms=(now-self.last_tick)*1000 if self.last_tick else 0.
            self.loop_max_ms=max(self.loop_max_ms,self.loop_last_ms);self.control_ticks+=1
            if now-self.last_ping>.65:raise ValueError('PC heartbeat lost')
            if self.last_tick and now-self.last_tick>.12:raise ValueError('S600 control loop stalled >120 ms')
            self.last_tick=now
            state=self.check()
            enabled=all(m['status']==1 for m in state.values())
            if self.mode=='ARMING':
                if now-self.arm_started>.35 and not enabled:raise ValueError('Enable feedback not confirmed')
                if now-self.arm_started>=1.0 and enabled:
                    self.mode='HAND_GUIDING' if self.guiding else 'HOLD'
                    self.reason='重力拖动已就绪' if self.guiding else '已使能，保持当前位置'
            elif not enabled:raise ValueError('Motor unexpectedly disabled')
            if self.guiding:
                kp_scales,peak_speed=self.guiding.update(state,self.hold,self.mode=='HAND_GUIDING')
            self.expire_stream(now)
            desired={n:(q,0.,0.) for n,q in self.hold.items()}
            elapsed=0.
            if self.stream:
                desired=self.stream.sample(now)
            if self.goal:
                elapsed=now-self.goal['start'];path=self.goal['path'];desired.update(path.sample(elapsed))
            for n,stroke in GRIPPERS.items():
                q,v,a=desired[n]
                desired[n]=(stroke.limit_open(q),v,a)
            errors={n:desired[n][0]-state[n]['q'] for n in desired}
            worst=max(errors,key=lambda n:abs(errors[n]))
            self.diagnostics=dict(goal=self.goal['id'] if self.goal else (self.stream.token if self.stream else None),elapsed=elapsed,
                actual_positions={n:m['q'] for n,m in state.items()},actual_velocities={n:m['v'] for n,m in state.items()},
                torques={n:m['torque'] for n,m in state.items()},motor_status={n:m['status'] for n,m in state.items()},
                desired_positions={n:x[0] for n,x in desired.items()},trajectory_velocities={n:x[1] for n,x in desired.items()},
                trajectory_accelerations={n:x[2] for n,x in desired.items()},
                commanded_velocities={n:0. for n in desired},position_errors=errors,
                max_error_joint=worst,max_error_rad=abs(errors[worst]),
                loop_last_ms=self.loop_last_ms,loop_max_ms=self.loop_max_ms,control_ticks=self.control_ticks,
                heartbeat_age=now-self.last_ping)
            gain=min(1.,max(0.,(now-self.arm_started)/1.0))
            if self.guiding:
                self.diagnostics.update(arm_phase=dict(self.guiding.phase),peak_speed_rad_s=peak_speed,
                                        kp_scale=kp_scales)
            ff={}
            if self.gravity:
                model_nm,ff=self.gravity.evaluate(state,gain if enabled else 0.)
                self.diagnostics.update(gravity_model_nm=model_nm,torque_ff_nm=ff,
                                        gravity_scale=self.gravity.scale,gravity_ramp=gain if enabled else 0.)
            batch_start=self.clock();transmissions={}
            for n,(q,v,a) in desired.items():
                if self.guiding and n in kp_scales:
                    # The original MIT command uses q=0 with exactly zero stiffness during drag.
                    target=q if kp_scales[n] else 0.
                    transmissions[n]=self.io.command(n,target,0.,gain,torque_ff=ff[n],kp_scale=kp_scales[n])
                elif n in ff:
                    transmissions[n]=self.io.command(n,q,0.,gain,torque_ff=ff[n])
                else:
                    transmissions[n]=self.io.command(n,q,0.,gain)
            batch_ms=(self.clock()-batch_start)*1000
            steps={n:desired[n][0]-self.previous_command.get(n,desired[n][0]) for n in desired}
            self.diagnostics.update(can_send_batch_ms=batch_ms,
                max_command_step_rad=max(map(abs,steps.values())),
                max_feedback_age_ms=max((now-m['time'])*1000 for m in state.values()))
            if self.recorder:
                self.recorder.sample(now,self.mode,self.diagnostics['goal'],elapsed,
                    state,desired,steps,transmissions,gain,self.diagnostics,
                    self.io.metrics() if hasattr(self.io,'metrics') else {})
            self.previous_command={n:x[0] for n,x in desired.items()};self.previous_command_time=now
            # Completion means the full command timeline was SENT. Residual
            # accuracy is observational, not an action failure or a 3 s wait.
            # Terminal commands precede success; a failed CAN send cannot win.
            if self.goal and elapsed>=path.duration:
                self.hold.update({n:desired[n][0] for n in path.names})
                goal_worst=max(path.names,key=lambda n:abs(errors[n]))
                label=('左' if '_left_' in goal_worst else '右')+('夹爪' if 'finger' in goal_worst else 'J'+goal_worst[-1])
                self.finish('succeeded',f'轨迹指令发送完成，继续保持末点目标。\n末点误差仅记录：{label} {math.degrees(errors[goal_worst]):+.2f}°；不作精度到位判定。')
        except Exception as exc:self.disable(str(exc),fault=True)
