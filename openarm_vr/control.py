"""Relative-grip teleoperation with local Pinocchio IK and MoveIt scene checks.

The headset supplies poses only. Actual motor enable remains an operator action.
Every output candidate is checked against the independent MoveIt scene.
"""
import json
import math
from pathlib import Path
import threading
import time

import numpy as np
import pinocchio as pin
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import SetBool
from moveit_msgs.msg import DisplayRobotState
from moveit_msgs.srv import GetStateValidity
from openarm_live_pc.model import PinocchioModel
from openarm_motion.gripper import GRIPPERS
from openarm_vr.preview_ik import PreviewIK
from openarm_vr.recovery import ClutchRecovery
from openarm_vr.startup_pose import READY

ROOT=Path(__file__).resolve().parent
WORK=ROOT.parent
# Leave time to issue a stationary command if a scene query is slow.
LIVE_SCENE_BUDGET_S = 0.1


def controllers(data):
    result={}
    for d in data.get('devices',[]):
        side=d.get('handedness')
        if d.get('role')!='controller' or side not in ('left','right'):continue
        p=d.get('gripPose');buttons=(d.get('gamepad') or {}).get('buttons',[])
        if not p or len(buttons)<2:continue
        xyz=np.array([p['position'][k] for k in ['x','y','z']],dtype=float)
        xyzw=np.array([p['orientation'][k] for k in ['x','y','z','w']],dtype=float)
        if not np.all(np.isfinite(xyz)) or not np.all(np.isfinite(xyzw)) or np.linalg.norm(xyz)>10 or not .5<np.linalg.norm(xyzw)<1.5:raise ValueError('手柄位姿无效')
        trigger=float(buttons[0].get('value',0))
        if not math.isfinite(trigger) or not 0<=trigger<=1:raise ValueError('手柄扳机数据无效')
        rotation=pin.Quaternion(xyzw/np.linalg.norm(xyzw)).matrix()
        result[side]=dict(pose=pin.SE3(rotation,xyz),grip=bool(buttons[1].get('pressed')),trigger=trigger)
        if side=='right':
            # PICO 4 Ultra WebXR layout: index 4 is A on the right controller.
            pressed=buttons[4].get('pressed') if len(buttons)>4 else None
            result[side]['a_pressed']=pressed if isinstance(pressed,bool) else None
    return result


def relative_pose(current,reference,robot_reference,scale=1.):
    return pin.SE3(current.rotation@reference.rotation.T@robot_reference.rotation,
                   robot_reference.translation+scale*(current.translation-reference.translation))


class Controller(Node):
    def __init__(self):
        super().__init__('openarm_vr_control');self.group=ReentrantCallbackGroup()
        self.config=json.loads((WORK/'openarm_motion_pc/log/settings.json').read_text())
        self.model=PinocchioModel((WORK/'openarm_motion_pc/log/robot.urdf').read_text())
        self.preview_ik=PreviewIK(self.model,self.config)
        self.preview_positions=None
        self.last_ghost_time=0.
        self.robot={};self.robot_received=0.;self.input={};self.input_received=0.
        self.right_a_pressed=None
        self.preview_return_stamp=None
        self.enabled=False;self.refs={};self.was_live=False;self.pending_release={'left','right'}
        self.recovery=ClutchRecovery()
        self.held_fingers=set()
        self.message='等待 VR 手柄';self.error='';self.iterations=0;self.ik_ms=0.;self.check_ms=0.
        self.output_sequence=0
        self.generation=0;self.lock=threading.RLock();self.running=True;self.last_log=0.
        self.validity=self.create_client(GetStateValidity,'/openarm/check_state_validity',callback_group=self.group)
        self.output=self.create_client(SetBool,'/openarm/vr/output',callback_group=self.group)
        self.target=self.create_publisher(String,'/openarm/vr/target',1)
        self.return_ready=self.create_publisher(String,'/openarm/vr/return_ready',1)
        self.preview=self.create_publisher(String,'/openarm/vr/preview',1)
        self.ghost=self.create_publisher(DisplayRobotState,'/openarm/vr/robot_state',1)
        self.status=self.create_publisher(String,'/openarm/vr/status',10)
        self.input_group=MutuallyExclusiveCallbackGroup()
        self.create_subscription(String,'/openarm/vr/input',self.on_input,1,callback_group=self.input_group)
        self.create_subscription(String,'/openarm/motion_status',self.on_robot,10,callback_group=self.group)
        self.create_service(SetBool,'/openarm/vr/enable',self.enable,callback_group=self.group)
        # The status file has one writer even when the disk is slow for a tick.
        self.status_group=MutuallyExclusiveCallbackGroup()
        self.create_timer(.1,self.publish_status,callback_group=self.status_group)
        self.thread=threading.Thread(target=self.loop,daemon=True);self.thread.start()

    def on_input(self,msg):
        try:
            data=json.loads(msg.data)
            stamp=data['received_monotonic'];now=time.monotonic()
            gap=stamp-self.input_received
            if not 0<=now-stamp<.2 or gap<=0:return
            if gap<.2 and self.input and data['sequence']<=self.input['sequence']:return
            hands=controllers(data)
            pressed=hands.get('right',{}).get('a_pressed')
            rising=gap<.2 and self.right_a_pressed is False and pressed is True
            self.right_a_pressed=pressed
            self.input=data;self.input_received=stamp
            robot=self.robot
            if not rising or not robot.get('live') or not 0<=now-self.robot_received<.3:return
            mode=robot.get('mode')
            if mode=='DISABLED' and robot.get('simulation'):
                self.preview_return_stamp=stamp
            elif mode in ('VR','HOLD') and isinstance(robot.get('epoch'),int):
                token=robot.get('vr_token' if mode=='VR' else 'vr_resume_token')
                if mode=='VR' and not token:return
                self.return_ready.publish(String(data=json.dumps(dict(
                    monotonic=stamp,mode=mode,vr_token=token,epoch=robot['epoch']))))
                if mode=='HOLD' and robot.get('simulation'):
                    self.preview_return_stamp=stamp
        except Exception as exc:
            self.right_a_pressed=None
            self.error=str(exc)

    def on_robot(self,msg):self.robot=json.loads(msg.data);self.robot_received=time.monotonic()

    def call(self,client,request,timeout=.15):
        if not client.service_is_ready():raise RuntimeError('等待 MoveIt / S600 服务')
        future=client.call_async(request);done=threading.Event();future.add_done_callback(lambda _:done.set())
        if not done.wait(timeout):
            client.remove_pending_request(future);raise TimeoutError('服务响应超时')
        return future.result()

    def enable(self,request,response):
        try:
            with self.lock:
                self.generation+=1;self.enabled=False;self.refs={};self.pending_release={'left','right'}
                self.recovery=ClutchRecovery();self.held_fingers.clear()
                generation=self.generation
            if request.data:
                hands=controllers(self.input)
                if time.monotonic()-self.input_received>.2 or len(hands)!=2:raise ValueError('先进入 VR，确认左右手柄均有反馈')
                if any(d['grip'] or d['trigger']>.05 for d in hands.values()):raise ValueError('先松开两侧握持键和扳机，再开启 VR')
                if not self.robot.get('live') or self.robot.get('mode')!='HOLD':raise ValueError('先点击使能并等待 HOLD')
            reply=self.call(self.output,SetBool.Request(data=request.data),timeout=4.)
            if not reply.success:raise ValueError(reply.message)
            with self.lock:
                if self.generation!=generation:raise ValueError('VR 操作已被后续请求取代')
                self.enabled=request.data
            response.success=True;response.message=reply.message
        except Exception as exc:response.success=False;response.message=str(exc)
        return response

    def valid(self,positions,timeout=.15):
        req=GetStateValidity.Request();req.robot_state.joint_state.name=list(positions)
        req.robot_state.joint_state.position=list(positions.values())
        reply=self.call(self.validity,req,timeout=timeout)
        if not reply.valid:
            pairs=sorted({c.contact_body_1+' / '+c.contact_body_2 for c in reply.contacts})
            raise ValueError('碰撞或限位，保持：'+('；'.join(pairs) if pairs else '当前目标未通过场景检查'))

    def publish_preview(self, positions):
        self.last_ghost_time=time.monotonic()
        self.preview.publish(String(data=json.dumps(dict(monotonic=self.last_ghost_time,positions=positions))))
        ghost=DisplayRobotState()
        ghost.state.joint_state.name=list(positions)
        ghost.state.joint_state.position=list(positions.values())
        self.ghost.publish(ghost)

    def check_path(self, candidate, origins, deadline=None):
        samples=[candidate]
        for origin in origins:
            if origin!=candidate:
                samples.append({n:(origin[n]+candidate[n])/2 for n in candidate})
        for sample in samples:
            if deadline is None:
                self.valid(sample)
                continue
            remaining=deadline-time.monotonic()
            if remaining<=0:raise TimeoutError('场景检查超过本帧时间预算')
            self.valid(sample,timeout=remaining)

    def check_preview(self, base, candidate, active, errors):
        if base==candidate:
            return candidate,active
        try:
            self.check_path(candidate,[base])
            return candidate,active
        except ValueError as exc:
            errors.append(str(exc))
        # A colliding arm can hold while an independently commanded finger or
        # the other arm moves. Check each accepted addition in the whole scene.
        accepted=dict(base)
        groups=[[n] for n in self.config['gripper_names']]
        names=self.config['arm_names']
        for group in groups+[names[:7],names[7:]]:
            update={n:candidate[n] for n in group if candidate[n]!=base[n]}
            if not update:continue
            trial={**accepted,**update}
            try:
                self.check_path(trial,[base])
            except ValueError:
                continue
            accepted=trial
        return accepted,[n for n in active if accepted[n]==candidate[n]]

    def step(self):
        now=time.monotonic();robot=self.robot;data=self.input
        feedback_time=self.robot_received
        if not robot.get('live') or now-feedback_time>.3:raise RuntimeError('等待机械臂实时反馈')
        actual=robot['positions'];live=self.enabled and robot.get('mode')=='VR'
        if live:
            token=robot.get('vr_token')
            if token and token!=self.recovery.token:
                if self.recovery.token is not None:
                    if token!=self.recovery.requested:
                        self.enabled=False
                        self.message='VR 会话已更换，请重新开启跟随'
                        return
                    # The new session starts at the board's held joints. Anchor
                    # the current hand poses there; open fingers hold until touched.
                    self.pending_release.clear()
                    self.refs={}
                    self.held_fingers={'left','right'}
                self.recovery=ClutchRecovery()
                self.recovery.token=token
        elif self.enabled and self.recovery.pending(robot):
            self.was_live=False
            self.refs={}
            self.pending_release={'left','right'}
            self.message='目标断流，已保持。松开双侧握键和扳机，再握住一侧继续'
            self.error=''
            if data and 0<=now-data['received_monotonic']<.15:
                resume=self.recovery.gesture(controllers(data),data['received_monotonic'])
                if resume:self.target.publish(String(data=json.dumps(resume)))
            else:self.recovery.neutral_seen=False
            if now-self.last_ghost_time>=.1:
                self.publish_preview((robot.get('diagnostics') or {}).get('desired_positions') or actual)
            return
        elif self.enabled and self.recovery.token is not None:
            self.enabled=False;self.recovery=ClutchRecovery()
        if self.enabled and robot.get('mode') not in ('VR','HOLD'):
            self.enabled=False;live=False
        simulation=bool(robot.get('simulation'))
        simulated_preview=simulation and not live and robot.get('mode') in ('DISABLED','HOLD')
        preview_return=self.preview_return_stamp
        self.preview_return_stamp=None
        if simulated_preview:
            if self.preview_positions is None:
                self.preview_positions=dict(actual)
                self.refs={}
            if preview_return is not None and 0<=now-preview_return<.2:
                # In enabled simulation the trajectory owns the return. Show
                # its measured start even when the virtual arm is already ready.
                if robot['mode']=='HOLD':
                    pose=dict(actual)
                    self.message='曲肘回位，显示模拟器反馈'
                else:
                    pose={**self.preview_positions,**READY}
                    self.valid(pose)
                    self.message='双臂预览已回到曲肘初始位'
                self.refs.clear()
                self.pending_release={'left','right'}
                self.preview_positions=pose
                self.publish_preview(pose)
                self.error=''
                return
        elif self.preview_positions is not None:
            self.preview_positions=None
            self.refs={}
        if robot['mode']=='EXECUTING':
            self.was_live=False
            self.refs.clear()
            self.pending_release={'left','right'}
            if now-self.last_ghost_time>=.05:
                self.publish_preview(actual)
            self.message='双臂执行轨迹中，显示实测姿态'
            self.error=''
            return
        if not data or now-data['received_monotonic']>.2:
            self.refs={};self.pending_release={'left','right'}
            self.message='等待手柄输入，保持当前位置';self.error=''
            if simulated_preview and now-self.last_ghost_time>=.1:
                self.publish_preview(self.preview_positions)
            return
        hands=controllers(data);generation=self.generation
        if live and not hands:
            self.refs={};self.pending_release={'left','right'}
            self.message='等待有效手柄，保持当前位置';self.error=''
            return
        command=(robot.get('diagnostics') or {}).get('desired_positions') or actual
        base=dict(self.preview_positions if simulated_preview else command if live else actual)
        if live!=self.was_live:
            self.refs={};self.was_live=live
        candidate=dict(base);active=[];errors=[];poses=None
        for side in ['left','right']:
            hand=hands.get(side)
            if hand is None:
                self.refs.pop(side,None)
                self.pending_release.add(side)
                continue
            finger=f'openarm_{side}_finger_joint1'
            goal=hand['trigger']*GRIPPERS[finger].working_open
            if hand['trigger']>.05:self.held_fingers.discard(side)
            if not live or side not in self.held_fingers:
                candidate[finger]=base[finger]+max(-.12,min(.12,goal-base[finger])) if live else goal
                active.append(finger)
            if not hand['grip']:
                self.refs.pop(side,None)
                self.pending_release.discard(side)
                continue
            if side in self.pending_release:continue
            if side not in self.refs:
                if poses is None:poses=self.model.fk(base)
                self.refs[side]=(hand['pose'],poses[f'openarm_{side}_ee_base_link'])
            desired=relative_pose(hand['pose'],*self.refs[side])
            try:
                # On hardware, base is the last filtered position reported by
                # the S600, so a rejected solution cannot become the next seed.
                solved=self.preview_ik.solve(side,desired,base)
                if simulated_preview:
                    candidate.update(solved)
                else:
                    delta=max(abs(v-base[n]) for n,v in solved.items())
                    fraction=min(1.,.12/max(delta,1e-9))
                    for n,v in solved.items():candidate[n]=base[n]+fraction*(v-base[n])
                active.extend(solved)
            except Exception as exc:errors.append(str(exc))
        self.ik_ms=(time.monotonic()-now)*1000;check_started=time.monotonic()
        if simulated_preview:
            candidate,active=self.check_preview(base,candidate,active,errors)
        elif active:
            origins=[actual] if actual==base else [actual,base]
            if live:
                try:
                    self.check_path(candidate,origins,deadline=check_started+LIVE_SCENE_BUDGET_S)
                except (TimeoutError,ValueError,RuntimeError) as exc:
                    # Empty active freezes all axes at the board's own filtered
                    # positions. Never put a rejected target on the output.
                    candidate=dict(base);active=[]
                    errors.append('本帧保持，MoveIt 场景检查：'+str(exc))
            else:
                self.check_path(candidate,origins)
        self.check_ms=(time.monotonic()-check_started)*1000
        finished=time.monotonic()
        if generation!=self.generation or finished-data['received_monotonic']>.2:return
        if live and (not self.enabled or not self.robot.get('live') or self.robot.get('mode')!='VR'
                     or finished-feedback_time>.3 or not robot.get('vr_token')
                     or self.robot.get('vr_token')!=robot['vr_token']):
            return
        if live and self.input is not data:
            current=controllers(self.input)
            if not current:return
            # A grip may have been released while MoveIt checked the path.
            # Hold the whole frame: combining parts of two states would need
            # a new whole-robot scene check.
            released=any(side not in current or (hand['grip'] and not current[side]['grip'])
                         for side,hand in hands.items())
            if released:
                candidate=dict(base);active=[]
        if simulated_preview:self.preview_positions=candidate
        self.publish_preview(candidate)
        if live:
            self.output_sequence+=1
            self.target.publish(String(data=json.dumps(dict(monotonic=time.monotonic(),token=robot.get('vr_token'),
                sequence=self.output_sequence,positions=candidate,active=active))))
        self.message='；'.join(errors) if errors else ('VR 跟随已开启' if live else '预览中 · 侧握拖动手臂，食指控制夹爪')
        self.error='';self.iterations+=1
        if time.monotonic()-self.last_log>.05:
            with (ROOT/'log/targets.jsonl').open('a') as f:
                f.write(json.dumps(dict(time=time.time(),live=live,sequence=data['sequence'],active=active,
                    positions=candidate,ik_ms=self.ik_ms,check_ms=self.check_ms,message=self.message),ensure_ascii=False)+'\n')
            self.last_log=time.monotonic()

    def loop(self):
        while self.running:
            start=time.monotonic()
            try:
                with self.lock:self.step()
            except Exception as exc:self.error=str(exc)
            time.sleep(max(.002,.025-(time.monotonic()-start)))

    def publish_status(self):
        try:hands=controllers(self.input)
        except Exception:hands={}
        now=time.monotonic();connected=now-self.input_received<.2
        report=dict(time=time.time(),connected=connected,age_ms=(now-self.input_received)*1000 if self.input_received else None,
            resume_pending=self.enabled and self.recovery.pending(self.robot),
            enabled=self.enabled,robot_mode=self.robot.get('mode','DISCONNECTED'),simulation=self.robot.get('simulation'),
            message=self.error or self.message,grips={s:d['grip'] for s,d in hands.items()},
            triggers={s:d['trigger'] for s,d in hands.items()},frames=self.input.get('sequence',0),iterations=self.iterations,
            ik_ms=self.ik_ms,check_ms=self.check_ms,
            ready=connected and len(hands)==2 and not any(d['grip'] or d['trigger']>.05 for d in hands.values()) and self.robot.get('mode')=='HOLD')
        self.status.publish(String(data=json.dumps(report,ensure_ascii=False)))
        p=ROOT/'log/control.json';tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(report,ensure_ascii=False,indent=2));tmp.replace(p)


def main():
    rclpy.init();node=Controller();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.running=False;node.thread.join(timeout=1.)
        # S600's independent stream watchdog freezes the last command if this
        # process disappears. The existing SSH motor watchdog is unchanged.
        executor.shutdown(timeout_sec=1.);node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
