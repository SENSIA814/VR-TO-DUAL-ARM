"""One operator-confirmed move to the archived dual-arm ready posture."""
import json
import math
import time

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.duration import Duration
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint


# Both cartesian_ready_q_openarm*.json files use the same model angles.
READY = {f'openarm_{side}_joint{i}': math.pi / 2 if i == 4 else 0.
         for side in ('left', 'right') for i in range(1, 8)}
TOLERANCE = math.radians(2.)


def max_error(q):
    return max(abs(q[n] - target) for n, target in READY.items())


def ready_goal(q, joints):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(READY)
    # Peak derivatives of the zero-end-velocity/acceleration quintic are
    # 1.875 * distance / T and (10/sqrt(3)) * distance / T**2.
    duration = 1.
    for n, target in READY.items():
        distance = abs(target - q[n])
        vmax = min(math.radians(30.), joints[n]['planning_velocity'])
        amax = joints[n]['planning_acceleration']
        duration = max(duration, 1.875 * distance / vmax,
                       math.sqrt((10 / math.sqrt(3)) * distance / amax))
    for seconds, pose in ((0., q), (duration, READY)):
        point = JointTrajectoryPoint()
        point.time_from_start = Duration(seconds=seconds).to_msg()
        point.positions = [float(pose[n]) for n in READY]
        point.velocities = [0.] * len(READY)
        point.accelerations = [0.] * len(READY)
        goal.trajectory.points.append(point)
    return goal


class StartupPose:
    def __init__(self, node, settings, notify):
        self.joints = settings['joints']
        self.notify = notify
        self.action = ActionClient(node, FollowJointTrajectory,
                                   '/both_arms_joint_trajectory_controller/follow_joint_trajectory')
        self.snapshot = {}
        self.phase = ''
        self.generation = 0
        self.handle = None
        self.service_future = None
        self.pause_requested_at = 0.
        self.deadline = 0.
        self.saw_enabled = False
        node.create_subscription(String, '/openarm/motion_status', self.feedback, 1)

    def feedback(self, msg):
        self.snapshot = json.loads(msg.data)
        mode = self.snapshot['mode']
        if self.phase and mode in ('ARMING','HOLD','EXECUTING','VR'):
            self.saw_enabled = True
        if self.phase and (not self.snapshot.get('live') or mode in ('FAULT', 'DISCONNECTED')
                           or (mode == 'DISABLED' and (self.saw_enabled or self.phase != 'arming'))
                           or (mode == 'EXECUTING' and self.phase in ('arming', 'pausing', 'wait_hold'))
                           or (mode == 'ARMING' and self.phase == 'pausing')
                           or (mode == 'VR' and self.phase != 'pausing')):
            self.cancel('曲肘准备已停止，当前状态 ' + mode)

    def begin(self, arm_future):
        self.cancel()
        self.service_future = arm_future
        self.saw_enabled = arm_future is None
        self.phase = 'arming' if arm_future is not None else 'wait_hold'
        self.deadline = time.monotonic() + 6.
        self.notify('等待双臂使能保持，随后执行曲肘准备动作')

    def begin_return(self, stop_future):
        if self.phase:
            return
        now = time.time()
        mode = self.snapshot.get('mode')
        if (not self.snapshot.get('live') or not 0 <= now - self.snapshot.get('time', 0.) < .5
                or mode not in ('VR', 'HOLD') or (stop_future is None and mode != 'HOLD')):
            self.notify('曲肘回位需要实时的 VR 或 HOLD 状态，VR 跟随须先暂停')
            return
        self.cancel()
        self.saw_enabled = True
        self.service_future = stop_future
        self.pause_requested_at = now
        self.phase = 'pausing' if stop_future is not None else 'wait_hold'
        self.deadline = time.monotonic() + 6.
        self.notify('等待暂停 VR 跟随并确认 HOLD' if stop_future is not None else '准备从当前位置曲肘回位')

    def cancel(self, message=''):
        self.generation += 1
        self.phase = ''
        if self.handle is not None:
            self.handle.cancel_goal_async()
        self.handle = None
        self.service_future = None
        if message:
            self.notify(message)

    def paused_hold(self, state):
        return state['mode'] == 'HOLD' and state['time'] >= self.pause_requested_at

    def tick(self):
        if not self.phase:
            return
        if time.monotonic() > self.deadline:
            self.cancel('曲肘准备超时；请检查实测姿态和面板状态')
            return
        state = self.snapshot
        if not state.get('live') or not 0 <= time.time() - state['time'] < .5:
            self.cancel('曲肘准备已停止，实时反馈过期')
            return
        if self.phase in ('arming', 'pausing'):
            if not self.service_future.done():
                return
            try:
                reply = self.service_future.result()
                if not reply.success:
                    raise RuntimeError(reply.message)
            except Exception as exc:
                operation = '暂停 VR 跟随' if self.phase == 'pausing' else '使能'
                self.cancel(f'{operation}未完成：{exc}')
                return
            # The S600 snapshot can trail the service reply.
            if self.phase == 'pausing':
                if not self.paused_hold(state):
                    return
            elif state['mode'] == 'DISABLED':
                return
            self.service_future = None
            self.phase = 'wait_hold'
        if state['mode'] != 'HOLD':
            return
        if self.phase == 'settling' and max_error(state['positions']) <= TOLERANCE:
            self.phase = ''
            self.notify('双臂已到曲肘预备姿态，可以开启 VR 跟随')
        if self.phase != 'wait_hold':
            return
        # Pausing VR holds its last command. The encoder can pass through
        # READY while that command is still pulling the arm elsewhere.
        held = (state.get('diagnostics') or {}).get('desired_positions') or state['positions']
        if max_error(state['positions']) <= TOLERANCE and max_error(held) <= TOLERANCE:
            self.phase = ''
            self.notify('双臂已在曲肘预备姿态，可以开启 VR 跟随')
            return
        if not self.action.server_is_ready():
            self.cancel('双臂轨迹执行器未就绪')
            return
        self.phase = 'moving'
        goal = ready_goal(state['positions'], self.joints)
        duration = Duration.from_msg(goal.trajectory.points[-1].time_from_start).nanoseconds / 1e9
        self.deadline = time.monotonic() + duration + 12.  # Scene preflight and encoder settling.
        generation = self.generation
        future = self.action.send_goal_async(goal)
        future.add_done_callback(lambda f: self.accepted(f, generation))
        self.notify('正在校验并执行双臂曲肘轨迹')

    def accepted(self, future, generation):
        try:
            handle = future.result()
            if generation != self.generation:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                raise RuntimeError('执行器拒绝了起点或轨迹')
            self.handle = handle
            handle.get_result_async().add_done_callback(lambda f: self.finished(f, generation))
        except Exception as exc:
            if generation == self.generation:
                self.cancel(f'曲肘准备未执行：{exc}')

    def finished(self, future, generation):
        if generation != self.generation:
            return
        self.handle = None
        try:
            reply = future.result()
            if reply.status != GoalStatus.STATUS_SUCCEEDED or reply.result.error_code != 0:
                raise RuntimeError(reply.result.error_string or f'动作状态 {reply.status}')
            self.phase = 'settling'
        except Exception as exc:
            self.cancel(f'曲肘准备未完成：{exc}')
