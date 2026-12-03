"""Submit one MoveIt plan-and-execute goal at a time from the operator panel."""
import time

from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient

from openarm_motion_pc.teach_planning import plannable_points


def fresh(state):
    return bool(state and state.get('live') and state.get('connected', True)
                and 0 <= time.time() - state.get('time', 0) < .5)


def joint_goal(names, positions):
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = 'both_arms'
    req.num_planning_attempts = 3
    req.allowed_planning_time = 5.
    req.max_velocity_scaling_factor = req.max_acceleration_scaling_factor = 1.
    # An empty diff uses MoveIt's current measured state, including the grippers.
    req.start_state.is_diff = True
    req.goal_constraints = [Constraints(joint_constraints=[
        JointConstraint(joint_name=n, position=float(positions[n]), tolerance_above=1.e-4,
                        tolerance_below=1.e-4, weight=1.) for n in names])]
    goal.planning_options.plan_only = False
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    return goal


class KeypointSequence:
    def __init__(self, node, arm_names, notify, on_completed):
        self.action = ActionClient(node, MoveGroup, '/move_action')
        self.arm_names = arm_names
        self.notify = notify
        self.on_completed = on_completed
        self.number = None
        self.generation = 0
        self.handle = None
        self.wait_since = None

    @property
    def active(self):
        return self.number is not None

    def start_one(self, number, point, state):
        if self.active:
            raise ValueError(f'关键点 {self.number} 正在执行')
        if not fresh(state) or state.get('mode') != 'HOLD':
            raise ValueError('需要新鲜反馈并处于 HOLD')
        _, errors = plannable_points({number: point})
        if errors:
            raise ValueError(f'关键点 {number} 无法规划：{errors[number]}')
        if not self.action.server_is_ready():
            raise ValueError('MoveIt 规划服务未就绪')
        self.number = number
        self.epoch = state.get('epoch')
        self.simulation = state['simulation']
        self.last_sample = state.get('board_monotonic', state['time'])
        self.generation += 1
        self.wait_since = None
        generation = self.generation
        try:
            future = self.action.send_goal_async(joint_goal(self.arm_names, point['positions']))
            self.notify(f'正在规划执行关键点 {number}')
            future.add_done_callback(lambda f: self.accepted(f, generation))
        except Exception as exc:
            self.cancel(str(exc))

    def accepted(self, future, generation):
        try:
            handle = future.result()
            if generation != self.generation:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                raise ValueError('MoveIt 拒绝了目标')
            self.handle = handle
            handle.get_result_async().add_done_callback(lambda f: self.finished(f, generation))
        except Exception as exc:
            if generation == self.generation:
                self.cancel(str(exc))

    def finished(self, future, generation):
        if generation != self.generation:
            return
        self.handle = None
        try:
            reply = future.result()
            code = reply.result.error_code.val
            if reply.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
                raise ValueError(f'MoveIt 错误码 {code}，动作状态 {reply.status}')
        except Exception as exc:
            self.cancel(str(exc))
            return
        self.wait_since = time.time()
        self.finished_sample = self.last_sample
        self.notify(f'关键点 {self.number} 执行成功，等待保持反馈')

    def tick(self, state):
        if not self.active:
            return
        if not fresh(state):
            self.cancel('实时反馈中断')
        elif (state['mode'] not in ('HOLD', 'EXECUTING') or state['simulation'] != self.simulation
              or state.get('epoch') != self.epoch):
            self.cancel('控制会话已改变，当前状态 ' + state['mode'])
        else:
            self.last_sample = state.get('board_monotonic', state['time'])
            if (self.wait_since is not None and state['mode'] == 'HOLD'
                    and state['time'] > self.wait_since and self.last_sample > self.finished_sample):
                number, self.number = self.number, None
                self.wait_since = None
                self.notify(f'关键点 {number} 已执行完成')
                self.on_completed(number)

    def cancel(self, reason='操作者停止'):
        if not self.active:
            return
        number, self.number = self.number, None
        self.generation += 1
        self.wait_since = None
        handle, self.handle = self.handle, None
        self.notify(f'关键点 {number} 已中止：{reason}')
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:
                self.notify(f'关键点 {number} 的动作取消未确认：{exc}')
