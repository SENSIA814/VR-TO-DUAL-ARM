"""Reproduce a measured dual-arm recording through the existing ROS controllers."""
from concurrent.futures import ThreadPoolExecutor
import math
import time

import numpy as np
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.action import ActionClient
from scipy.interpolate import CubicSpline
from trajectory_msgs.msg import JointTrajectoryPoint

from openarm_motion.planning_limits import session_position_limits
from openarm_motion.session import Session
from openarm_motion.trajectory import Trajectory
from openarm_motion.trajectory_upload import MAX_BYTES, encode_trajectory
from openarm_motion_pc.keypoint_sequence import fresh, joint_goal
from openarm_motion_pc.teach_planning import ARM_JOINT_NAMES


# Bound deviation at every original sample, before uniformly stretching time.
SAMPLE_ERROR = math.radians(.15)


def velocity_controls(t, q, v, a):
    dt = np.diff(t)[:, None]
    middle = 5*np.diff(q, axis=0)/dt - 2*(v[:-1]+v[1:]) + dt*(a[1:]-a[:-1])/4
    return np.stack((v[:-1], v[:-1]+dt*a[:-1]/4, middle, v[1:]-dt*a[1:]/4, v[1:]), axis=-1)


def knot_derivatives(t, q, lo, hi):
    rates = np.diff(q, axis=0) / np.diff(t)[:, None]
    zero = np.zeros(q.shape[1])
    curve = CubicSpline(t, q, bc_type=((1, zero), (1, zero)))
    v, a = curve(t, 1), curve(t, 2)
    v[[0,-1]] = 0.
    fixed = np.all(rates == 0., axis=1)
    stops = np.r_[False, fixed] | np.r_[fixed, False]
    v[stops], a[stops] = 0., 0.
    # Bound all six quintic Bezier position controls. Where a free spline
    # would ring outside the segment's position tube, use monotone tangents.
    lower = np.maximum(lo, np.minimum(q[:-1], q[1:]) - SAMPLE_ERROR*.8)
    upper = np.minimum(hi, np.maximum(q[:-1], q[1:]) + SAMPLE_ERROR*.8)
    dt = np.diff(t)[:, None]
    fallback = np.zeros_like(v)
    left, right = rates[:-1], rates[1:]
    fallback[1:-1] = np.where(left*right > 0, np.sign(left)*np.minimum(abs(left), abs(right)), 0.)
    while True:
        controls = np.stack((q[:-1]+dt*v[:-1]/5, q[:-1]+.4*dt*v[:-1]+dt**2*a[:-1]/20,
                             q[1:]-.4*dt*v[1:]+dt**2*a[1:]/20, q[1:]-dt*v[1:]/5), axis=-1)
        bad = (controls.min(axis=-1) < lower-1.e-10) | (controls.max(axis=-1) > upper+1.e-10)
        if not np.any(bad):
            return v, a
        knots = np.zeros_like(q, dtype=bool)
        knots[:-1] |= bad
        knots[1:] |= bad
        v[knots], a[knots] = fallback[knots], 0.


def fit_recording(t, measured, lo, hi):
    same = np.all(measured[:-1] == measured[1:], axis=1)
    extrema = np.unique(np.r_[measured.argmin(axis=0), measured.argmax(axis=0)])
    # Smooth encoder steps inside a fixed error tube. Endpoints and recorded
    # full-arm stops are pinned; all original samples are checked again below.
    q = measured.copy()
    fixed = np.r_[True, same] | np.r_[same, True]
    fixed[extrema] = True
    dt = np.diff(t)
    blend = (dt[:-1]/(dt[:-1]+dt[1:]))[:, None]
    for _ in range(12):
        middle = q[:-2] + blend*(q[2:]-q[:-2])
        q[1:-1] = np.clip(.5*(q[1:-1]+middle), measured[1:-1]-.85*SAMPLE_ERROR,
                          measured[1:-1]+.85*SAMPLE_ERROR)
        q[fixed] = measured[fixed]
    # Preserve each measured joint's full travel and every full-arm dwell.
    dwell_edges = np.flatnonzero(np.diff(same.astype(int), prepend=0, append=0))
    keep = np.unique(np.r_[0, extrema, dwell_edges, len(t)-1])
    while True:
        tk, qk = t[keep], q[keep]
        v, a = knot_derivatives(tk, qk, lo, hi)
        segment = np.clip(np.searchsorted(tk, t, side='right')-1, 0, len(keep)-2)
        dt = np.diff(tk)[segment, None]
        u = (t-tk[segment])[:, None]/dt
        # Hermite basis, identical to the board's quintic.
        progress = u**3 * (10 - 15*u + 6*u*u)
        start_v = u * (1 - 6*u*u + 8*u**3 - 3*u**4)
        end_v = u**3 * (-4 + 7*u - 3*u*u)
        estimate = (qk[segment] + progress*(qk[segment+1]-qk[segment]) +
                    dt*(start_v*v[segment] + end_v*v[segment+1]) +
                    .5*dt**2 * (u**2*(1-u)**3*a[segment] + u**3*(1-u)**2*a[segment+1]))
        errors = np.max(abs(measured-estimate), axis=1)
        add = []
        for left, right in zip(keep, keep[1:]):
            if right-left < 2:
                continue
            i = left+1+np.argmax(errors[left+1:right])
            if errors[i] > SAMPLE_ERROR:
                add.append(i)
                if min(i-left, right-i) < (right-left)/4:
                    add.append((left+right)//2)
        if not add:
            return tk, qk, v, a
        keep = np.union1d(keep, add)


def maximum_bound(controls, depth=3):
    """Conservative jointwise derivative maxima using Bernstein subdivision."""
    if not depth:
        return np.max(np.abs(controls), axis=(0, 2))
    row = controls
    left, right = [row[..., 0]], [row[..., -1]]
    while row.shape[-1] > 1:
        row = (row[..., :-1]+row[..., 1:])*.5
        left.append(row[..., 0])
        right.append(row[..., -1])
    return np.maximum(maximum_bound(np.stack(left, axis=-1), depth-1),
                      maximum_bound(np.stack(right[::-1], axis=-1), depth-1))


def _build(take, config):
    names = list(ARM_JOINT_NAMES)
    if take['joint_names'] != names:
        raise ValueError('连续记录的双臂关节列表不匹配')
    samples = take['samples']
    if not 2 <= len(samples) <= 4000:
        raise ValueError('连续记录需要 2～4000 个采样')
    t = np.array([s['t'] for s in samples], dtype=float)
    q = np.array([s['positions'] for s in samples], dtype=float)
    if (t.ndim != 1 or q.shape != (len(t), len(names)) or not np.isfinite(q).all() or not np.isfinite(t).all()
            or t[0] != 0 or np.any(np.diff(t) < 1e-6)):
        raise ValueError('连续记录含无效关节角或时间戳')
    if t[-1] >= 120.:
        raise ValueError('连续轨迹的原始时长须短于 120 秒')
    limits = session_position_limits(config)
    lo, hi = np.array([limits[n] for n in names]).T
    outside = np.argwhere((q < lo) | (q > hi))
    if outside.size:
        i, j = outside[0]
        raise ValueError(f'第 {i+1} 帧 {names[j]} 超出规划范围')
    t, q, v, a = fit_recording(t, q, lo, hi)
    dt = np.diff(t)[:, None]
    vel = velocity_controls(t, q, v, a)
    acc = 4*np.diff(vel, axis=-1)/dt[..., None]
    vmax = np.array([config['joints'][n]['planning_velocity'] for n in names])
    amax = np.array([config['joints'][n]['planning_acceleration'] for n in names])
    scale = max(1., float(np.max(maximum_bound(vel)/vmax)),
                math.sqrt(float(np.max(maximum_bound(acc)/amax))))
    duration = round(float(t[-1]*scale), 9)
    if not math.isfinite(duration) or duration >= 120.:
        raise ValueError(f'整段限速后需 {duration:.2f} 秒，超过单条轨迹校验范围（须短于 120 秒），请缩短录制')
    time_ns = np.rint(t*scale*1e9).astype(np.int64)
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = names
    data = dict(joint_names=names, points=[])
    for ns, angles, tangent, acceleration in zip(time_ns, q, v/scale, a/scale**2):
        pt = JointTrajectoryPoint()
        pt.positions = angles.tolist()
        pt.velocities = tangent.tolist()
        pt.accelerations = acceleration.tolist()
        sec, nano = divmod(int(ns), 10**9)
        pt.time_from_start.sec, pt.time_from_start.nanosec = sec, nano
        goal.trajectory.points.append(pt)
        data['points'].append(dict(time=sec+nano*1e-9, positions=list(pt.positions),
                                   velocities=list(pt.velocities), accelerations=list(pt.accelerations)))
    if len(encode_trajectory(data)) > MAX_BYTES:
        raise ValueError('连续轨迹超过板端单条消息大小限制，请缩短录制')
    # Bridge.execute waits up to 3 s for the service, 2 s per collision sample,
    # then waits separately for upload, execution and the terminal result.
    checks = max(2, int(duration/.12)+1)
    follow_timeout = 20. + 2.*checks + Session.trajectory_timeout(data) + duration
    return goal, scale, Trajectory(data, config), follow_timeout


def build_trajectory(take, config):
    """Return the validated 14-axis action goal and the uniform time dilation."""
    goal, scale, _, _ = _build(take, config)
    return goal, scale


class ContinuousPlayback:
    def __init__(self, node, config, notify):
        self.config, self.notify = config, notify
        self.approach = ActionClient(node, MoveGroup, '/move_action')
        self.follow = ActionClient(node, FollowJointTrajectory,
                                   '/both_arms_joint_trajectory_controller/follow_joint_trajectory')
        self.builder = ThreadPoolExecutor(max_workers=1, thread_name_prefix='recorded-trajectory')
        self.stage = ''
        self.generation = 0
        self.build = None
        self.handle = None
        self.goal = self.path = None

    @property
    def active(self):
        return bool(self.stage)

    def start(self, take, state):
        if self.active:
            raise ValueError('已有连续回放正在进行')
        if not fresh(state) or state.get('mode') != 'HOLD':
            raise ValueError('连续回放需要新鲜的 HOLD 状态')
        if take.get('simulation') is not state.get('simulation'):
            raise ValueError('录制的真机/模拟模式与当前会话不同')
        if not self.approach.server_is_ready() or not self.follow.server_is_ready():
            raise ValueError('MoveIt 或双臂轨迹执行器未就绪')
        self.build = self.builder.submit(_build, take, self.config)
        self.generation += 1
        self.stage = 'build'
        self.deadline = time.monotonic()+30.
        self.epoch, self.simulation = state.get('epoch'), state['simulation']
        self.last_sample = state.get('board_monotonic', state['time'])
        self.notify('正在校验连续录制并生成整段轨迹')

    def _send(self, action, goal, stage, timeout):
        self.stage = stage
        self.deadline = time.monotonic()+timeout
        generation = self.generation
        future = action.send_goal_async(goal)
        future.add_done_callback(lambda f: self._accepted(f, generation, stage))

    def _accepted(self, future, generation, stage):
        try:
            handle = future.result()
            if generation != self.generation or self.stage != stage:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                raise RuntimeError('执行器拒绝了目标')
            self.handle = handle
            handle.get_result_async().add_done_callback(lambda f: self._result(f, generation, stage))
        except Exception as exc:
            if generation == self.generation:
                self.cancel(str(exc))

    def _result(self, future, generation, stage):
        if generation != self.generation or self.stage != stage:
            return
        self.handle = None
        try:
            response = future.result()
            if stage == 'approach':
                code = response.result.error_code.val
                if response.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
                    raise RuntimeError(f'首帧规划执行失败，MoveIt 错误码 {code}')
            elif response.status != GoalStatus.STATUS_SUCCEEDED or response.result.error_code != 0:
                raise RuntimeError(response.result.error_string or '整段轨迹执行失败')
        except Exception as exc:
            self.cancel(str(exc))
            return
        self.finished_time, self.finished_sample = time.time(), self.last_sample
        self.stage = 'first_hold' if stage == 'approach' else 'end_hold'
        self.deadline = time.monotonic()+6.
        self.notify('等待首帧实测保持反馈' if stage == 'approach' else '整段指令发送完成，等待保持反馈')

    def tick(self, state):
        if not self.active:
            return
        if (not fresh(state) or state.get('epoch') != self.epoch or state['simulation'] != self.simulation
                or state['mode'] not in ('HOLD', 'EXECUTING')):
            self.cancel('实时反馈或控制会话已变化')
            return
        if time.monotonic() > self.deadline:
            reason = '等待控制器或反馈超时'
            if self.stage == 'first_hold':
                start = dict(zip(self.path.names, self.path.points[0][0]))
                measured = state['positions']
                name = max(start, key=lambda n: abs(start[n]-measured[n]))
                reason = (f'等待首帧保持超时，最大偏差关节 {name}，'
                          f'实测 {math.degrees(measured[name]):+.2f}°，首帧 {math.degrees(start[name]):+.2f}°')
            self.cancel(reason)
            return
        self.last_sample = state.get('board_monotonic', state['time'])
        try:
            if self.stage == 'build':
                if state['mode'] != 'HOLD':
                    raise RuntimeError('生成轨迹期间控制器离开 HOLD')
                if not self.build.done():
                    return
                self.goal, self.scale, self.path, self.follow_timeout = self.build.result()
                self.build = None
                initial = dict(zip(self.path.names, self.path.points[0][0]))
                if all(abs(state['positions'][n]-q) <= 1e-4 for n, q in initial.items()):
                    # A current-state MoveIt goal may be a zero-length trajectory.
                    # The board will still preflight every replay segment.
                    self.finished_time, self.finished_sample = time.time(), self.last_sample
                    self.stage = 'first_hold'
                    self.deadline = time.monotonic()+6.
                    self.notify('已在录制首帧，等待新一帧保持反馈')
                else:
                    self.notify(f'正在规划到首帧，回放时长 {self.path.duration:.2f} 秒（原时间 ×{self.scale:.2f}）')
                    self._send(self.approach, joint_goal(self.path.names, initial), 'approach', 155.)
            elif self.stage in ('first_hold', 'end_hold') and (state['mode'] == 'HOLD'
                    and state['time'] > self.finished_time and self.last_sample > self.finished_sample):
                if self.stage == 'first_hold':
                    try:
                        self.path.check_start(state['positions'])
                    except ValueError:
                        return  # Give the physical arm time to settle at frame one.
                    self.notify(f'正在校验并执行整段双臂轨迹，时长 {self.path.duration:.2f} 秒（原时间 ×{self.scale:.2f}）')
                    self._send(self.follow, self.goal, 'follow', self.follow_timeout)
                else:
                    self.stage = ''
                    self.goal = self.path = None
                    self.notify('连续回放已完成，双臂保持末点目标')
        except Exception as exc:
            self.cancel(str(exc))

    def cancel(self, reason='操作者停止'):
        if not self.active:
            return
        self.generation += 1
        self.stage = ''
        self.goal = self.path = None
        if self.build is not None:
            self.build.cancel()
            self.build = None
        handle, self.handle = self.handle, None
        self.notify('连续回放已中止：'+reason)
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:
                self.notify(f'连续回放已中止，动作取消未确认：{exc}')

    def close(self):
        self.cancel()
        self.builder.shutdown(wait=False, cancel_futures=True)
