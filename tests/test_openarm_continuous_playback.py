import copy
import math
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MoveItErrorCodes

from openarm_motion_pc.continuous_playback import ContinuousPlayback, SAMPLE_ERROR, _build
from openarm_motion_pc.teach_planning import ARM_JOINT_NAMES
from tests.test_openarm_motion import CONFIG


NAMES = list(ARM_JOINT_NAMES)


def take(t, angle):
    q = np.full((len(t),14), .04)
    q[:,0] = angle
    return dict(version=1, simulation=True, joint_names=NAMES,
                samples=[dict(t=float(ti), positions=row.tolist()) for ti,row in zip(t,q)])


class CurveTests(unittest.TestCase):
    def test_fit_matches_all_samples_and_feasible_smooth_recording_runs_at_original_speed(self):
        t = np.linspace(0., 4., 81)
        angle = .25*(1.-np.cos(t*math.pi/2))
        recorded = take(t, angle)
        goal, scale, path, timeout = _build(recorded, CONFIG)
        self.assertGreaterEqual(timeout, path.duration + 2*(int(path.duration/.12)+1)+6.)
        self.assertEqual(scale, 1.)
        self.assertEqual(path.names, NAMES)
        self.assertLess(len(path.times),len(t))
        self.assertEqual(list(goal.trajectory.points[0].velocities), [0.]*14)
        self.assertEqual(list(goal.trajectory.points[-1].velocities), [0.]*14)
        np.testing.assert_allclose(path.points[0][0],recorded['samples'][0]['positions'])
        np.testing.assert_allclose(path.points[-1][0],recorded['samples'][-1]['positions'])
        fitted = [path.sample(float(ti))[NAMES[0]][0] for ti in t]
        self.assertLessEqual(np.max(np.abs(fitted-angle)), SAMPLE_ERROR+1e-8)
        self.assertGreater(path.sample(1.)[NAMES[0]][1],.3)

    def test_uniform_retime_preserves_stationary_interval_and_bounds_derivatives(self):
        t = np.linspace(0.,1.5,31)
        angle = np.interp(t, [0.,.35,.65,1.5], [.0,.35,.35,-.2])
        recorded = take(t,angle)
        _, scale, path, _ = _build(recorded, CONFIG)
        self.assertGreater(scale, 1.)
        self.assertAlmostEqual(path.duration,t[-1]*scale,places=8)
        for ti, expected in zip(t,angle):
            self.assertAlmostEqual(path.sample(ti*scale)[NAMES[0]][0],expected,delta=SAMPLE_ERROR+1e-8)
        for ti in (.4,.5,.6):
            np.testing.assert_allclose(path.sample(ti*scale)[NAMES[0]], [.35,0.,0.],atol=1e-8)
        limits = CONFIG['joints'][NAMES[0]]
        for ti in np.linspace(0,path.duration,500):
            _,v,a = path.sample(ti)[NAMES[0]]
            self.assertLessEqual(abs(v),limits['planning_velocity']+1.e-6)
            self.assertLessEqual(abs(a),limits['planning_acceleration']+1.e-6)

    def test_duration_range_and_intermediate_limit_checked_before_approach(self):
        with self.assertRaisesRegex(ValueError,'120 秒'):
            _build(take([0.,120.],[0.,0.]),CONFIG)
        with self.assertRaisesRegex(ValueError,'第 2 帧'):
            _build(take([0.,.05,.1],[0.,2.,0.]),CONFIG)

    def test_taught_left_j6_keeps_the_recorded_extreme_above_45_degrees(self):
        joint = 'openarm_left_joint6'
        index = NAMES.index(joint)
        angles = np.deg2rad([44.8, 45., 45.5826, 45.1, 45.3])
        recorded = take(np.arange(len(angles)) * .2, np.zeros(len(angles)))
        for sample, angle in zip(recorded['samples'], angles):
            sample['positions'][index] = float(angle)

        cfg = copy.deepcopy(CONFIG)
        cfg['joints'][joint]['nominal_upper'] = float(max(angles))
        goal, scale, path, _ = _build(recorded, cfg)
        self.assertEqual(goal.trajectory.points[-1].positions[index], angles[-1])
        self.assertAlmostEqual(path.sample(.4 * scale)[joint][0], angles[2], places=8)
        for sample, angle in zip(recorded['samples'], angles):
            self.assertAlmostEqual(path.sample(sample['t'] * scale)[joint][0], angle,
                                   delta=SAMPLE_ERROR + 1e-9)

        with self.assertRaisesRegex(ValueError, '第 3 帧'):
            _build(recorded, CONFIG)


class Immediate:
    def submit(self,fn,*args):
        future=Future()
        try: future.set_result(fn(*args))
        except Exception as exc: future.set_exception(exc)
        return future

    def shutdown(self, **kwargs):
        pass


class PlaybackTests(unittest.TestCase):
    def setUp(self):
        self.approach,self.follow = Mock(),Mock()
        self.now=100.
        self.clock=100.
        for target,getter in [('time',lambda:self.now),('monotonic',lambda:self.clock)]:
            p=patch('openarm_motion_pc.continuous_playback.time.'+target,getter)
            p.start()
            self.addCleanup(p.stop)
        self.take=take([0.,.2,.4,.6],[.04,.05,.06,.07])
        self.notify=Mock()
        with patch('openarm_motion_pc.continuous_playback.ActionClient',side_effect=[self.approach,self.follow]), \
             patch('openarm_motion_pc.continuous_playback.ThreadPoolExecutor',return_value=Immediate()):
            self.play=ContinuousPlayback(Mock(),CONFIG,self.notify)
        self.addCleanup(self.play.close)
        self.accept1,self.end1=Future(),Future()
        self.accept2,self.end2=Future(),Future()
        self.approach.send_goal_async.return_value=self.accept1
        self.follow.send_goal_async.return_value=self.accept2

    def state(self,start=False,mode='HOLD',epoch=3):
        self.now+=.01;self.clock+=.01
        return dict(positions=dict.fromkeys(NAMES,.04 if start else .1),simulation=True,
                    time=self.now,live=True,connected=True,mode=mode,epoch=epoch,board_monotonic=self.clock)

    def received(self,accepted,end):
        handle=Mock(accepted=True)
        handle.get_result_async.return_value=end
        accepted.set_result(handle)
        return handle

    def approach_ok(self):
        self.received(self.accept1,self.end1)
        self.end1.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                    result=SimpleNamespace(error_code=SimpleNamespace(val=MoveItErrorCodes.SUCCESS))))

    def test_approach_then_one_joint_trajectory_then_hold(self):
        self.play.start(self.take,self.state())
        self.play.tick(self.state())
        self.approach.send_goal_async.assert_called_once()
        self.follow.send_goal_async.assert_not_called()
        self.approach_ok()
        self.play.tick(self.state())
        self.follow.send_goal_async.assert_not_called()
        self.play.tick(self.state(start=True))
        self.follow.send_goal_async.assert_called_once()
        goal=self.follow.send_goal_async.call_args.args[0]
        self.assertEqual(list(goal.trajectory.joint_names),NAMES)
        self.assertGreaterEqual(len(goal.trajectory.points),2)
        self.received(self.accept2,self.end2)
        self.end2.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                             result=SimpleNamespace(error_code=0,error_string='')))
        self.assertTrue(self.play.active)
        self.play.tick(self.state(mode='EXECUTING'))
        self.assertTrue(self.play.active)
        self.play.tick(self.state())
        self.assertFalse(self.play.active)
        self.follow.send_goal_async.assert_called_once()

    def test_at_start_skips_zero_length_approach_and_new_hold_is_required(self):
        self.play.start(self.take,self.state(start=True))
        state=self.state(start=True)
        self.play.tick(state)
        self.play.tick(state)
        self.approach.send_goal_async.assert_not_called()
        self.follow.send_goal_async.assert_not_called()
        self.play.tick(self.state(start=True))
        self.follow.send_goal_async.assert_called_once()
        self.assertIn('时长',self.notify.call_args.args[0])

    def test_wrong_mode_and_late_canceled_goal_cannot_replay(self):
        with self.assertRaisesRegex(ValueError,'模式'):
            self.play.start(dict(self.take,simulation=False), self.state())
        self.play.start(self.take,self.state())
        self.play.tick(self.state())
        self.play.cancel()
        handle=self.received(self.accept1,self.end1)
        handle.cancel_goal_async.assert_called_once()
        self.play.tick(self.state(start=True))
        self.follow.send_goal_async.assert_not_called()

    def test_failed_follow_stays_stopped_even_if_board_reports_hold(self):
        self.play.start(self.take, self.state(start=True))
        self.play.tick(self.state(start=True))
        self.play.tick(self.state(start=True))
        self.received(self.accept2, self.end2)
        self.end2.set_result(SimpleNamespace(
            status=GoalStatus.STATUS_ABORTED,
            result=SimpleNamespace(error_code=-1, error_string='轨迹未通过碰撞检查')))
        self.assertFalse(self.play.active)
        self.assertIn('轨迹未通过碰撞检查', self.notify.call_args.args[0])
        self.play.tick(self.state(start=True))
        self.follow.send_goal_async.assert_called_once()

    def test_cancel_while_fitting_cannot_send_even_if_worker_finishes(self):
        pending = Future()
        pending.set_running_or_notify_cancel()
        self.play.builder = Mock()
        self.play.builder.submit.return_value = pending
        self.play.start(self.take, self.state(start=True))
        self.play.tick(self.state(start=True))
        self.play.cancel()
        pending.set_result(_build(self.take, CONFIG))
        self.play.tick(self.state(start=True))
        self.assertFalse(self.play.active)
        self.approach.send_goal_async.assert_not_called()
        self.follow.send_goal_async.assert_not_called()

    def test_no_new_goal_when_approach_times_out_or_epoch_changes(self):
        self.play.start(self.take,self.state())
        self.play.tick(self.state())
        self.approach_ok()
        self.clock+=10
        self.play.tick(self.state())
        self.assertFalse(self.play.active)
        self.assertIn('实测',self.notify.call_args.args[0])
        self.follow.send_goal_async.assert_not_called()
        self.play.start(self.take,self.state(start=True))
        self.play.tick(self.state(start=True))
        self.play.tick(self.state(start=True,epoch=4))
        self.assertFalse(self.play.active)
        self.follow.send_goal_async.assert_not_called()
