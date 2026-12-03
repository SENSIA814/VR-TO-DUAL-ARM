import json
import math
import time
import unittest
from concurrent.futures import Future
from unittest.mock import Mock, patch

from std_msgs.msg import String
from openarm_motion.bridge import trajectory_data
from openarm_motion.trajectory import Trajectory
from openarm_vr.startup_pose import READY, TOLERANCE, StartupPose, ready_goal
from tests.test_openarm_motion import CONFIG


class StartupTests(unittest.TestCase):
    def setUp(self):
        with patch('openarm_vr.startup_pose.ActionClient') as client:
            self.start = StartupPose(Mock(), CONFIG, Mock())
            self.action = client.return_value
        self.q = {n: .0 for n in CONFIG['joints']}
        self.state('DISABLED')

    def state(self, mode, *, live=True, age=0.):
        self.start.feedback(String(data=json.dumps(dict(time=time.time()-age,mode=mode,live=live,positions=self.q))))

    def test_ready_path_uses_measured_start_and_closed_form_velocity_bound(self):
        for n in self.q:
            self.q[n] = .04
        goal = ready_goal(self.q, CONFIG['joints'])
        path = Trajectory(trajectory_data(goal.trajectory), CONFIG)
        self.assertEqual(set(path.names), set(CONFIG['arm_names']))
        path.check_start(self.q)
        for n in path.names:
            self.assertAlmostEqual(path.sample(path.duration)[n][0], READY[n])
            self.assertLessEqual(abs(path.sample(path.duration*.5)[n][1]), math.radians(30.) + 1e-6)
        self.assertAlmostEqual(READY['openarm_left_joint4'], math.pi/2)
        self.assertAlmostEqual(READY['openarm_right_joint4'], math.pi/2)

    def test_authorized_prep_goal_runs_once_and_late_accept_after_cancel_is_canceled(self):
        self.state('HOLD'); self.start.tick()
        self.action.send_goal_async.assert_not_called()
        accepted = Future(); self.action.send_goal_async.return_value = accepted
        self.start.begin(None); self.start.tick(); self.start.tick()
        self.action.send_goal_async.assert_called_once()
        self.start.cancel(); handle = Mock(accepted=True); accepted.set_result(handle)
        handle.cancel_goal_async.assert_called_once()
        self.state('HOLD'); self.start.tick(); self.action.send_goal_async.assert_called_once()

    def test_competing_trajectory_or_disable_removes_pending_start(self):
        for mode in ('EXECUTING','DISABLED'):
            self.state('HOLD'); self.start.begin(None); self.state(mode)
            self.state('HOLD'); self.start.tick(); self.action.send_goal_async.assert_not_called()

    def test_measured_ready_skips_movement(self):
        self.q.update(READY); self.q['openarm_right_joint4'] -= .8*TOLERANCE
        self.state('HOLD'); self.start.begin(None); self.start.tick()
        self.assertFalse(self.start.phase); self.action.send_goal_async.assert_not_called()

    def test_return_replaces_old_hold_target_even_when_encoders_are_at_ready(self):
        self.q.update(READY)
        self.state('HOLD')
        held=dict(self.q)
        held['openarm_right_joint7'] += .25
        self.start.snapshot['diagnostics']={'desired_positions':held}
        self.start.begin_return(None)
        self.start.tick()
        self.action.send_goal_async.assert_called_once()
        path=self.action.send_goal_async.call_args.args[0].trajectory
        self.assertEqual(list(path.points[-1].positions),[READY[n] for n in path.joint_names])

    def test_return_from_vr_waits_for_both_pause_reply_and_new_hold(self):
        for reply_first in (False, True):
            with self.subTest(reply_first=reply_first):
                self.setUp()
                self.state('VR')
                stopped = Future()
                self.start.begin_return(stopped)
                self.start.begin_return(None)  # A second key press cannot bypass the pending service.
                self.state('VR')
                self.start.tick()
                self.action.send_goal_async.assert_not_called()
                if reply_first:
                    stopped.set_result(Mock(success=True))
                    self.start.tick()
                    self.action.send_goal_async.assert_not_called()
                self.q['openarm_left_joint4'] = .25
                self.state('HOLD')
                if not reply_first:
                    self.start.tick()
                    self.action.send_goal_async.assert_not_called()
                    stopped.set_result(Mock(success=True))
                self.start.tick()
                self.start.begin_return(None)
                self.start.tick()
                self.action.send_goal_async.assert_called_once()
                path = self.action.send_goal_async.call_args.args[0].trajectory
                self.assertEqual(list(path.points[0].positions), [self.q[n] for n in path.joint_names])
                self.assertEqual(list(path.points[-1].positions), [READY[n] for n in path.joint_names])

    def test_return_from_hold_needs_no_pause_but_cannot_use_an_old_hold_after_request(self):
        self.state('HOLD', age=.1)
        stopped = Future()
        self.start.begin_return(stopped)
        stopped.set_result(Mock(success=True))
        self.start.tick()
        self.action.send_goal_async.assert_not_called()
        self.start.cancel()
        self.state('VR')
        self.start.begin_return(None)
        self.state('HOLD')
        self.start.tick()
        self.action.send_goal_async.assert_not_called()
        self.start.begin_return(None)
        self.start.tick()
        self.action.send_goal_async.assert_called_once()

    def test_pending_return_is_canceled_on_pause_failure_timeout_or_lost_eligibility(self):
        for reason in ('service rejected', 'service exception', 'timeout', 'stale', 'offline',
                       'DISABLED', 'FAULT', 'EXECUTING', 'DISCONNECTED'):
            with self.subTest(reason=reason):
                self.state('VR')
                stopped = Future()
                self.start.begin_return(stopped)
                if reason == 'service rejected':
                    stopped.set_result(Mock(success=False, message='拒绝'))
                elif reason == 'service exception':
                    stopped.set_exception(RuntimeError('服务错误'))
                elif reason == 'timeout':
                    with patch('openarm_vr.startup_pose.time.monotonic',return_value=self.start.deadline+.1):
                        self.start.tick()
                elif reason == 'stale':
                    self.state('VR', age=1.)
                elif reason == 'offline':
                    self.state('HOLD', live=False)
                else:
                    self.state(reason)
                self.start.tick()
                self.assertFalse(self.start.phase)
                if not stopped.done():
                    stopped.set_result(Mock(success=True))
                self.state('HOLD')
                self.start.tick()
                self.action.send_goal_async.assert_not_called()
