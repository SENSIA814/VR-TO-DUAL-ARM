import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, patch

from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MoveItErrorCodes

from openarm_live_pc.model import JOINT_NAMES
from openarm_motion_pc.keypoint_sequence import KeypointSequence


class SequenceTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.
        clock = patch('openarm_motion_pc.keypoint_sequence.time.time', lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)
        self.action = Mock()
        self.requests = []
        self.action.send_goal_async.side_effect = self.submit
        self.names = [n for n in JOINT_NAMES if 'finger' not in n]
        self.notify = Mock()
        self.completed = Mock()
        with patch('openarm_motion_pc.keypoint_sequence.ActionClient', return_value=self.action):
            self.runner = KeypointSequence(Mock(), self.names, self.notify, self.completed)
        self.points = {i: {'positions': dict.fromkeys(JOINT_NAMES, .01*i)} for i in [3, 1, 2]}

    def submit(self, goal):
        future = Future()
        self.requests.append((goal, future))
        return future

    def state(self, sample, mode='HOLD', epoch=2):
        return dict(live=True, simulation=True, mode=mode, epoch=epoch, board_monotonic=sample,
                    time=self.now, positions=dict.fromkeys(JOINT_NAMES, 0.))

    def accept(self, index):
        result = Future()
        handle = Mock(accepted=True)
        handle.get_result_async.return_value = result
        self.requests[index][1].set_result(handle)
        return result, handle

    def finish(self, index, code=MoveItErrorCodes.SUCCESS):
        result, _ = self.accept(index)
        response = SimpleNamespace(error_code=SimpleNamespace(val=code))
        result.set_result(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED, result=response))

    def test_one_goal_per_manual_start_with_new_hold_after_success(self):
        self.runner.start_one(2, self.points[2], self.state(10.))
        goal = self.requests[0][0]
        self.assertEqual(goal.request.group_name, 'both_arms')
        self.assertTrue(goal.request.start_state.is_diff)
        self.assertEqual(list(goal.request.start_state.joint_state.name), [])
        self.assertFalse(goal.planning_options.plan_only)
        joints = goal.request.goal_constraints[0].joint_constraints
        self.assertEqual({c.joint_name: c.position for c in joints}, dict.fromkeys(self.names, .02))
        self.runner.tick(self.state(11., 'EXECUTING'))
        self.finish(0)
        self.now += .05
        self.runner.tick(self.state(11.))
        self.runner.tick(self.state(12., 'EXECUTING'))
        self.completed.assert_not_called()
        with self.assertRaisesRegex(ValueError, '2 正在执行'):
            self.runner.start_one(3, self.points[3], self.state(13.))
        for sample in range(13, 30):
            self.runner.tick(self.state(sample))
        self.completed.assert_called_once_with(2)
        self.assertFalse(self.runner.active)
        self.assertEqual(len(self.requests), 1)
        self.runner.start_one(3, self.points[3], self.state(30.))
        self.assertEqual(len(self.requests), 2)

    def test_stop_between_request_and_accept_cancels_late_handle(self):
        self.runner.start_one(1, self.points[1], self.state(10.))
        self.runner.cancel()
        self.runner.start_one(2, self.points[2], self.state(11.))
        _, handle = self.accept(0)
        handle.cancel_goal_async.assert_called_once()
        handle.get_result_async.assert_not_called()
        self.runner.tick(self.state(11.))
        self.assertEqual(len(self.requests), 2)
        self.assertTrue(self.runner.active)
        self.completed.assert_not_called()

    def test_disable_external_stop_or_stale_feedback_cancels_accepted_goal(self):
        for state in (self.state(12., 'DISABLED'), self.state(12., epoch=3),
                      dict(self.state(11.), time=self.now-1)):
            with self.subTest(state=state):
                self.runner.start_one(1, self.points[1], self.state(10.))
                count = len(self.requests)
                result, handle = self.accept(-1)
                self.runner.tick(state)
                handle.cancel_goal_async.assert_called_once()
                result.set_result(None)
                self.assertFalse(self.runner.active)
                self.assertEqual(len(self.requests), count)
                self.completed.assert_not_called()

    def test_failed_point_can_be_retried_without_recording_completion(self):
        self.points[3]['positions']['openarm_left_joint4'] = -1.
        with self.assertRaisesRegex(ValueError, '3.*左 J4'):
            self.runner.start_one(3, self.points[3], self.state(10.))
        self.assertEqual(self.requests, [])
        self.runner.start_one(1, self.points[1], self.state(10.))
        self.finish(0, MoveItErrorCodes.PLANNING_FAILED)
        self.assertFalse(self.runner.active)
        self.assertIn('关键点 1', self.notify.call_args.args[0])
        self.runner.tick(self.state(11.))
        self.assertEqual(len(self.requests), 1)
        self.completed.assert_not_called()
        self.runner.start_one(1, self.points[1], self.state(12.))
        self.finish(1)
        self.now += .1
        self.runner.tick(self.state(13.))
        self.completed.assert_called_once_with(1)

    def test_cancel_while_waiting_for_fresh_hold_does_not_mark_point_complete(self):
        self.runner.start_one(2, self.points[2], self.state(10.))
        self.finish(0)
        self.runner.cancel()
        self.now += .1
        self.runner.tick(self.state(11.))
        self.completed.assert_not_called()
        self.assertEqual(len(self.requests), 1)
