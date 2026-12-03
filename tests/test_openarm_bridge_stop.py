from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import unittest
from unittest.mock import Mock, patch

from control_msgs.action import FollowJointTrajectory
from rclpy.action import GoalResponse
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from openarm_motion.bridge import Bridge
from openarm_motion.trajectory import Trajectory
from tests.test_openarm_motion import CONFIG


class BridgeStopTests(unittest.TestCase):
    controller = 'both_arms_joint_trajectory_controller'

    def setUp(self):
        root = TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.bridge = b = Bridge.__new__(Bridge)
        b.root = Path(root.name)
        (b.root/'log').mkdir()
        b.config = CONFIG
        b.busy = threading.Lock()
        b.active_id = b.accepted_context = None
        b.stop_generation = 3
        b.session = Mock(epoch=7, mode='HOLD', simulation=True, latest={}, hello={})
        b.session.fresh.return_value = True
        b.session.take_trace.return_value = []
        b.get_logger = Mock()

        self.request = FollowJointTrajectory.Goal()
        self.request.trajectory.joint_names = CONFIG['arm_names']
        for second in (0, 1):
            point = JointTrajectoryPoint()
            point.time_from_start.sec = second
            point.positions = [.01*second] * len(CONFIG['arm_names'])
            self.request.trajectory.points.append(point)
        positions = dict.fromkeys(CONFIG['arm_names'], 0.)
        feedback = patch('openarm_motion.bridge.map_feedback', return_value=(positions, {}, {}, {}))
        feedback.start()
        self.addCleanup(feedback.stop)

    def stop(self):
        response = self.bridge.stop(None, Trigger.Response())
        self.assertTrue(response.success)

    def assert_no_trajectory_rpc(self):
        self.assertNotIn('trajectory', [c.args[0] for c in self.bridge.session.rpc.call_args_list])
        self.assertFalse(self.bridge.busy.locked())

    def test_stop_during_goal_validation_rejects_goal(self):
        def stop_while_parsing(data, config):
            self.stop()
            return Trajectory(data, config)

        with patch('openarm_motion.bridge.Trajectory', side_effect=stop_while_parsing):
            decision = self.bridge.goal(self.request, self.controller)
        self.assertEqual(decision, GoalResponse.REJECT)
        self.assert_no_trajectory_rpc()
        self.assertEqual(self.bridge.goal(self.request, self.controller), GoalResponse.ACCEPT)

    def test_stop_after_acceptance_aborts_before_scene_check(self):
        self.assertEqual(self.bridge.goal(self.request, self.controller), GoalResponse.ACCEPT)
        self.stop()
        goal = Mock(request=self.request, is_cancel_requested=False)
        with patch.object(self.bridge, 'check_collisions') as scene:
            result = self.bridge.execute(goal)
        scene.assert_not_called()
        self.assertIn('控制状态已变化', result.error_string)
        goal.abort.assert_called_once()
        self.assert_no_trajectory_rpc()

    def test_board_epoch_change_during_scene_check_prevents_dispatch(self):
        self.assertEqual(self.bridge.goal(self.request, self.controller), GoalResponse.ACCEPT)
        goal = Mock(request=self.request, is_cancel_requested=False)
        def change_epoch(*_):
            self.bridge.session.epoch += 1

        with patch.object(self.bridge, 'check_collisions', side_effect=change_epoch):
            result = self.bridge.execute(goal)
        self.assertIn('控制状态已变化', result.error_string)
        goal.abort.assert_called_once()
        self.assert_no_trajectory_rpc()

    def test_chunked_goal_checks_scene_once_between_prepare_and_commit(self):
        self.assertEqual(self.bridge.goal(self.request, self.controller), GoalResponse.ACCEPT)
        goal = Mock(request=self.request, is_cancel_requested=False)
        events = []
        self.bridge.session.results = {}

        def stage_then_commit(op, **kwargs):
            self.assertEqual(op, 'trajectory')
            events.append('prepare')
            kwargs['pre_execute']()
            events.append('commit')
            self.bridge.session.results[kwargs['request_id']] = dict(status='succeeded', message='done')

        self.bridge.session.rpc.side_effect = stage_then_commit
        with patch('openarm_motion.bridge.Session.chunked_trajectory', return_value=True), \
             patch.object(self.bridge, 'check_collisions', side_effect=lambda *_: events.append('scene')), \
             patch('openarm_motion.bridge.rclpy.ok', return_value=True):
            self.bridge.execute(goal)
        self.assertEqual(events, ['prepare', 'scene', 'commit'])
        goal.succeed.assert_called_once()

    def test_stop_after_prepare_prevents_commit(self):
        self.assertEqual(self.bridge.goal(self.request, self.controller), GoalResponse.ACCEPT)
        goal = Mock(request=self.request, is_cancel_requested=False)
        committed = Mock()

        def stage_then_stop(op, **kwargs):
            if op == 'trajectory':
                self.stop()
                kwargs['pre_execute']()
                committed()

        self.bridge.session.rpc.side_effect = stage_then_stop
        with patch('openarm_motion.bridge.Session.chunked_trajectory', return_value=True), \
             patch.object(self.bridge, 'check_collisions') as scene:
            result = self.bridge.execute(goal)
        scene.assert_not_called()
        committed.assert_not_called()
        self.assertIn('控制状态已变化', result.error_string)
        goal.abort.assert_called_once()
