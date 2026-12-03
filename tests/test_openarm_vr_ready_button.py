import json
import time
import unittest
from concurrent.futures import Future
from types import SimpleNamespace
from unittest.mock import Mock, patch

from PyQt5.QtWidgets import QMessageBox
from std_msgs.msg import String

from openarm_vr.panel import Panel
from openarm_vr.ready_button import PicoReadyPose
from tests.test_openarm_motion import CONFIG


class ReadyButtonTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.busy = False
        with patch('openarm_vr.startup_pose.ActionClient') as action:
            self.owner = PicoReadyPose(self.node, CONFIG, Mock(), lambda: self.busy)
            self.action = action.return_value
        self.pause = self.node.create_client.return_value
        self.pause.call_async.return_value = Future()
        self.action.send_goal_async.return_value = Future()

    def feedback(self, mode, *, token=None, epoch=8, age=0., live=True, simulation=False):
        q = dict.fromkeys(CONFIG['joints'], 0.)
        data = dict(mode=mode, live=live, simulation=simulation, time=time.time() - age,
                    epoch=epoch, positions=q, vr_token=token if mode == 'VR' else None,
                    vr_resume_token=token if mode == 'HOLD' else None)
        self.owner.feedback(String(data=json.dumps(data)))

    def press(self, mode, token=None, epoch=8, stamp=None):
        payload = dict(monotonic=time.monotonic() if stamp is None else stamp,
                       mode=mode, vr_token=token, epoch=epoch)
        self.owner.on_press(String(data=json.dumps(payload)))

    def test_vr_and_regrip_hold_only_move_after_pause_ack_and_new_board_epoch(self):
        for mode in ('VR', 'HOLD'):
            for ack_first in (True, False):
                with self.subTest(mode=mode, ack_first=ack_first):
                    self.setUp()
                    self.feedback(mode, token='a')
                    self.press(mode, token='a')
                    self.press(mode, token='a')
                    self.pause.call_async.assert_called_once()
                    self.assertFalse(self.pause.call_async.call_args.args[0].data)
                    self.assertEqual(self.owner.phase, 'pausing')
                    if ack_first:
                        self.pause.call_async.return_value.set_result(Mock(success=True))
                    # A bridge heartbeat can republish the previous board snapshot.
                    self.feedback('HOLD', token='a')
                    self.owner.tick()
                    self.action.send_goal_async.assert_not_called()
                    self.feedback('HOLD', epoch=9)
                    if not ack_first:
                        self.owner.tick()
                        self.action.send_goal_async.assert_not_called()
                        self.pause.call_async.return_value.set_result(Mock(success=True))
                    self.owner.tick()
                    self.press('HOLD', epoch=9)
                    self.owner.tick()
                    self.action.send_goal_async.assert_called_once()
                    goal = self.action.send_goal_async.call_args.args[0].trajectory
                    self.assertEqual(set(goal.joint_names), set(CONFIG['arm_names']))

    def test_plain_enabled_hold_can_return_without_service_or_motor_enable(self):
        for simulation in (True, False):
            with self.subTest(simulation=simulation):
                self.setUp()
                self.feedback('HOLD', simulation=simulation)
                self.press('HOLD')
                self.owner.tick()
                self.action.send_goal_async.assert_called_once()
                self.pause.call_async.assert_not_called()
                self.assertEqual([c.args[1] for c in self.node.create_client.call_args_list],
                                 ['/openarm/vr/enable'])

    def test_rejects_ineligible_or_mismatched_motion_state_and_expired_presses(self):
        for mode in ('DISABLED', 'FAULT', 'EXECUTING', 'DISCONNECTED', 'ARMING'):
            self.feedback(mode)
            self.press(mode)
        self.feedback('HOLD', age=.6)
        self.press('HOLD')
        self.feedback('HOLD', live=False)
        self.press('HOLD')
        self.feedback('VR', token='a')
        self.press('HOLD', 'a')
        self.press('VR', 'b')
        self.press('VR', 'a', epoch=7)
        self.press('VR', 'a', stamp=time.monotonic() - 1.)
        self.press('VR', 'a', stamp=time.monotonic() + 1.)
        self.feedback('VR')
        self.press('VR')
        self.owner.tick()
        self.assertFalse(self.owner.phase)
        self.pause.call_async.assert_not_called()
        self.action.send_goal_async.assert_not_called()

    def test_operator_stopping_or_rearming_after_press_invalidates_old_request(self):
        self.feedback('VR', token='a')
        self.press('VR', 'a')
        self.pause.call_async.return_value.set_result(Mock(success=True))
        self.feedback('HOLD', epoch=10)
        self.owner.tick()
        self.action.send_goal_async.assert_not_called()
        self.assertFalse(self.owner.phase)

        self.feedback('HOLD', epoch=12)
        self.press('HOLD', epoch=12)
        self.feedback('HOLD', epoch=13)
        self.owner.tick()
        self.action.send_goal_async.assert_not_called()

    def test_pause_error_or_service_unavailable_cannot_start_motion(self):
        self.feedback('VR', token='a')
        self.pause.service_is_ready.return_value = False
        self.press('VR', 'a')
        self.assertFalse(self.owner.phase)
        self.pause.service_is_ready.return_value = True
        self.press('VR', 'a')
        self.pause.call_async.return_value.set_result(Mock(success=False, message='服务拒绝'))
        self.feedback('HOLD', epoch=9)
        self.owner.tick()
        self.assertFalse(self.owner.phase)
        self.action.send_goal_async.assert_not_called()

    def test_panel_confirmation_suppresses_live_and_queued_presses(self):
        panel = SimpleNamespace(startup=self.owner, state={'robot_mode': 'HOLD'}, pending=[],
                                confirming=False, received=time.monotonic(), reply=Mock())
        self.owner.operator_busy = lambda: panel.confirming or bool(panel.pending)
        self.feedback('HOLD')
        during_dialog = []

        def nested_events(*args):
            self.assertTrue(panel.confirming)
            self.press('HOLD')
            self.assertFalse(self.owner.phase)
            during_dialog.append(time.monotonic())
            return QMessageBox.No

        with patch.object(QMessageBox, 'question', side_effect=nested_events):
            Panel.call(panel, 'motor', True)
        self.press('HOLD', stamp=during_dialog[0])
        self.owner.tick()
        self.action.send_goal_async.assert_not_called()
        self.press('HOLD')
        self.owner.tick()
        self.action.send_goal_async.assert_called_once()
