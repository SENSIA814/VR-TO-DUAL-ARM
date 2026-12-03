import io
import math
from contextlib import redirect_stderr
import tempfile
import unittest
from xml.etree import ElementTree as ET

from openarm_live_pc.model import JOINT_NAMES
from openarm_motion_pc.prepare import prepare
from openarm_motion_pc.teach_planning import ARM_JOINT_NAMES, plannable_points


class TaughtPlanningTests(unittest.TestCase):
    def test_moveit_loads_numbered_targets_in_order_and_only_commands_arms(self):
        q = dict.fromkeys(JOINT_NAMES, 0.)
        q['openarm_right_finger_joint1'] = .01  # Recorded finger angle is not an arm goal.
        left = 'openarm_left_joint4'
        points = {10: {'positions': {**q, left: .2}}, 2: {'positions': q},
                  3: {'positions': {**q, left: -.04}}}
        with tempfile.TemporaryDirectory() as folder, redirect_stderr(io.StringIO()) as err:
            _, srdf, _ = prepare(taught_points=points, log_dir=folder)
        group = ET.fromstring(srdf).findall("group_state[@group='both_arms']")
        targets = [s for s in group if s.get('name').startswith('keypoint_')]
        self.assertEqual([s.get('name') for s in targets], ['keypoint_2', 'keypoint_10'])
        for target, number in zip(targets, (2, 10)):
            actual = {j.get('name'): float(j.get('value')) for j in target.findall('joint')}
            self.assertEqual(actual, {n: points[number]['positions'][n] for n in ARM_JOINT_NAMES})
        self.assertIn('示教点 3', err.getvalue())
        self.assertIn('左 J4', err.getvalue())
        self.assertEqual(points[3]['positions'][left], -.04)

    def test_corrupt_arm_measurement_is_never_emitted_as_a_planning_goal(self):
        q = dict.fromkeys(JOINT_NAMES, 0.)
        for invalid in (None, math.nan, math.inf):
            with self.subTest(invalid=invalid):
                accepted, rejected = plannable_points({1: {'positions': {**q, ARM_JOINT_NAMES[0]: invalid}}})
                self.assertFalse(accepted)
                self.assertIn(1, rejected)
