import json
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET
import zipfile

from openarm_motion.trajectory import Trajectory
from openarm_motion_pc.prepare import prepare


class PlanningLimitsTest(unittest.TestCase):
    def test_rviz_model_ik_and_board_trajectory_share_all_sixteen_limits(self):
        with tempfile.TemporaryDirectory() as folder:
            urdf, _, cfg = prepare(log_dir=folder)
            with zipfile.ZipFile(Path(folder) / 'motion.pyz') as archive:
                board = json.loads(archive.read('settings.json'))
                self.assertIn('openarm_motion/planning_limits.py', archive.namelist())
                gravity_model = ET.fromstring(archive.read('gravity.urdf'))
        model = ET.fromstring(urdf)
        # Expected values from the operator's table, including mirrored joints.
        sides = {
            'left': [(-160,60),(-170,10),(-90,90),(0,120),(-90,90),(-45,45),(-90,90),(0,42.75)],
            'right': [(-60,160),(-10,170),(-90,90),(0,120),(-90,90),(-45,45),(-90,90),(-42.75,0)],
        }
        for side, bounds in sides.items():
            arm = [n for n in cfg['arm_names'] if f'_{side}_' in n]
            finger = f'openarm_{side}_finger_joint1'
            for name, (low, high) in zip(arm + [finger], bounds):
                names = [finger] if name == finger else arm
                xml_limit = model.find(f"joint[@name='{name}']/limit")
                for lo_end, degrees in [(True, low), (False, high)]:
                    key = 'lower' if lo_end else 'upper'
                    value = math.radians(degrees)
                    with self.subTest(name=name, degrees=degrees):
                        self.assertAlmostEqual(float(xml_limit.get(key)), value)
                        self.assertAlmostEqual(cfg['joints'][name]['nominal_' + key], value)
                        self.assertEqual(cfg['joints'][name], board['joints'][name])
                        goal = [value if n == name else 0. for n in names]
                        payload = dict(joint_names=names, points=[
                            dict(time=0., positions=[0.]*len(names)),
                            dict(time=20., positions=goal)])
                        Trajectory(payload, board)
                        goal[names.index(name)] += math.radians(-.001 if lo_end else .001)
                        with self.assertRaises(ValueError):
                            Trajectory(payload, board)
            j4 = f'openarm_{side}_joint4'
            self.assertAlmostEqual(math.degrees(float(gravity_model.find(f"joint[@name='{j4}']/limit").get('upper'))), 140., places=2)
            self.assertAlmostEqual(math.degrees(board['joints'][j4]['lower']), -5.)
