import copy
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout
import io
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import numpy as np
import pinocchio as pin

from openarm_live_pc.model import JOINT_NAMES, PinocchioModel, build_description
from openarm_motion.backend import SimBackend
from openarm_motion.planning_limits import PLANNING_LIMITS
from openarm_motion_pc import hand_guiding
from openarm_motion_pc.teach_planning import ARM_JOINT_NAMES
from openarm_motion_pc.teach_points import BASE, TIPS, load_points, measured_point, points_file, save_point


class TeachPointsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.urdf = build_description()
        cls.model = PinocchioModel(cls.urdf)

    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.folder = Path(tmp.name)
        self.path = points_file(self.folder, False)
        self.q = {n: .01 * i for i, n in enumerate(JOINT_NAMES)}
        self.q['openarm_right_finger_joint1'] = -.21
        sim = SimBackend({'joints': dict.fromkeys(JOINT_NAMES), 'sim_initial_positions': self.q})
        for n in JOINT_NAMES:
            sim.enable(n)
        self.snapshot = dict(sim.snapshot(), mode='HAND_GUIDING', monotonic=103.5,
                             diagnostics={}, reason='', preflight_error='')
        self.session = Mock(latest=self.snapshot, error='')
        self.session.fresh.return_value = True
        self.session.stop_event.is_set.return_value = False

    def test_measured_angles_and_both_pinocchio_poses_share_snapshot(self):
        with patch('openarm_motion_pc.teach_points.time.time', return_value=1234.):
            point = measured_point(self.session, self.model)
        self.assertEqual((point['time'], point['snapshot_monotonic']), (1234., 103.5))
        for n, value in self.q.items():
            self.assertAlmostEqual(point['positions'][n], value)
        transforms = self.model.fk(self.q)
        for side, tip in TIPS.items():
            pose = point['end_effectors'][side]
            self.assertEqual((pose['frame'], pose['reference_frame']), (tip, BASE))
            transform = transforms[BASE].inverse() * transforms[tip]
            np.testing.assert_allclose(pose['xyz_m'], transform.translation)
            np.testing.assert_allclose(pin.Quaternion(np.array(pose['xyzw'])).matrix(), transform.rotation,
                                       atol=1e-12)

    def test_missing_invalid_or_stale_feedback_rejected(self):
        self.session.fresh.return_value = False
        with self.assertRaises(ValueError):
            measured_point(self.session, self.model)
        self.session.fresh.return_value = True
        for case in ('FAULT', 'DISABLED', 'ARMING', 'motor missing', 'feedback stale',
                     'partial enable', 'invalid angle', 'bus down'):
            with self.subTest(case=case):
                snap = copy.deepcopy(self.snapshot)
                motor = snap['buses'][0]['motors'][-1]
                if case == 'motor missing':
                    snap['buses'][0]['motors'].pop()
                elif case == 'feedback stale':
                    motor['age_ms'] = 181.
                elif case == 'partial enable':
                    motor['status'] = 0
                elif case == 'invalid angle':
                    motor['position_rad'] = float('nan')
                elif case == 'bus down':
                    snap['buses'][0]['up'] = False
                else:
                    snap['mode'] = case
                self.session.latest = snap
                with self.assertRaises(ValueError):
                    measured_point(self.session, self.model)

    def test_14_arm_targets_accept_exact_limits_and_reject_outside_without_writing(self):
        point = measured_point(self.session, self.model)
        # Grippers are measurements for reference, outside their own target ranges here.
        point['positions'].update(openarm_left_finger_joint1=-.01, openarm_right_finger_joint1=.02)
        for i, towards in enumerate((-math.inf, math.inf)):
            bounded = copy.deepcopy(point)
            for arm in ARM_JOINT_NAMES:
                bounded['positions'][arm] = PLANNING_LIMITS[arm][i]
            save_point(self.path, False, 1, bounded, replace=bool(i))
            self.assertEqual(load_points(self.path, False)[1], bounded)
            before = self.path.read_bytes()
            for arm in ARM_JOINT_NAMES:
                with self.subTest(arm=arm, bound=i):
                    outside = copy.deepcopy(bounded)
                    outside['positions'][arm] = math.nextafter(PLANNING_LIMITS[arm][i], towards)
                    label = ('左' if '_left_' in arm else '右') + ' J' + arm[-1]
                    with self.assertRaisesRegex(ValueError, label + ' 实测.*可规划范围'):
                        save_point(self.path, False, 2, outside)
                    with self.assertRaisesRegex(ValueError, label):
                        save_point(self.path, False, 1, outside, replace=True)
                    self.assertEqual(self.path.read_bytes(), before)

    def test_existing_bad_point_can_be_corrected_without_removing_other_legacy_points(self):
        good = measured_point(self.session, self.model)
        old = copy.deepcopy(good)
        old['positions']['openarm_left_joint4'] = -.02
        with self.assertRaisesRegex(ValueError, '左 J4'):
            save_point(self.path, False, 1, old)
        self.assertFalse(self.path.exists())
        self.path.write_text(json.dumps(dict(version=1, simulation=False, points={'1':old, '2':old})))
        before = self.path.read_bytes()
        with self.assertRaisesRegex(ValueError, '左 J4'):
            save_point(self.path, False, 1, old, replace=True)
        self.assertEqual(self.path.read_bytes(), before)
        save_point(self.path, False, 1, good, replace=True)
        self.assertEqual(load_points(self.path, False), {1:good, 2:old})

    def test_positive_slots_atomic_replace_and_separate_simulation_data(self):
        point = measured_point(self.session, self.model)
        self.assertFalse(load_points(self.path, False))
        with self.assertRaises(ValueError):
            save_point(self.path, False, 0, point)
        save_point(self.path, False, 1, point)
        original = self.path.read_bytes()
        replacement = dict(point, time=point['time'] + 10)
        with self.assertRaisesRegex(ValueError, 'replace 1'):
            save_point(self.path, False, 1, replacement)
        with self.assertRaisesRegex(ValueError, '尚未记录'):
            save_point(self.path, False, 2, replacement, replace=True)
        with patch('openarm_motion_pc.teach_points.os.replace', side_effect=OSError('disk offline')):
            with self.assertRaises(OSError):
                save_point(self.path, False, 1, replacement, replace=True)
        self.assertEqual(self.path.read_bytes(), original)
        save_point(self.path, False, 1, replacement, replace=True)
        self.assertEqual(load_points(self.path, False), {1: replacement})
        with self.assertRaises(ValueError):
            load_points(self.path, True)
        sim_path = points_file(self.folder, True)
        save_point(sim_path, True, 2, point)
        self.assertEqual(load_points(sim_path, True), {2: point})
        self.assertEqual(set(load_points(self.path, False)), {1})

    def test_malformed_file_is_reported_without_overwriting_it(self):
        point = measured_point(self.session, self.model)
        broken = dict(point, positions={})
        data = json.dumps(dict(version=1, simulation=False, points={'1': broken}))
        self.path.write_text(data)
        with self.assertRaisesRegex(ValueError, '16'):
            save_point(self.path, False, 2, point)
        self.assertEqual(self.path.read_text(), data)

    def test_concurrent_writers_preserve_each_other_slots(self):
        point = measured_point(self.session, self.model)
        with ThreadPoolExecutor(max_workers=4) as pool:
            list(pool.map(lambda n: save_point(self.path, False, n, point), range(1, 9)))
        self.assertEqual(set(load_points(self.path, False)), set(range(1, 9)))

    def test_console_records_lists_rerecords_and_survives_a_write_error(self):
        commands = io.StringIO('1\n1\nreplace 1\nlist\n2\n3\nreplace 1\nstatus\nquit\n')
        stdout = io.StringIO()
        attempts = 0
        def flaky_store(path, simulation, number, point, **kwargs):
            nonlocal attempts
            attempts += 1
            if number == 2:
                raise OSError('disk offline')
            if attempts in (5, 6):
                point['positions']['openarm_left_joint2'] = .3
            save_point(path, simulation, number, point, **kwargs)
        self.snapshot['diagnostics'] = {'arm_phase': {}}
        with (patch.object(hand_guiding, 'FOLDER', self.folder),
              patch.object(hand_guiding, 'prepare', return_value=(self.urdf, '', {'gravity_scale': 1.})),
              patch.object(hand_guiding, 'Session', return_value=self.session),
              patch.object(hand_guiding, 'save_point', side_effect=flaky_store),
              patch.object(hand_guiding.sys, 'stdin', commands),
              patch.object(hand_guiding.select, 'select', return_value=([commands], [], [])),
              redirect_stdout(stdout)):
            hand_guiding.run(True)
        for message in ('已记录点 1', 'replace 1', '已重录点 1', '已记录编号： 1', '点 2 未记录：disk offline',
                        '点 3 未记录：左 J2 实测', '点 1 未覆盖：左 J2 实测', 'HAND_GUIDING'):
            self.assertIn(message, stdout.getvalue())
        saved = load_points(points_file(self.folder, True), True)
        self.assertEqual(set(saved), {1})
        self.assertEqual(saved[1]['positions']['openarm_left_joint2'], self.q['openarm_left_joint2'])
        self.assertFalse(self.path.exists())
        self.session.rpc.assert_not_called()
