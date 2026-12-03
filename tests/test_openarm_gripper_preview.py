import tempfile
import unittest
import xml.etree.ElementTree as ET
import math
import time
from pathlib import Path
from unittest.mock import Mock, patch

import numpy as np

from openarm_console.agent import Motor
from openarm_live_pc.model import JOINT_NAMES, PinocchioModel, map_feedback
from openarm_motion.backend import CANBackend, SimBackend
from openarm_motion.engine import Engine
from openarm_motion.trajectory import Trajectory
from openarm_motion_pc import prepare


class GripperPreviewTest(unittest.TestCase):
    def test_opening_presets_spread_both_fingers_without_moving_the_other_hand(self):
        with tempfile.TemporaryDirectory() as folder, patch.object(prepare, 'ROOT', Path(folder)):
            urdf, srdf, config = prepare.prepare()
        model = PinocchioModel(urdf)
        groups = ET.fromstring(srdf)
        rest = dict.fromkeys(JOINT_NAMES, 0.)
        neutral = model.fk(rest)
        # Compare points along the fingers, since their rotating hinges stay fixed.
        tip = np.array([0., 0., -.10])
        for side, other in [('left', 'right'), ('right', 'left')]:
            joint = f'openarm_{side}_finger_joint1'
            group = f'{side}_gripper'
            presets = {s.get('name'): float(s.find(f"joint[@name='{joint}']").get('value'))
                       for s in groups.findall(f"group_state[@group='{group}']")}
            nominal = config['joints'][joint]
            self.assertEqual(presets['closed'], 0.)
            self.assertEqual(presets['open'], nominal['nominal_upper' if side == 'left' else 'nominal_lower'])
            gaps = []
            for fraction in (0., .5, 1.):
                poses = model.fk({**rest, joint: fraction * presets['open']})
                fingers = [f'openarm_{side}_ee_link{i}' for i in (1, 2)]
                gaps.append(np.linalg.norm(poses[fingers[0]].act(tip) - poses[fingers[1]].act(tip)))
                for i, finger in enumerate(fingers, 1):
                    if fraction:
                        self.assertGreater(np.linalg.norm(poses[finger].act(tip) - neutral[finger].act(tip)), .01)
                    opposite = f'openarm_{other}_ee_link{i}'
                    np.testing.assert_allclose(poses[opposite].homogeneous, neutral[opposite].homogeneous)
            self.assertLess(gaps[0], gaps[1])
            self.assertLess(gaps[1], gaps[2])


class GripperHardwareMappingTest(unittest.TestCase):
    # Independent expectations from the physical endpoint log (motor degrees).
    endpoints = [('left', 0.185784, -85.646415, 0.7854),
                 ('right', 1.234917, 81.712166, -0.7854)]

    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder, patch.object(prepare, 'ROOT', Path(folder)):
            _, _, cls.config = prepare.prepare()

    def test_can_wire_targets_and_feedback_agree_at_each_slider_position(self):
        sim = SimBackend(self.config)
        for side, closed, opened, model_open in self.endpoints:
            name = f'openarm_{side}_finger_joint1'
            bus = Mock(info=dict(name='fixture', fd=True, up=True, state='ERROR-ACTIVE'),
                       error='', external_control=0)
            motor = Motor(8, known=True)
            io = CANBackend.__new__(CANBackend)
            io.config = self.config
            io.bindings = {name: (bus, motor)}
            for fraction in [0., .5, 1., 1.06]:
                model = fraction * .95 * model_open
                io.command(name, model, 0., 1.)
                payload = bus.send.call_args.args[0][8:16]
                sent = (int.from_bytes(payload[:2], 'big') / 65535 * 2 - 1) * motor.limits[0]
                target = math.radians(closed + min(fraction, 1.) * .95 * (opened - closed))
                self.assertAlmostEqual(sent, target, delta=2*motor.limits[0]/65535)
                self.assertLessEqual((math.degrees(sent)-closed)/(opened-closed), .95)
                motor.state = dict(position_rad=sent, velocity=.2, torque=.3, status=0, mos_temp=20, rotor_temp=20)
                state = io.state()[name]
                self.assertAlmostEqual(state['q'], min(fraction, 1.)*.95*model_open, delta=.0004)
                snap = sim.snapshot()
                b = next(b for b in snap['buses'] if b['channel'] == (1 if side=='left' else 0))
                b['motors'][7].update(motor.state)
                positions, velocities, effort, raw = map_feedback(snap)
                self.assertEqual(positions[name], state['q'])
                self.assertEqual(velocities[name], state['v'])
                self.assertEqual(effort[name], state['torque'])
                self.assertEqual(raw[name]['position_rad'], sent)
                self.assertAlmostEqual(state['v']*state['torque'], .2*.3)

    def test_manual_full_open_is_visible_and_cannot_arm_or_be_a_goal(self):
        for side, closed, opened, model_open in self.endpoints:
            name = f'openarm_{side}_finger_joint1'
            sim = SimBackend(self.config)
            sim.motors[name]['q'] = model_open
            q, _, _, raw = map_feedback(sim.snapshot())
            self.assertAlmostEqual(math.degrees(raw[name]['position_rad']), opened)
            self.assertAlmostEqual(q[name], model_open)
            engine = Engine(sim, self.config, lambda *args, **kwargs: None)
            with self.assertRaisesRegex(ValueError, '超过执行开度'):
                engine.arm(q)
            self.assertFalse(sim.frames)
            path = dict(joint_names=[name], points=[dict(time=0., positions=[0.]),
                        dict(time=10., positions=[model_open])])
            with self.assertRaisesRegex(ValueError, 'working opening'):
                Trajectory(path, self.config)
            path['points'][1]['positions'] = [math.copysign(math.radians(42.75), model_open)]
            Trajectory(path, self.config)
            sim.motors[name]['q'] = model_open * .5
            engine.arm(map_feedback(sim.snapshot())[0])
            self.assertAlmostEqual(sim.commands[name][0], model_open * .5)
            # Stopping after a small physical overshoot keeps the target inside.
            sim.motors[name].update(q=.97*model_open, time=time.monotonic())
            engine.stop()
            self.assertAlmostEqual(engine.hold[name], .95*model_open)
