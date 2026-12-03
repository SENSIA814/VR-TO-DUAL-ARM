import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

from openarm_live_pc.model import PinocchioModel
from openarm_motion.backend import CANBackend
from openarm_motion.engine import Engine
from openarm_motion.gravity import GravityFeedforward
from openarm_motion.trajectory import Trajectory
from openarm_motion_pc import prepare
from tests.test_openarm_motion import Clock, IO, data


class GravityControlTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with tempfile.TemporaryDirectory() as folder, patch.object(prepare, 'ROOT', Path(folder)):
            cls.xml, _, cls.config = prepare.prepare(.35)

    def setUp(self):
        self.clock = Clock()
        self.io = IO(self.clock)
        self.gravity = GravityFeedforward(self.xml, self.config)

    def test_model_indices_and_fingers_match_potential_energy_gradient(self):
        import pinocchio as pin
        reference = PinocchioModel(self.xml)
        state = self.io.state()
        for i, name in enumerate(state):
            state[name]['q'] = math.sin(i*.7)*.65
        g, ff = self.gravity.evaluate(state, 1.)
        q = pin.neutral(reference.model)
        for n, m in state.items():
            q[reference.indices[n]] = m['q']
        for n,(source,k,b) in reference.mimics.items():
            q[reference.indices[n]] = state[source]['q']*k+b
        self.assertEqual(set(g),set(self.config['arm_names']))
        for n,value in g.items():
            idx = reference.indices[n]
            before, after = q.copy(), q.copy()
            before[idx] -= 1e-6
            after[idx] += 1e-6
            energy = lambda x: pin.computePotentialEnergy(reference.model, reference.data, x)
            self.assertAlmostEqual(value, (energy(after)-energy(before))/2e-6, places=6)
            trim = (-.3 if '_left_' in n else .3) if n.endswith('joint7') else 0.
            self.assertAlmostEqual(ff[n], .35*value + trim)

    def test_clamp_ramp_and_signed_can_payload(self):
        state = self.io.state()
        name = 'openarm_left_joint4'
        state[name]['q'] = 1.2
        state[name]['limits'] = [12.5, 10., .05]
        g, ff = self.gravity.evaluate(state,.5)
        self.assertGreater(abs(g[name]), .5)
        self.assertAlmostEqual(abs(ff[name]), .025)
        bus = Mock(info={'fd':True})
        motor = Mock(id=4,limits=[12.5,10.,28.])
        backend = CANBackend.__new__(CANBackend)
        backend.config,backend.bindings = self.config,{name:(bus,motor)}
        for target in (0.,2.5,-3.25):
            backend.command(name,.1,0.,1.,torque_ff=target)
            wire = bus.send.call_args.args[0][8:16]
            code = int.from_bytes(wire[-2:],'big') & 4095
            self.assertEqual(code, int((target+28.)/56.*4095))
        finger = 'openarm_left_finger_joint1'
        backend.bindings[finger]=(bus,motor)
        with self.assertRaises(ValueError):backend.command(finger,0.,0.,1.,torque_ff=.1)

    def test_enable_preload_ramp_hold_and_stale_feedback(self):
        self.io.command=Mock()
        e=Engine(self.io,self.config,lambda *a,**kw:None,self.clock,gravity=self.gravity)
        e.arm({n:m['q'] for n,m in self.io.state().items()})
        self.assertTrue(all(not call.kwargs for call in self.io.command.call_args_list))
        for i in range(1,106):
            self.clock.t+=.01
            self.io.fresh()
            e.last_ping=self.clock()
            e.tick()
            self.assertAlmostEqual(e.diagnostics['gravity_ramp'], min(1.,i*.01))
        self.assertEqual(e.mode,'HOLD')
        self.assertEqual(len(e.diagnostics['torque_ff_nm']),14)
        e.start('gravity-trajectory',Trajectory(data(),self.config))
        joint='openarm_left_joint2'
        self.io.motors[joint].update(q=.5,v=2.2)
        self.clock.t+=.01
        self.io.fresh()
        e.tick()
        self.assertEqual(e.mode,'EXECUTING')
        self.assertGreater(abs(e.diagnostics['position_errors'][joint]),.2)
        self.assertEqual(e.diagnostics['actual_velocities'][joint],2.2)
        _,ff=self.gravity.evaluate(self.io.state(),1.)
        self.assertAlmostEqual(e.diagnostics['torque_ff_nm'][joint],ff[joint])
        self.assertTrue(all(m['status']==1 for m in self.io.motors.values()))
        previous=self.io.command.call_count
        self.clock.t+=.19
        e.tick()
        self.assertEqual(e.mode,'FAULT')
        self.assertEqual(previous,self.io.command.call_count)
