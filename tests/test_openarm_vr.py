import json
import unittest
from unittest.mock import Mock, patch
import numpy as np
import pinocchio as pin
from std_msgs.msg import String
from openarm_motion.stream import Stream
from openarm_motion.engine import Engine
from openarm_motion.trajectory import Trajectory
from openarm_vr.control import Controller,controllers,relative_pose
from openarm_vr.recovery import ClutchRecovery
from openarm_vr.startup_pose import READY
from openarm_motion.gripper import GRIPPERS
from tests.test_openarm_motion import Clock,IO,CONFIG,data


class StreamTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock();self.io=IO(self.clock);self.events=[]
        self.engine=Engine(self.io,CONFIG,lambda k,**v:self.events.append((k,v)),self.clock)
        self.q={n:m['q'] for n,m in self.io.motors.items()}
        self.stream=Stream('test',self.q,CONFIG,self.clock())
    def packet(self,seq=1):
        q=dict(self.q);names=CONFIG['arm_names'][:7]
        for n in names:q[n]+=.1
        return dict(token='test',sequence=seq,reference_monotonic=self.clock(),positions=q,active=names)
    def tick(self,dt=.01):
        self.clock.t+=dt;self.io.fresh();self.engine.last_ping=self.clock();self.engine.tick()
    def arm(self):
        self.engine.arm(self.q)
        for _ in range(110):self.tick()
    def test_wrong_session_replay_stale_and_nan_rejected(self):
        self.stream.update(self.packet(),self.clock())
        bad=[]
        for key,value in [('token','old'),('sequence',1),('reference_monotonic',self.clock()-.31)]:
            p=self.packet(2);p[key]=value;bad.append(p)
        p=self.packet(2);p['positions'][CONFIG['arm_names'][0]]=float('nan');bad.append(p)
        p=self.packet(2);p['active']=CONFIG['arm_names'][:3];bad.append(p)
        for p in bad:
            with self.assertRaises(ValueError):self.stream.update(p,self.clock())
    def test_continuous_position_velocity_and_held_other_arm(self):
        self.stream.update(self.packet(),self.clock());previous=dict(self.stream.q)
        for _ in range(160):
            self.clock.t+=.01;sample=self.stream.sample(self.clock())
            for n,(q,v,a) in sample.items():
                self.assertLessEqual(abs(q-previous[n]),CONFIG['joints'][n]['planning_velocity']*.01+1e-9)
                self.assertLessEqual(abs(v),CONFIG['joints'][n]['planning_velocity']+1e-9)
            for n in CONFIG['arm_names'][7:]:self.assertEqual(sample[n][0],self.q[n])
            previous={n:s[0] for n,s in sample.items()}
        self.assertAlmostEqual(previous[CONFIG['arm_names'][0]],self.q[CONFIG['arm_names'][0]]+.1,places=4)
    def test_release_freezes_last_command_not_measured_pose(self):
        self.stream.update(self.packet(),self.clock());self.clock.t+=.01;self.stream.sample(self.clock())
        held=dict(self.stream.q);p=self.packet(2);p['active']=[];self.stream.update(p,self.clock())
        self.clock.t+=.01;sample=self.stream.sample(self.clock())
        self.assertEqual({n:s[0] for n,s in sample.items()},held)

    def test_each_finger_can_move_with_both_arms_inactive(self):
        for sequence,(side,delta) in enumerate([('left',.1),('right',-.1)],start=1):
            joint=f'openarm_{side}_finger_joint1'
            held=dict(self.stream.q)
            packet=self.packet(sequence)
            packet.update(positions=dict(held),active=[joint])
            packet['positions'][joint]+=delta
            self.stream.update(packet,self.clock())
            for _ in range(100):
                self.clock.t+=.01
                self.stream.sample(self.clock())
            self.assertAlmostEqual(self.stream.q[joint],held[joint]+delta,places=4)
            for other in held.keys()-{joint}:
                self.assertEqual(self.stream.q[other],held[other])
    def test_source_timeout_keeps_motors_enabled_and_invalidates_stream(self):
        self.arm();self.engine.start_stream('test')
        self.engine.stream.update(self.packet(),self.clock())
        for _ in range(31):self.tick()
        self.assertEqual(self.engine.mode,'HOLD');self.assertIsNone(self.engine.stream)
        self.assertTrue(all(m['status']==1 for m in self.io.motors.values()))
        self.assertFalse(any(f[0]=='disable' for f in self.io.frames))
        with self.assertRaises(ValueError):self.engine.start('batch',Trajectory(data(q=.2),CONFIG))

    def test_only_timed_out_stream_may_resume_at_held_command(self):
        self.arm()
        wrist = 'openarm_right_joint7'
        self.io.motors[wrist]['q'] = self.q[wrist] + .21
        self.engine.start_stream('old')
        for _ in range(31):self.tick()
        held=dict(self.engine.hold)
        self.assertEqual(held[wrist], self.q[wrist])
        self.assertEqual(self.engine.vr_resume_token,'old')
        for token,stamp in [('other',self.clock()),('old',self.clock()-.4)]:
            with self.assertRaises(ValueError):self.engine.resume_stream('fresh',token,stamp)
        self.engine.resume_stream('fresh','old',self.clock())
        self.assertEqual(self.engine.stream.q,held)
        self.assertEqual(self.engine.stream.active,set())
        self.assertIsNone(self.engine.vr_resume_token)
        with self.assertRaises(ValueError):self.engine.stream.update(self.packet(),self.clock())
        self.engine.stop_stream('operator pause')
        with self.assertRaises(ValueError):self.engine.resume_stream('again','fresh',self.clock())

    def test_operator_pause_revokes_pending_reclutch(self):
        self.arm();self.engine.start_stream('old')
        for _ in range(31):self.tick()
        self.engine.stop_stream('operator pause')
        self.assertEqual(self.engine.reason,'operator pause')
        with self.assertRaises(ValueError):self.engine.resume_stream('fresh','old',self.clock())
    def test_vr_does_not_bypass_explicit_enable_or_hardware_faults(self):
        with self.assertRaises(ValueError):self.engine.start_stream('test')
        self.assertEqual(self.io.frames,[])
        self.arm();self.engine.start_stream('test')
        self.io.motors[CONFIG['arm_names'][0]]['status']=8;self.tick()
        self.assertEqual(self.engine.mode,'FAULT');self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_zero_side_margin_can_only_recover_inward(self):
        n='openarm_left_joint4';q=dict(self.q);q[n]=-.06
        stream=Stream('test',q,CONFIG,self.clock());p=self.packet();p['positions'][n]=-.03
        stream.update(p,self.clock())
        p['sequence']=2;p['positions'][n]=-.07
        with self.assertRaises(ValueError):stream.update(p,self.clock())

    def test_vr_session_preflight_rejects_model_excursion(self):
        self.engine.config=dict(CONFIG,vr_session=True)
        joint='openarm_left_joint2'
        self.io.motors[joint]['q']=CONFIG['joints'][joint]['upper']+.01
        with self.assertRaisesRegex(ValueError,'outside model'):
            self.engine.check(require_disabled=True)

    def test_measured_speed_does_not_disable_vr_or_interrupt_output(self):
        self.engine.config = dict(CONFIG, vr_session=True)
        self.arm()
        finger = 'openarm_left_finger_joint1'
        arm = 'openarm_right_joint2'
        # Encoder peak from the gripper incident, expressed in model rad/s.
        self.io.motors[finger]['v'] = 0.533882
        self.engine.start_stream('test')
        self.io.motors[arm]['v'] = -2.1
        packet = self.packet()
        packet['active'].append(finger)
        packet['positions'][finger] += .1
        self.engine.stream.update(packet, self.clock())
        for _ in range(3):
            before = len(self.io.frames)
            self.tick()
            self.assertEqual(self.engine.mode, 'VR')
            commanded = {frame[1] for frame in self.io.frames[before:] if frame[0] == 'command'}
            self.assertEqual(commanded, set(self.io.motors))
            for joint in (finger, arm):
                self.assertEqual(self.engine.diagnostics['actual_velocities'][joint], self.io.motors[joint]['v'])
        self.assertGreater(self.engine.diagnostics['desired_positions'][finger], self.q[finger])
        self.assertTrue(all(m['status'] == 1 for m in self.io.motors.values()))
        self.assertFalse(any(frame[0] == 'disable' for frame in self.io.frames))

    def test_active_stream_preserves_position_and_feedback_guards(self):
        for field,value,reason in [('q',.19,'outside model'),('v',float('nan'),'invalid feedback')]:
            with self.subTest(reason=reason):
                self.setUp();self.arm()
                self.engine.start_stream('test')
                self.io.motors['openarm_left_joint2'][field]=value
                self.tick()
                self.assertEqual(self.engine.mode,'FAULT')
                self.assertIn(reason,self.engine.reason)

    def test_right_wrist_tracking_error_is_recorded_while_vr_continues(self):
        self.engine.config = dict(CONFIG, vr_session=True)
        wrist = 'openarm_right_joint7'
        target, measured = 1.36266, 1.1614
        self.q[wrist] = self.io.motors[wrist]['q'] = target
        self.arm()
        self.engine.start_stream('test')
        packet = self.packet()
        packet.update(positions=dict(self.q), active=CONFIG['arm_names'][7:])
        self.engine.stream.update(packet, self.clock())
        self.io.motors[wrist]['q'] = measured
        before = len(self.io.frames)
        self.tick()

        self.assertEqual(self.engine.mode, 'VR')
        commands = {frame[1]: frame[2] for frame in self.io.frames[before:] if frame[0] == 'command'}
        self.assertEqual(set(commands), set(self.io.motors))
        self.assertEqual(commands[wrist], target)
        self.assertTrue(all(m['status'] == 1 for m in self.io.motors.values()))
        self.assertFalse(any(frame[0] == 'disable' for frame in self.io.frames))
        diagnostic = self.engine.diagnostics
        self.assertEqual(diagnostic['actual_positions'][wrist], measured)
        self.assertEqual(diagnostic['desired_positions'][wrist], target)
        self.assertAlmostEqual(diagnostic['position_errors'][wrist], .20126)
        self.assertEqual(diagnostic['max_error_joint'], wrist)


class MappingTests(unittest.TestCase):
    def setUp(self):
        self.now=10.
        self.sequence=0
        self.actual=dict.fromkeys(CONFIG['joints'],0.)
        self.left='openarm_left_joint1'
        self.right='openarm_right_joint1'
        self.fingers=CONFIG['gripper_names']
        # Only ROS I/O and Cartesian kinematics are stand-ins. Exercise the
        # controller's real anchoring, checks, publication and mode transitions.
        self.node=node=Controller.__new__(Controller)
        node.config=CONFIG
        node.robot=dict(live=True,simulation=True,mode='DISABLED',positions=self.actual)
        node.input={};node.input_received=node.robot_received=0.
        node.right_a_pressed=None
        node.preview_return_stamp=None
        node.return_ready=Mock()
        node.enabled=False
        node.was_live=False
        node.pending_release={'left','right'}
        node.recovery=ClutchRecovery();node.held_fingers=set()
        node.refs={}
        node.preview_positions=None
        node.last_ghost_time=0.
        node.generation=node.output_sequence=node.iterations=0
        node.last_log=float('inf')
        node.error=node.message=''
        node.model=Mock()
        node.model.fk.side_effect=lambda q:{
            f'openarm_{side}_ee_base_link':pin.SE3(np.eye(3),np.array([q[f'openarm_{side}_joint1'],0.,0.]))
            for side in ('left','right')}
        def solve(side,goal,base):
            arm={n:base[n] for n in CONFIG['arm_names'] if f'_{side}_' in n}
            arm[f'openarm_{side}_joint1']=float(goal.translation[0])
            return arm
        node.preview_ik=Mock()
        node.preview_ik.solve.side_effect=solve
        node.valid=Mock()
        node.preview=Mock()
        node.target=Mock()
        node.ghost=Mock()
        node.output=Mock()
        clock=patch('openarm_vr.control.time.monotonic',side_effect=lambda:self.now)
        clock.start()
        self.addCleanup(clock.stop)

    def send_input(self,left=(0.,False,0.),right=(0.,False,0.),*,right_a=None,left_x=None,
                   sequence=None,dt=.025,refresh_robot=True):
        self.sequence+=1
        self.now+=dt
        node=self.node
        devices=[]
        for side,hand in [('left',left),('right',right)]:
            if hand is None:
                continue
            x,grip,trigger=hand
            buttons=[dict(value=trigger),dict(pressed=grip)]
            face=right_a if side=='right' else left_x
            if face is not None:
                buttons.extend([{}, {}, dict(pressed=face)])
            devices.append(dict(role='controller',handedness=side,
                gripPose=dict(position=dict(x=x,y=0.,z=0.),orientation=dict(x=0.,y=0.,z=0.,w=1.)),
                gamepad=dict(buttons=buttons)))
        packet=dict(received_monotonic=self.now,sequence=self.sequence if sequence is None else sequence,devices=devices)
        if refresh_robot:
            node.robot_received=self.now
        node.on_input(String(data=json.dumps(packet)))

    def input_tick(self,left=(0.,False,0.),right=(0.,False,0.)):
        self.send_input(left,right)
        self.node.step()

    def step(self,left=(0.,False,0.),right=(0.,False,0.)):
        node=self.node
        self.input_tick(left,right)
        publisher=node.target if node.enabled else node.preview
        packet=json.loads(publisher.publish.call_args.args[0].data)
        if node.enabled:
            node.robot['diagnostics']={'desired_positions':packet['positions']}
        return packet['positions']

    def test_right_a_edge_publishes_once_for_current_vr_or_hold_epoch(self):
        node = self.node
        node.robot.update(simulation=False, mode='VR', vr_token='following', epoch=8)
        self.send_input(right_a=True)  # Already down on connection.
        self.send_input(right_a=False, left_x=True)
        node.return_ready.publish.assert_not_called()
        self.send_input(right_a=True)
        first = self.now
        seq = self.sequence
        self.send_input(right_a=False, sequence=seq)  # Duplicate release.
        self.send_input(right_a=False, sequence=seq-1)  # Delayed release.
        self.send_input(right_a=True)
        node.return_ready.publish.assert_called_once()
        node.robot.update(mode='HOLD', vr_token=None, vr_resume_token='paused', epoch=9)
        self.send_input(right_a=False)
        self.send_input(right_a=True)
        messages = [json.loads(c.args[0].data) for c in node.return_ready.publish.call_args_list]
        self.assertEqual(messages, [
            dict(monotonic=first, mode='VR', vr_token='following', epoch=8),
            dict(monotonic=self.now, mode='HOLD', vr_token='paused', epoch=9),
        ])
        node.target.publish.assert_not_called()
        node.output.call_async.assert_not_called()

    def test_right_a_requires_release_again_after_tracking_loss(self):
        node = self.node
        node.robot.update(simulation=False, mode='HOLD', epoch=4)
        for interruption in ('right controller absent', 'A button absent', 'input gap'):
            with self.subTest(interruption=interruption):
                node.return_ready.reset_mock()
                self.send_input(right_a=False)
                if interruption == 'right controller absent':
                    self.send_input(right=None)
                elif interruption == 'A button absent':
                    self.send_input()
                self.send_input(right_a=True, dt=.21 if interruption=='input gap' else .025)
                node.return_ready.publish.assert_not_called()
                self.send_input(right_a=False)
                self.send_input(right_a=True)
                node.return_ready.publish.assert_called_once()

    def test_right_a_ignores_ineligible_board_without_deferring_the_click(self):
        node = self.node
        for mode, live, stale in [('DISABLED',True,False), ('FAULT',True,False),
                                  ('HOLD',False,False), ('HOLD',True,True)]:
            with self.subTest(mode=mode,live=live,stale=stale):
                node.robot.update(simulation=False, mode=mode, live=live, epoch=3)
                self.send_input(right_a=False)
                if stale:
                    node.robot_received = self.now-.35
                self.send_input(right_a=True, refresh_robot=not stale)
                node.robot.update(mode='HOLD', live=True)
                self.send_input(right_a=True)
                node.return_ready.publish.assert_not_called()
                self.assertIsNone(node.preview_return_stamp)

    def test_preview_return_resets_arms_preserving_fingers_and_requires_regripping(self):
        node = self.node
        self.step()
        self.step(left=(0.,True,.3),right=(0.,True,.6))
        moved = self.step(left=(.1,True,.3),right=(-.2,True,.6))
        self.assertNotEqual(moved[self.left], READY[self.left])
        self.assertNotEqual(moved[self.right], READY[self.right])
        self.send_input(left=(.1,True,.3),right=(-.2,True,.6),right_a=False)
        node.step()
        self.send_input(left=(.1,True,1.),right=(-.2,True,0.),right_a=True)
        self.assertEqual(node.preview_positions, moved)
        node.step()
        ready = dict(node.preview_positions)
        for joint, angle in READY.items():
            self.assertAlmostEqual(ready[joint], angle)
        for finger in self.fingers:
            self.assertEqual(ready[finger], moved[finger])
        held = self.step(left=(.6,True,.2),right=(.6,True,.7))
        self.assertNotEqual(held[self.fingers[0]], ready[self.fingers[0]])
        for joint, angle in READY.items():
            self.assertAlmostEqual(held[joint], angle)
        self.step(left=(.6,False,.2),right=(.6,False,.7))
        self.assertEqual(self.step(left=(.7,True,.2),right=(.7,True,.7)), held)
        following = self.step(left=(.8,True,.2),right=(.6,True,.7))
        self.assertAlmostEqual(following[self.left], held[self.left]+.1)
        self.assertAlmostEqual(following[self.right], held[self.right]-.1)
        node.return_ready.publish.assert_not_called()
        node.target.publish.assert_not_called()
        node.output.call_async.assert_not_called()

    def test_running_ready_trajectory_displays_feedback_with_grips_still_held(self):
        node=self.node
        node.enabled=True
        node.robot.update(mode='EXECUTING',simulation=False)
        self.input_tick(left=(.2,True,.5),right=(-.3,True,1.))
        shown=json.loads(node.preview.publish.call_args.args[0].data)
        self.assertEqual(shown['positions'],self.actual)
        self.assertFalse(node.enabled)
        node.target.publish.assert_not_called()

    def test_simulated_hold_discards_displaced_preview_when_arm_already_at_ready(self):
        node=self.node
        self.actual.update(READY)
        node.robot.update(mode='HOLD',epoch=3)
        node.preview_positions={**self.actual,self.right:.2}
        self.send_input(right_a=False)
        self.send_input(right_a=True)
        node.step()
        node.return_ready.publish.assert_called_once()
        self.assertEqual(node.preview_positions,self.actual)

    def test_timeout_needs_fresh_release_then_regrip_without_jumping(self):
        node=self.node
        node.robot.update(mode='VR',simulation=False,vr_token='original')
        node.enabled=True
        self.step();self.step(left=(.10,True,0.))
        held=self.step(left=(.15,True,.5))
        node.robot.update(mode='HOLD',vr_token=None,vr_resume_token='original')
        node.target.reset_mock()
        self.input_tick(left=(.6,True,0.))
        self.input_tick(left=None)
        self.input_tick(left=(.6,True,0.))
        self.input_tick()
        self.now+=.3
        self.input_tick(left=(.6,True,0.))
        node.target.publish.assert_not_called()
        self.input_tick();self.input_tick(left=(.6,True,0.))
        request=json.loads(node.target.publish.call_args.args[0].data)
        self.assertEqual(request['resume_from'],'original')
        self.assertNotIn('positions',request)
        node.robot.update(mode='VR',vr_token=request['new_token'],vr_resume_token=None)
        q=self.step(left=(.6,True,0.))
        self.assertEqual(q,held)
        self.assertNotIn(self.fingers[0],json.loads(node.target.publish.call_args.args[0].data)['active'])
        q=self.step(left=(.63,True,.8))
        self.assertAlmostEqual(q[self.left],held[self.left]+.03)
        self.assertGreater(q[self.fingers[0]],held[self.fingers[0]])

    def test_simulated_arm_holds_and_regrips_at_current_pose(self):
        initial=self.step()
        self.step(left=(0.,True,0.))
        for _ in range(10):
            moved=self.step(left=(.32,True,0.))
        self.assertAlmostEqual(moved[self.left]-initial[self.left],.32)
        self.assertEqual(moved[self.right],initial[self.right])
        self.assertEqual(self.step(left=(.7,False,0.)),moved)
        self.assertEqual(self.step(left=(.85,False,0.)),moved)
        self.assertEqual(self.step(left=(.85,True,0.)),moved)
        continued=self.step(left=(.9,True,0.))
        self.assertAlmostEqual(continued[self.left]-moved[self.left],.05)
        self.node.target.publish.assert_not_called()
        self.node.output.call_async.assert_not_called()

    def test_releasing_one_arm_holds_its_pose_while_the_other_keeps_moving(self):
        self.step()
        self.step(left=(0.,True,0.),right=(0.,True,0.))
        moved=self.step(left=(.09,True,0.),right=(-.06,True,0.))
        right_only=self.step(left=(.4,False,0.),right=(-.12,True,0.))
        self.assertEqual(right_only[self.left],moved[self.left])
        self.assertAlmostEqual(right_only[self.right]-moved[self.right],-.06)
        for _ in range(4):
            self.assertEqual(self.step(left=(.65,False,0.),right=(.2,False,0.)),right_only)

    def test_each_trigger_controls_its_own_gripper_without_side_grip(self):
        initial=self.step()
        left,right=self.fingers
        for left_trigger,right_trigger in [(1.,0.),(.5,1.),(0.,.5),(0.,0.)]:
            q=self.step(left=(.2,False,left_trigger),right=(-.2,False,right_trigger))
            self.assertAlmostEqual(q[left],left_trigger*GRIPPERS[left].working_open)
            self.assertAlmostEqual(q[right],right_trigger*GRIPPERS[right].working_open)
            for name in CONFIG['arm_names']:
                self.assertEqual(q[name],initial[name])

    def test_failed_arm_ik_does_not_prevent_independent_trigger_input(self):
        initial=self.step()
        self.step(left=(0.,True,0.))
        self.node.preview_ik.solve.side_effect=ValueError('unreachable')
        q=self.step(left=(.4,True,1.))
        left,right=self.fingers
        self.assertEqual(q[self.left],initial[self.left])
        self.assertAlmostEqual(q[left],GRIPPERS[left].working_open)
        self.assertEqual(q[right],initial[right])

    def test_stale_input_republishes_held_preview_and_requires_new_clutch(self):
        self.step()
        self.step(left=(0.,True,0.))
        held=self.step(left=(.08,True,.5))
        self.now+=.5
        self.node.robot_received=self.now
        self.node.preview.reset_mock()
        self.node.step()
        frozen=json.loads(self.node.preview.publish.call_args.args[0].data)['positions']
        self.assertEqual(frozen,held)
        self.assertEqual(self.step(left=(.5,True,.5))[self.left],held[self.left])
        self.step(left=(.5,False,.5))
        self.assertEqual(self.step(left=(.5,True,.5))[self.left],held[self.left])
        self.assertAlmostEqual(self.step(left=(.55,True,.5))[self.left],held[self.left]+.05)
        self.node.target.publish.assert_not_called()

    def test_rejected_candidate_is_never_used_on_release(self):
        self.step()
        self.step(left=(0.,True,0.))
        held=self.step(left=(.05,True,0.))
        def reject_movement(q):
            if q[self.left]>held[self.left]+.001:
                raise ValueError('collision')
        self.node.valid.side_effect=reject_movement
        self.assertEqual(self.step(left=(.2,True,0.)),held)
        self.assertEqual(self.node.preview_positions,held)
        self.assertEqual(self.step(left=(.2,False,0.)),held)
        self.node.target.publish.assert_not_called()

    def test_live_gripper_targets_ramp_without_side_grip(self):
        self.node.robot.update(simulation=False,mode='VR',vr_token='token')
        self.node.enabled=True
        self.step()
        left,right=self.fingers
        previous=self.step(left=(0.,False,1.),right=(0.,False,.5))
        self.assertAlmostEqual(previous[left],.12)
        self.assertAlmostEqual(previous[right],-.12)
        packet=json.loads(self.node.target.publish.call_args.args[0].data)
        self.assertEqual(set(packet['active']),set(self.fingers))
        for _ in range(8):
            current=self.step(left=(0.,False,1.),right=(0.,False,.5))
            for finger in self.fingers:
                self.assertLessEqual(abs(current[finger]-previous[finger]),.12+1e-10)
            previous=current
        self.assertAlmostEqual(current[left],GRIPPERS[left].working_open)
        self.assertAlmostEqual(current[right],.5*GRIPPERS[right].working_open)

    def test_live_arm_target_still_advances_by_bounded_steps(self):
        self.node.robot.update(simulation=False,mode='VR',vr_token='token')
        self.node.enabled=True
        self.step()
        self.step(left=(0.,True,0.))
        q=self.step(left=(.45,True,0.))
        self.assertAlmostEqual(q[self.left],.12)
        self.assertEqual(q[self.right],self.actual[self.right])
        q=self.step(left=(.45,True,0.))
        self.assertAlmostEqual(q[self.left],.24)
        self.assertAlmostEqual(self.node.preview_ik.solve.call_args.args[2][self.left],.12)

    def test_live_checks_target_and_both_feedback_and_command_midpoints(self):
        self.node.robot.update(simulation=False,mode='VR',vr_token='token')
        self.node.enabled=True
        self.step()
        self.step(left=(0.,True,0.))
        self.step(left=(.45,True,0.))
        self.node.valid.reset_mock()
        self.step(left=(.45,True,0.))
        samples=[call.args[0][self.left] for call in self.node.valid.call_args_list]
        np.testing.assert_allclose(samples,[.24,.12,.18])
        self.assertTrue(all(0 < call.kwargs['timeout'] <= .100001
                            for call in self.node.valid.call_args_list))

    def test_live_rejected_or_unchecked_target_freezes_every_active_axis(self):
        self.node.robot.update(simulation=False,mode='VR',vr_token='token')
        self.node.enabled=True
        held=self.step()
        self.step(left=(0.,True,0.))
        for error in (ValueError('collision'),TimeoutError('scene unavailable')):
            with self.subTest(error=error):
                self.node.valid.side_effect=error
                q=self.step(left=(.4,True,1.))
                result=json.loads(self.node.target.publish.call_args.args[0].data)
                self.assertEqual(result['active'],[])
                self.assertEqual(result['token'],'token')
                self.assertEqual(q,held)
                self.assertIn(str(error),self.node.message)
        self.node.valid.side_effect=None
        self.assertGreater(self.step(left=(.4,True,0.))[self.left],held[self.left])

    def test_missing_controllers_or_expired_input_never_feed_live_stream(self):
        self.node.robot.update(simulation=False,mode='VR',vr_token='token')
        self.node.enabled=True
        self.step()
        count=self.node.target.publish.call_count
        self.step(left=None,right=None)
        self.assertEqual(self.node.target.publish.call_count,count)
        def stall(*args,**kwargs):
            self.now+=.21
            raise TimeoutError('scene timeout')
        self.node.valid.side_effect=stall
        self.step(left=(0.,False,1.))
        self.assertEqual(self.node.target.publish.call_count,count)

    def test_live_scene_result_cannot_cross_a_board_session_change(self):
        self.node.robot.update(simulation=False,mode='VR',vr_token='token')
        self.node.enabled=True
        self.step()
        count=self.node.target.publish.call_count
        def replace_session(*args,**kwargs):
            self.node.robot=dict(self.node.robot,vr_token='other-session')
        self.node.valid.side_effect=replace_session
        self.step(left=(0.,False,1.))
        self.assertEqual(self.node.target.publish.call_count,count)

    def test_releasing_during_scene_check_prevents_late_arm_motion(self):
        import copy
        self.node.robot.update(simulation=False,mode='VR',vr_token='token')
        self.node.enabled=True
        held=self.step()
        self.step(left=(0.,True,0.))
        def release(*args,**kwargs):
            new_input=copy.deepcopy(self.node.input)
            new_input['devices'][0]['gamepad']['buttons'][1]['pressed']=False
            self.node.input=new_input
        self.node.valid.side_effect=release
        self.assertEqual(self.step(left=(.1,True,0.)),held)
        packet=json.loads(self.node.target.publish.call_args.args[0].data)
        self.assertEqual(packet['active'],[])

    def test_regrip_has_no_pose_jump_in_any_reference_orientation(self):
        ctrl=pin.SE3(pin.exp3(np.array([.2,-.5,.1])),np.array([.2,.5,1.1]))
        robot=pin.SE3(pin.exp3(np.array([.4,.1,-.2])),np.array([.1,.2,.3]))
        out=relative_pose(ctrl,ctrl,robot)
        np.testing.assert_allclose(out.homogeneous,robot.homogeneous,atol=1e-12)
        moved=ctrl.copy();moved.translation+=np.array([.02,0,0]);out=relative_pose(moved,ctrl,robot)
        np.testing.assert_allclose(out.translation,robot.translation+np.array([.02,0,0]),atol=1e-12)
    def test_bad_pose_and_trigger_cannot_become_robot_targets(self):
        d=dict(role='controller',handedness='left',gripPose=dict(position=dict(x=0.,y=0.,z=1.),orientation=dict(x=0.,y=0.,z=0.,w=1.)),gamepad=dict(buttons=[dict(value=0.,pressed=False),dict(value=0.,pressed=False)]))
        self.assertFalse(controllers(dict(devices=[d]))['left']['grip'])
        d['gripPose']['position']['x']=float('nan')
        with self.assertRaises(ValueError):controllers(dict(devices=[d]))


if __name__=='__main__':unittest.main()
