import copy
import json
from pathlib import Path
import unittest
from openarm_motion.engine import Engine
from openarm_motion.protocol import mit,command
from openarm_motion.trajectory import Trajectory,bernstein,coefficients,evaluate,certified_recovery,certified_within
from openarm_motion.session import Session

CONFIG=json.loads((Path(__file__).resolve().parents[1]/'openarm_motion_pc/log/settings.json').read_text())
# This fixture models the baseline position controller independently of the last launch.
CONFIG.update(gravity_scale=0.,vr_session=False)


class Clock:
    def __init__(self):self.t=100.
    def __call__(self):return self.t


class IO:
    def __init__(self,clock):
        self.clock=clock;self.frames=[];self.fail_enable=None
        self.motors={n:dict(q=.04 if 'finger' not in n else (-.1 if '_right_' in n else .1),v=0.,torque=0.,status=0,time=clock(),confirmed=True,bus_ok=True,external=False,mos_temp=25,rotor_temp=25) for n in CONFIG['joints']}
    def state(self):return copy.deepcopy(self.motors)
    def enable(self,n):
        if n==self.fail_enable:raise RuntimeError('CAN failed')
        self.frames.append(('enable',n));self.motors[n]['status']=1
    def disable(self,n):self.frames.append(('disable',n));self.motors[n]['status']=0
    def command(self,n,q,v,g):self.frames.append(('command',n,q,v,g))
    def fresh(self):
        for m in self.motors.values():m['time']=self.clock()


def data(q=.04,delta=.02,T=2.):
    names=CONFIG['arm_names'][:7]
    return dict(joint_names=names,points=[dict(time=0.,positions=[q]*7),dict(time=T,positions=[q+delta]*7)])


class TrajectoryTests(unittest.TestCase):
    def test_subdivision_certifies_real_curve_without_relaxing_bounds(self):
        # Initial quintic acceleration transition has controls [0,3a,0,a]
        # but a true maximum near 1.374a. Coarse hulls reject valid motion.
        self.assertTrue(certified_within([0.,1.05,0.,.35],-.6,.6))
        self.assertFalse(certified_within([0.,1.8,0.,.6],-.6,.6))
        self.assertFalse(certified_within([0.,2.,2.,0.],-1.,1.))
    def test_subdivision_agrees_with_independent_dense_evaluation(self):
        import math,random
        rng=random.Random(1475)
        for degree in [3,4,5]:
            for _ in range(40):
                control=[rng.uniform(-2,2) for _ in range(degree+1)]
                values=[sum(math.comb(degree,k)*x*(i/1000)**k*(1-i/1000)**(degree-k) for k,x in enumerate(control)) for i in range(1001)]
                lo,hi=min(values),max(values)
                self.assertTrue(certified_within(control,lo-.01,hi+.01))
                self.assertFalse(certified_within(control,lo+.01,hi-.01))
    def test_quintic_endpoint_position_velocity_acceleration(self):
        c=coefficients(.2,.03,.01,.4,-.02,-.03,2.)
        for actual,expected in [(evaluate(c,0,2.),(.2,.03,.01)),(evaluate(c,1,2.),(.4,-.02,-.03))]:
            for a,b in zip(actual,expected):self.assertAlmostEqual(a,b,places=12)
    def test_whole_segment_position_velocity_acceleration_bounds(self):
        Trajectory(data(),CONFIG)
        for payload in [data(delta=4),data(delta=.1,T=.1),data(delta=.1,T=.5)]:
            with self.assertRaises(ValueError):Trajectory(payload,CONFIG)
    def test_nan_duplicate_missing_and_time_rejected(self):
        for mode in ['nan','duplicate','missing','time','end_velocity']:
            d=data()
            if mode=='nan':d['points'][1]['positions'][0]=float('nan')
            if mode=='duplicate':d['joint_names'][1]=d['joint_names'][0]
            if mode=='missing':d['points'][0]['positions'].pop()
            if mode=='time':d['points'][1]['time']=0
            if mode=='end_velocity':d['points'][1]['velocities']=[.1]*7
            with self.subTest(mode=mode),self.assertRaises(ValueError):Trajectory(d,CONFIG)
    def test_changed_start_rejected(self):
        p=Trajectory(data(),CONFIG)
        with self.assertRaises(ValueError):p.check_start({n:.2 for n in p.names})
    def test_accept_measured_start_on_either_side_without_an_angle_margin(self):
        import math
        for start,end in [(-.035,.08),(math.radians(141),math.radians(118))]:
            d=data(T=4.)
            d['points'][0]['positions'][3]=start
            d['points'][1]['positions'][3]=end
            path=Trajectory(d,CONFIG)
            self.assertAlmostEqual(path.sample(0.)[path.names[3]][0],start)
            self.assertAlmostEqual(path.sample(4.)[path.names[3]][0],end)

    def test_only_a_measured_start_can_introduce_out_of_range_positions(self):
        for i,t in enumerate((2.,4.),start=1):
            d=data(T=4.)
            d['points'].insert(1,dict(time=2.,positions=[.05]*7))
            d['points'][i]['positions'][3]=-.0005
            with self.subTest(time=t),self.assertRaisesRegex(ValueError,'planning range'):
                Trajectory(d,CONFIG)

    def test_outside_start_only_moves_inward_and_cannot_exit_again(self):
        def recovery(angles):
            d=data()
            d['points']=[dict(time=i*2.,positions=[.04,.04,.04,q,.04,.04,.04]) for i,q in enumerate(angles)]
            return d
        Trajectory(recovery([-.06,-.035,-.01,0.,.05]),CONFIG)
        for angles in ([-.06,-.07,.04],[-.06,.01,-.001,.04],[-.06,-.01]):
            with self.subTest(angles=angles),self.assertRaises(ValueError):
                Trajectory(recovery(angles),CONFIG)
        d=recovery([-.06,.04])
        d['points'][0]['accelerations']=[0.,0.,0.,-.02,0.,0.,0.]
        with self.assertRaisesRegex(ValueError,'recovery segment'):
            Trajectory(d,CONFIG)

    def test_recovery_can_brake_and_reverse_inside_between_waypoints(self):
        # In the Home replay J4 crossed zero before its next waypoint. A
        # reversal after crossing was valid; a reversal back outside was not.
        for c,expected in [([-.5,3.,-2.,0.,0.,0.],True),([-.1,1.,-1.2,0.,0.,0.],False)]:
            q=bernstein(c);v=[5*(b-a) for a,b in zip(q,q[1:])]
            self.assertEqual(certified_recovery(q,v),expected)

    def test_interpolation_cannot_leave_j4_range_between_valid_waypoints(self):
        d=data(T=1.)
        for p in d['points']:
            p['positions'][3]=0.
        # Both endpoint velocities are zero. A small initial outward
        # acceleration dips below zero by less than the old 0.002 rad margin.
        d['points'][0]['accelerations']=[0.,0.,0.,-.01,0.,0.,0.]
        with self.assertRaisesRegex(ValueError,'interpolated trajectory exceeds planning range'):
            Trajectory(d,CONFIG)
    def test_mit_encoder_matches_original_zero_and_gains(self):
        self.assertEqual(mit(1,0,0,0,0,[12.5,45,54])[8:16].hex(),'7fff7ff0000007ff')
        self.assertEqual(mit(1,0,0,70,2.75,[12.5,45,54])[8:16].hex(),'7fff7ff23d8cc7ff')
        self.assertEqual(command(1,True)[8:16],b'\xff'*7+b'\xfc')
        self.assertEqual(command(1,False)[8:16],b'\xff'*7+b'\xfd')
        with self.assertRaises(ValueError):mit(1,20,0,70,2.75,[12.5,45,54])
    def test_canfd_commands_preserve_original_bitrate_switch_flag(self):
        for frame in [mit(1,.1,0,70,2.75,[12.5,45,54],True),command(1,True,True),command(1,False,True)]:
            self.assertEqual(len(frame),72);self.assertEqual(frame[4],8);self.assertEqual(frame[5],1)
        self.assertEqual(len(command(1,False)),16);self.assertEqual(command(1,False)[5],0)


class EngineTests(unittest.TestCase):
    def setUp(self):
        self.clock=Clock();self.io=IO(self.clock);self.events=[]
        self.engine=Engine(self.io,CONFIG,lambda kind,**kw:self.events.append((kind,kw)),self.clock)
    def arm(self):
        self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
        for _ in range(110):self.advance()
        self.assertEqual(self.engine.mode,'HOLD')
    def advance(self,dt=.01,ping=True):
        self.clock.t+=dt;self.io.fresh()
        if ping:self.engine.last_ping=self.clock()
        self.engine.tick()
    def test_initial_state_never_writes(self):
        for _ in range(30):self.advance()
        self.assertEqual(self.io.frames,[])
    def test_audit_failure_prevents_enable(self):
        def fail(*args,**kw):raise OSError('disk full')
        self.engine.emit=fail
        with self.assertRaises(OSError):self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
        self.assertEqual(self.io.frames,[]);self.assertEqual(self.engine.mode,'DISABLED')
    def test_activation_uses_actual_pose_and_no_return_to_zero(self):
        self.arm();commands=[f for f in self.io.frames if f[0]=='command']
        self.assertTrue(commands)
        for f in commands:self.assertEqual(f[2],self.io.motors[f[1]]['q'])
        self.assertEqual(commands[0][-1],0.)
    def test_zero_side_margin_can_hold_measured_pose(self):
        self.io.motors['openarm_left_joint4']['q']=-.06
        self.io.motors['openarm_left_finger_joint1']['q']=-.03
        self.io.motors['openarm_right_finger_joint1']['q']=.02
        self.arm()
        self.assertEqual(self.engine.hold['openarm_left_joint4'],-.06)
    def test_failed_partial_enable_rolls_back(self):
        self.io.fail_enable=CONFIG['arm_names'][2]
        with self.assertRaises(RuntimeError):self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
        self.assertEqual(self.engine.mode,'FAULT');self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_enabled_or_moving_motor_prevents_arming(self):
        for key,value in [('status',1),('v',.5),('external',True),('bus_ok',False),('mos_temp',75)]:
            self.setUp();self.io.motors[CONFIG['arm_names'][0]][key]=value
            with self.subTest(key=key),self.assertRaises(ValueError):self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
            self.assertEqual(self.io.frames,[])
    def test_heartbeat_loss_disables_all(self):
        self.arm();self.advance(.66,ping=False)
        self.assertEqual(self.engine.mode,'FAULT');self.assertIn('heartbeat',self.engine.reason)
        self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_control_stall_disables_all(self):
        self.arm();self.advance(.13)
        self.assertEqual(self.engine.mode,'FAULT');self.assertIn('stalled',self.engine.reason)
    def test_stale_fault_and_invalid_measurements_disable(self):
        for mode in ['stale','fault','invalid']:
            self.setUp();self.arm();m=self.io.motors[CONFIG['arm_names'][0]]
            if mode=='stale':m['time']-=.5
            elif mode=='fault':m['status']=8
            else:m['q']=float('nan')
            self.engine.tick()
            with self.subTest(mode=mode):
                self.assertEqual(self.engine.mode,'FAULT');self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_cancel_holds_actual_pose_and_ends_goal(self):
        self.arm();self.engine.start('g',Trajectory(data(),CONFIG));self.advance()
        self.io.motors[CONFIG['arm_names'][0]]['q']=.045;self.engine.stop('g')
        self.assertEqual(self.engine.mode,'HOLD');self.assertEqual(self.engine.hold[CONFIG['arm_names'][0]],.045)
        self.assertTrue(any(k=='result' and v['status']=='canceled' for k,v in self.events))
    def test_no_trajectory_until_explicit_enable(self):
        with self.assertRaises(ValueError):self.engine.start('g',Trajectory(data(),CONFIG))
        self.assertEqual(self.io.frames,[])
    def test_position_only_command_matches_original_moveit_interface(self):
        self.arm();self.engine.start('position-only',Trajectory(data(delta=.08),CONFIG))
        for _ in range(80):self.advance()
        self.assertTrue(any(abs(v)>.01 for v in self.engine.diagnostics['trajectory_velocities'].values()))
        self.assertTrue(all(f[3]==0 for f in self.io.frames if f[0]=='command'))
    def test_goal_accuracy_is_informational_and_does_not_delay_completion(self):
        # Reproduce a static PD load error without pretending the simulated
        # joint perfectly tracks every command (the old simulator did).
        self.arm();self.engine.start('static-error',Trajectory(data(delta=.08),CONFIG))
        self.io.motors[CONFIG['arm_names'][0]]['q']-=.25
        for _ in range(201):self.advance()
        self.assertEqual(self.engine.mode,'HOLD');self.assertIsNone(self.engine.goal)
        self.assertTrue(all(m['status']==1 for m in self.io.motors.values()))
        self.assertFalse(any(f[0]=='disable' for f in self.io.frames))
        result=self.engine.last_result
        self.assertEqual(result['status'],'succeeded');self.assertEqual(result['mode'],'HOLD')
        self.assertEqual(result['completion_policy'],'command_timeline');self.assertTrue(result['accuracy_warning'])
        self.assertLess(result['diagnostics']['elapsed'],2.02)
        self.assertAlmostEqual(result['diagnostics']['max_error_rad'],.33)
        self.assertTrue(all(v==1 for v in result['diagnostics']['motor_status'].values()))
        self.assertAlmostEqual(self.engine.hold[CONFIG['arm_names'][0]],.12)
        for _ in range(100):self.advance()
        self.assertTrue(all(m['status']==1 for m in self.io.motors.values()))
        self.assertAlmostEqual(self.engine.diagnostics['desired_positions'][CONFIG['arm_names'][0]],.12)
        # Informational precision must NOT weaken subsequent hardware protection.
        self.io.motors[CONFIG['arm_names'][0]]['status']=8;self.engine.tick()
        self.assertEqual(self.engine.mode,'FAULT')
        self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
    def test_small_residual_is_recorded_without_an_accuracy_warning(self):
        self.arm();self.engine.start('reached',Trajectory(data(delta=.02),CONFIG))
        for _ in range(210):self.advance()
        self.assertEqual(self.engine.last_result['status'],'succeeded')
        self.assertEqual(self.engine.last_result['mode'],'HOLD')
        self.assertFalse(self.engine.last_result['accuracy_warning'])
    def test_terminal_can_send_failure_cannot_report_success(self):
        self.arm();self.engine.start('failed-final-send',Trajectory(data(),CONFIG))
        for _ in range(199):self.advance()
        def fail(*args):raise OSError('CAN send failure at terminal sample')
        self.io.command=fail
        self.advance();self.advance()
        self.assertEqual(self.engine.mode,'FAULT')
        self.assertEqual(self.engine.last_result['status'],'aborted')
        self.assertFalse(any(k=='result' and v['status']=='succeeded' for k,v in self.events))
    def test_arm_and_hold_at_measured_j2_outside_model(self):
        n='openarm_left_joint2'
        measured=CONFIG['joints'][n]['upper']+.025
        self.io.motors[n]['q']=measured
        self.arm()
        self.assertEqual(self.engine.hold[n],measured)
        self.assertEqual(self.engine.diagnostics['actual_positions'][n],measured)

    def test_feedback_excursions_during_execution_are_recorded(self):
        self.arm();self.engine.start('measured-excursion',Trajectory(data(),CONFIG))
        arm='openarm_left_joint2'
        finger='openarm_right_finger_joint1'
        for n,speed in ((arm,2.1),(finger,1.1)):
            self.io.motors[n].update(q=CONFIG['joints'][n]['upper']+.35,v=speed)
        self.advance()
        self.assertEqual(self.engine.mode,'EXECUTING')
        diagnostic=self.engine.diagnostics
        for n in (arm,finger):
            self.assertEqual(diagnostic['actual_positions'][n],self.io.motors[n]['q'])
            self.assertEqual(diagnostic['actual_velocities'][n],self.io.motors[n]['v'])
            self.assertGreater(abs(diagnostic['position_errors'][n]),.2)
        self.engine.stop('measured-excursion')
        self.assertEqual(self.engine.mode,'HOLD')
        self.assertFalse(any(f[0]=='disable' for f in self.io.frames))
    def test_result_logging_failure_cannot_prevent_disable(self):
        self.arm();self.engine.start('io-error',Trajectory(data(),CONFIG))
        def fail(*args,**kw):raise OSError('result channel failed')
        self.engine.emit=fail;self.engine.disable('test',fault=True)
        self.assertTrue(all(m['status']==0 for m in self.io.motors.values()))
        self.assertEqual(self.engine.mode,'FAULT')
    def test_control_capture_disk_failure_does_not_interrupt_motion(self):
        import tempfile
        from openarm_motion.recorder import TraceRecorder
        with tempfile.TemporaryDirectory() as folder:
            blocked=Path(folder)/'not_a_directory';blocked.write_text('blocked')
            recorder=TraceRecorder(blocked,CONFIG,lambda k,**v:self.events.append((k,v)),self.clock)
            self.engine.recorder=recorder
            try:
                self.arm();self.engine.start('log-error',Trajectory(data(),CONFIG))
                for _ in range(310):self.advance()
            finally:recorder.close()
            self.assertEqual(self.engine.mode,'HOLD');self.assertEqual(self.engine.last_result['status'],'succeeded')
            self.assertTrue(all(m['status']==1 for m in self.io.motors.values()))
            self.assertTrue(any(k=='trace_ready' and not v['ok'] for k,v in self.events))
    def test_hold_fault_keeps_two_seconds_of_pre_fault_capture(self):
        import gzip,tempfile
        from openarm_motion.recorder import TraceRecorder
        with tempfile.TemporaryDirectory() as folder:
            recorder=TraceRecorder(folder,CONFIG,lambda k,**v:self.events.append((k,v)),self.clock)
            self.engine.recorder=recorder
            try:
                self.arm()
                for _ in range(250):self.advance()
                self.io.motors[CONFIG['arm_names'][5]]['v']=2.1;self.advance()
                self.assertEqual(self.engine.mode,'HOLD')
                self.io.motors[CONFIG['arm_names'][5]]['mos_temp']=70;self.advance()
            finally:recorder.close()
            self.assertEqual(self.engine.mode,'FAULT')
            event=next(v for k,v in self.events if k=='trace_ready' and v['ok'])
            with gzip.open(Path(folder)/event['filename'],'rt') as stream:rows=[json.loads(line) for line in stream]
            self.assertEqual(rows[0]['kind'],'fault');self.assertEqual(rows[-1]['samples'],200)
            self.assertAlmostEqual(rows[-2]['monotonic']-rows[1]['monotonic'],1.99)
            self.assertEqual(rows[-1]['result']['diagnostics']['actual_velocities'][CONFIG['arm_names'][5]],2.1)
    def test_fault_cannot_automatically_rearm(self):
        self.arm();self.advance(.7,ping=False)
        with self.assertRaises(ValueError):self.engine.arm({n:m['q'] for n,m in self.io.motors.items()})
        self.engine.reset();self.assertEqual(self.engine.mode,'DISABLED')


class SessionLivenessTests(unittest.TestCase):
    def setUp(self):
        self.session=Session({},'/tmp/not_started.pyz',simulation=True)
        self.session.latest={};self.session.received=100.
    def test_recorded_wifi_gap_does_not_cancel_local_execution(self):
        from unittest.mock import patch
        with patch('openarm_motion.session.time.monotonic',return_value=100.347):
            self.assertFalse(self.session.fresh())  # Do not accept new commands.
            self.assertEqual(self.session.execution_link_error(),'')
    def test_sustained_feedback_loss_and_closed_transport_are_distinct(self):
        self.assertIn('停止',self.session.execution_link_error(now=100.66))
        self.session.error='SSH test disconnected';self.session.stop_event.set()
        self.assertEqual(self.session.execution_link_error(now=100.1),'SSH test disconnected')


if __name__=='__main__':unittest.main()
