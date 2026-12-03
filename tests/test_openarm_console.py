"""Protocol and zero-workflow tests. Fake buses never open a CAN socket."""
import collections
import math
from pathlib import Path
import struct
import tempfile
import time
import unittest
from unittest.mock import patch

from openarm_console.agent import Agent, Bus, Motor, decode_state, frame, query_frame, validate_targets, zero_frame
from openarm_console.transport import check_config


def state_payload(mid, q=0., status=0):
    raw=int(round((q+12.5)/25*65535))
    return bytes([(status<<4)|(mid&15),raw>>8,raw&255,0x80,0x08,0,26,27])


class FakeBus:
    def __init__(self, ids=(1,2)):
        self.info=dict(name='can0',up=True,state='ERROR-ACTIVE')
        self.sock=object()
        self.external_control=-100.
        self.motors={i:Motor(i,True) for i in ids}
        self.sent=[]
        self.bad_zero=False
        now=time.monotonic()
        for i,m in self.motors.items():
            m.confirmed=True
            for t in [now-.7,now-.6,now-.5,now-.4,now-.3,now-.2,now-.1,now]:
                m.update(state_payload(i,.3),t)

    def send(self,data):
        self.sent.append(data)
        mid=struct.unpack_from('=I',data)[0]
        if data[-1]==0xfe and not self.bad_zero:
            self.motors[mid].state['position_rad']=0.


class FakeAgent(Agent):
    def __init__(self,bus,directory):
        # Avoid creating any user state or invoking the production event loop.
        self.buses={'can0':bus}
        self.running=True
        self.last_ping=time.monotonic()
        self.session='test'
        self.tickets={}
        self.journal=Path(directory)/'audit.jsonl'
        self.events=[]

    def pump(self,seconds):
        now=time.monotonic()
        for b in self.buses.values():
            for m in b.motors.values():
                q=m.state['position_rad']
                m.history.clear()
                for t in [now-.7,now-.6,now-.5,now-.4,now-.3,now-.2,now-.1,now]:
                    m.update(state_payload(m.id,q,m.state['status']),t)

    def emit(self,kind,**event):self.events.append((kind,event))
    def snapshot(self):pass


class ProtocolTests(unittest.TestCase):
    def test_read_frames_match_archived_protocol(self):
        packet=query_frame(1,None,True)
        self.assertEqual(len(packet),72)
        self.assertEqual(packet[:8],b'\xff\x07\0\0\x08\0\0\0')
        self.assertEqual(packet[8:16],b'\x01\x00\xcc\x00\x00\x00\x00\x00')
        self.assertEqual(query_frame(0x123,7,False)[8:],b'\x23\x01\x33\x07\0\0\0\0')

    def test_zero_is_specific_motor_classic_frame(self):
        packet=zero_frame(7,0xfe)
        self.assertEqual(packet,b'\x07\0\0\0\x08\0\0\0'+b'\xff'*7+b'\xfe')
        for code in [0xfc,0x00,0x55]:
            with self.assertRaises(ValueError):zero_frame(1,code)

    def test_full_feedback_and_fault_decode(self):
        out=decode_state(bytes.fromhex('81 8000 800 800 1a1b'.replace(' ','')),[12.5,45.,54.])
        self.assertEqual(out['status'],8)
        self.assertFalse(out['enabled'])
        self.assertAlmostEqual(out['position_rad'],12.5/65535)
        self.assertAlmostEqual(out['velocity'],45/4095)
        self.assertAlmostEqual(out['torque'],54/4095)
        self.assertEqual((out['mos_temp'],out['rotor_temp']),(26,27))

    def test_id_above_15_and_discovery_not_nibble_routing(self):
        with patch.object(Bus,'connect'):
            b=Bus(dict(openarm=False,name='can2',up=True,fd=True,state='ERROR-ACTIVE'),True)
        b.pending[(0x123,7)]=time.monotonic()
        b.ingest(frame(0x345,struct.pack('<HBBI',0x123,0x33,7,0x345)),time.monotonic())
        m=b.motors[0x123]
        self.assertTrue(m.confirmed)
        self.assertEqual(m.recv_id,0x345)
        m.limits=[12.5,45.,54.]
        b.ingest(frame(0x345,state_payload(0x123,.2)),time.monotonic())
        self.assertAlmostEqual(m.state['position_rad'],.2,places=3)

    def test_shared_reply_id_does_not_guess_large_motor_id(self):
        with patch.object(Bus,'connect'):
            b=Bus(dict(openarm=False,name='can2',up=True,fd=True,state='ERROR-ACTIVE'),True)
        for mid in [17,33]:
            m=Motor(mid);m.recv_id=0;m.limits=[12.5,30.,10.];b.motors[mid]=m
        b.ingest(frame(0,state_payload(17)),time.monotonic())
        self.assertTrue(all(m.state is None for m in b.motors.values()))

    def test_connection_input_rejects_shell_fragments(self):
        for host in ['-oProxyCommand=bad','127.0.0.1; touch /tmp/test','$(whoami)','a\nb']:
            with self.assertRaises(ValueError):check_config(dict(host=host,user='sunrise'))

    def test_bus_off_does_not_crash_other_bus_monitoring(self):
        with patch.object(Bus,'connect'):
            b=Bus(dict(openarm=False,name='can2',up=True,fd=True,state='BUS-OFF'),True)
        class Socket:
            def send(self,data):return len(data)
        b.sock=Socket()
        b.tick(time.monotonic())
        self.assertEqual(b.tx,0)
        b.info['state']='ERROR-ACTIVE'
        b.tick(time.monotonic())
        self.assertGreater(b.tx,0)
        self.assertEqual(b.error,'')


class ZeroTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.bus=FakeBus()
        self.agent=FakeAgent(self.bus,self.tmp.name)
        self.targets=[dict(bus='can0',id=1),dict(bus='can0',id=2)]

    def tearDown(self):self.tmp.cleanup()

    def test_prepare_is_read_only_and_token_single_use(self):
        ticket=self.agent.prepare(dict(targets=self.targets))
        self.assertEqual(self.bus.sent,[])
        result=self.agent.commit(dict(token=ticket['token']))
        self.assertTrue(result['ok'])
        self.assertEqual([p[-1] for p in self.bus.sent],[0xfd,0xfe,0xfd]*2)
        self.assertEqual([struct.unpack_from('=I',p)[0] for p in self.bus.sent],[1,1,1,2,2,2])
        with self.assertRaises(ValueError):self.agent.commit(dict(token=ticket['token']))
        self.assertIn('before_write',self.agent.journal.read_text())

    def test_enabled_motor_anywhere_on_target_bus_blocks(self):
        self.bus.motors[2].state['status']=1
        with self.assertRaises(ValueError):self.agent.prepare(dict(targets=[self.targets[0]]))
        self.assertEqual(self.bus.sent,[])

    def test_stale_moving_fault_unconfirmed_and_bus_off_block(self):
        for mode in ['stale','moving','fault','unconfirmed','busoff','other_controller']:
            b=FakeBus();m=b.motors[1];now=time.monotonic()
            if mode=='stale':m.last=now-1
            if mode=='moving':m.history.append((now,1.,1.))
            if mode=='fault':m.state['status']=0xa
            if mode=='unconfirmed':m.confirmed=False
            if mode=='busoff':b.info['state']='BUS-OFF'
            if mode=='other_controller':b.external_control=now
            with self.subTest(mode=mode),self.assertRaises(ValueError):
                validate_targets({'can0':b},[self.targets[0]],now)
            self.assertEqual(b.sent,[])

    def test_state_is_rechecked_after_user_confirmation(self):
        ticket=self.agent.prepare(dict(targets=self.targets))
        self.bus.motors[1].state['status']=1
        with self.assertRaises(ValueError):self.agent.commit(dict(token=ticket['token']))
        self.assertEqual(self.bus.sent,[])

    def test_pose_change_after_confirmation_blocks_zero(self):
        ticket=self.agent.prepare(dict(targets=self.targets))
        self.bus.motors[1].state['position_rad']=1.2
        with self.assertRaises(ValueError):self.agent.commit(dict(token=ticket['token']))
        self.assertEqual(self.bus.sent,[])

    def test_changed_motor_identity_blocks_zero(self):
        ticket=self.agent.prepare(dict(targets=self.targets))
        self.bus.motors[1].recv_id=0x71
        with self.assertRaises(ValueError):self.agent.commit(dict(token=ticket['token']))
        self.assertEqual(self.bus.sent,[])

    def test_failed_feedback_stops_remaining_motors(self):
        self.bus.bad_zero=True
        ticket=self.agent.prepare(dict(targets=self.targets))
        result=self.agent.commit(dict(token=ticket['token']))
        self.assertFalse(result['ok'])
        self.assertTrue(result['results'][0]['written'])
        self.assertFalse(result['results'][1]['written'])
        self.assertEqual(len(self.bus.sent),3)

    def test_expired_ticket_and_disconnect_do_not_zero(self):
        ticket=self.agent.prepare(dict(targets=self.targets))
        self.agent.tickets[ticket['token']]['created']-=61
        with self.assertRaises(ValueError):self.agent.commit(dict(token=ticket['token']))
        ticket=self.agent.prepare(dict(targets=self.targets))
        self.agent.running=False
        result=self.agent.commit(dict(token=ticket['token']))
        self.assertFalse(result['ok'])
        self.assertEqual(self.bus.sent,[])


if __name__=='__main__':unittest.main()
