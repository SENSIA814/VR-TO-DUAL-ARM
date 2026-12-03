import base64
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import time
import unittest
from unittest.mock import patch
import zipfile

from openarm_live_pc.model import map_feedback
from openarm_motion.session import LocalTransport, Session
from openarm_motion.trajectory_upload import CHUNK_BYTES, MAX_BYTES, TrajectoryUpload, encode_trajectory
from openarm_motion_pc.prepare import prepare


class BufferTests(unittest.TestCase):
    def setUp(self):
        self.data = b'x' * 8500
        self.request = dict(id='begin', goal='goal', epoch=1, length=len(self.data), deadline=200.,
                            digest=hashlib.sha256(self.data).hexdigest())
        self.buffer = TrajectoryUpload(self.request, 100.)

    def test_rejects_malformed_missing_reordered_and_duplicate_chunks(self):
        block = base64.b64encode(self.data[:CHUNK_BYTES]).decode()
        for offset, text in ((1,block),(False,block),(0,'x'),(0,'?'*len(block))):
            with self.assertRaises(ValueError):
                self.buffer.append(offset, text, 101.)
        self.buffer.append(0, block, 101.)
        with self.assertRaises(ValueError):
            self.buffer.append(0, block, 101.)
        with self.assertRaises(ValueError):
            self.buffer.finish_input()
        for offset in range(CHUNK_BYTES, len(self.data), CHUNK_BYTES):
            self.buffer.append(offset, base64.b64encode(self.data[offset:offset+CHUNK_BYTES]).decode(), 101.)
        self.buffer.data[-1] = 0  # Wrong contents even though length/offsets match.
        with self.assertRaises(ValueError):
            self.buffer.finish_input()

    def test_oversize_and_inactive_uploads_rejected_ready_lease_is_still_bounded(self):
        for request in (dict(length=MAX_BYTES+1),dict(deadline=float('inf')),dict(deadline=99.)):
            with self.assertRaises(ValueError):
                TrajectoryUpload({**self.request, **request}, 100.)
        self.assertTrue(self.buffer.expired(106.))
        self.buffer.path = object()
        self.assertFalse(self.buffer.expired(106.))
        self.assertTrue(self.buffer.expired(200.))


class SimulatedUploadTests(unittest.TestCase):
    def test_rate_limited_upload_commit_cancel_and_timeout(self):
        packets = []
        snapshots = []
        audits = []
        first_chunk = threading.Event()
        bandwidth = 16000  # bytes/s of encoded JSON on the real board agent's stdin

        class LimitedPipe(LocalTransport):
            def send(self, message):
                wire = (json.dumps(message, ensure_ascii=False)+'\n').encode()
                packets.append((message['op'],len(wire),time.monotonic()))
                if message['op'] == 'upload_chunk':
                    first_chunk.set()
                for start in range(0,len(wire),256):
                    part = wire[start:start+256]
                    time.sleep(len(part)/bandwidth)
                    self.proc.stdin.write(part)
                self.proc.stdin.flush()

            def poll(self):
                events = super().poll()
                audits.extend(e for e in events if e['type']=='audit')
                return events

            def close(self):
                try:
                    super().close()
                finally:
                    if self.proc:
                        self.proc.stdout.close()
                        self.proc.stderr.close()

        def wait(predicate, name, limit=6.):
            end = time.monotonic()+limit
            while not predicate():
                if time.monotonic()>=end:raise AssertionError(name)
                time.sleep(.01)

        with TemporaryDirectory() as folder:
            root = Path(folder)
            _, _, config = prepare(0., log_dir=root)
            original = root/'motion.pyz'
            program = root/'isolated.pyz'
            with zipfile.ZipFile(original) as src, zipfile.ZipFile(program,'w',zipfile.ZIP_DEFLATED) as dst:
                for name in src.namelist():
                    data = src.read(name)
                    if name == 'openarm_motion/remote_agent.py':
                        data = data.replace(b'/tmp/openarm_motion_sim_events.jsonl',str(root/'events').encode())
                        data = data.replace(b'/tmp/openarm_motion_sim_traces',str(root/'traces').encode())
                    dst.writestr(name,data)
            names = config['arm_names']
            points = []
            for i in range(110):
                t = i/109
                q = .02*t**3*(10+t*(-15+6*t))
                v = .02*30*t*t*(1-t)**2
                a = .02*60*t*(1-t)*(1-2*t)
                points.append(dict(time=t,positions=[q if n.endswith('joint4') else 0. for n in names],
                                   velocities=[v if n.endswith('joint4') else 0. for n in names],
                                   accelerations=[a if n.endswith('joint4') else 0. for n in names]))
            path = dict(joint_names=names, points=points)
            self.assertTrue(Session.chunked_trajectory(path))
            self.assertGreater(len(encode_trajectory(path))/bandwidth, .65)
            session = Session(dict(gravity_scale=0.),program,True,snapshot_callback=lambda e,t:snapshots.append(e))
            scene_checked = []
            def pre_execute():
                scene_checked.append(session.mode)
                self.assertTrue(any(op=='upload_prepare' for op,_,_ in packets))
                self.assertFalse(any(op=='upload_execute' for op,_,_ in packets))
                self.assertEqual(session.latest['mode'],'HOLD')
            with (patch('openarm_motion.session.LocalTransport',LimitedPipe),
                  patch('openarm_motion.trace_download.TraceDownloads.submit')):
                session.start()
                try:
                    wait(lambda:session.latest and session.latest['can_arm'],'16 simulated motors ready')
                    q = map_feedback(session.latest)[0]
                    session.rpc('arm',expected_positions=q)
                    wait(lambda:session.mode=='HOLD','initial enabled HOLD')
                    # Operator stop can preempt an upload already in progress.
                    with ThreadPoolExecutor(max_workers=1) as pool:
                        f = pool.submit(session.rpc,'trajectory',timeout=12.,request_id='cancel-during-upload',
                                        trajectory=path,epoch=session.epoch)
                        self.assertTrue(first_chunk.wait(2))
                        session.rpc('stop',goal='cancel-during-upload')
                        with self.assertRaises(ValueError):f.result(timeout=4.)
                    # A timed-out RPC cannot leave a delayed executable command on the wire.
                    with self.assertRaises(TimeoutError):
                        session.rpc('trajectory',timeout=.32,request_id='timeout-during-upload',
                                    trajectory=path,epoch=session.epoch)
                    wait(lambda:sum(op=='upload_abort' for op,_,_ in packets)>=2,'abort packets delivered')
                    self.assertFalse(any(op=='upload_execute' for op,_,_ in packets))
                    self.assertEqual(session.mode,'HOLD')
                    short = dict(joint_names=names,points=points[::4]+[points[-1]])
                    body = encode_trajectory(short)
                    self.assertTrue(Session.chunked_trajectory(short))
                    def scene_changed():
                        raise ValueError('collision detected in new scene')
                    with self.assertRaisesRegex(ValueError, 'collision detected'):
                        session.rpc('trajectory',request_id='scene-changed',trajectory=short,
                                    epoch=session.epoch,timeout=6.,pre_execute=scene_changed)
                    wait(lambda:sum(op=='upload_abort' for op,_,_ in packets)>=3,'failed scene check abort')
                    self.assertFalse(any(op=='upload_execute' for op,_,_ in packets))
                    # A maliciously late/delayed commit cannot start the already validated path.
                    cutoff = session.latest['monotonic']+3.
                    session.rpc('upload_begin',goal='late',epoch=session.epoch,length=len(body),
                                deadline=cutoff,digest=hashlib.sha256(body).hexdigest())
                    for offset in range(0,len(body),CHUNK_BYTES):
                        block = base64.b64encode(body[offset:offset+CHUNK_BYTES]).decode()
                        session.rpc('upload_chunk',upload='late',offset=offset,chunk=block)
                    session.rpc('upload_prepare',upload='late')
                    wait(lambda:session.latest['monotonic']>cutoff,'board execution grant expires')
                    with self.assertRaisesRegex(ValueError,'canceled, expired'):
                        session.rpc('upload_execute',request_id='late',upload='late')
                    self.assertFalse(any(e.get('operation')=='trajectory' for e in audits))
                    self.assertEqual(session.mode,'HOLD')
                    # A prepared, checked payload goes through the real full Trajectory and Engine.start once.
                    packets.clear();snapshots.clear()
                    session.rpc('trajectory',request_id='complete',timeout=Session.trajectory_timeout(path),
                                trajectory=path,epoch=session.epoch,pre_execute=pre_execute)
                    wait(lambda:'complete' in session.results,'successful trajectory completion')
                    self.assertEqual(scene_checked,['HOLD'])
                    self.assertEqual(session.results['complete']['status'],'succeeded')
                    self.assertEqual([e['goal'] for e in audits if e.get('operation')=='trajectory'],['complete'])
                    during = [s for s in snapshots if s['mode']=='HOLD' and not s.get('last_result')]
                    self.assertGreater(len(during),10)
                    self.assertLess(max(s['heartbeat_age'] for s in during),.65)
                    self.assertFalse(any(s['mode']=='FAULT' for s in snapshots))
                    self.assertLess(max(n for op,n,_ in packets if op=='upload_chunk'), 3200)
                    self.assertEqual(sum(op=='upload_execute' for op,_,_ in packets),1)
                    print(f"限速 {bandwidth} B/s，载荷 {len(encode_trajectory(path))} B，"
                          f"上传期间心跳最大 {max(s['heartbeat_age'] for s in during):.3f} s，"
                          f"分块 {sum(op=='upload_chunk' for op,_,_ in packets)}，整段成功")
                    session.rpc('disable')
                finally:
                    session.close()
