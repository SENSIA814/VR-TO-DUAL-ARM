"""One SSH owner, heartbeats, request/result correlation; no automatic re-arm."""
import collections
import base64
import hashlib
import queue
from pathlib import Path
import subprocess
import threading
import time
import uuid

from openarm_console.transport import SSHTransport
from .trace_download import TraceDownloads
from .trajectory_upload import CHUNK_BYTES, INLINE_BYTES, MAX_BYTES, MAX_SECONDS, MAX_LIFETIME, encode_trajectory


class LocalTransport(SSHTransport):
    def connect(self):
        self.proc=subprocess.Popen(['/usr/bin/python3',self.config['program'],'--simulate'],stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE,stderr=subprocess.PIPE,bufsize=0)


class Session(threading.Thread):
    def __init__(self,config,program,simulation=False,*,snapshot_callback=None):
        super().__init__(daemon=True);self.config=config;self.program=Path(program);self.simulation=simulation
        self.snapshot_callback=snapshot_callback
        self.stop_event=threading.Event();self.outgoing=queue.Queue();self.latest=None;self.received=0.
        self.hello=None;self.error='等待连接';self.replies={};self.results={};self.condition=threading.Condition();self.epoch=0;self.mode='DISCONNECTED'
        self.traces={};self.downloads=None;self.stream_mailbox=queue.Queue(maxsize=1)

    def run(self):
        expected_scale=self.config.get('gravity_scale',0.)
        interface=self.config.get('command_interface','position')
        cache_name='motion_gravity.pyz' if expected_scale else 'motion.pyz'
        if interface=='hand_guiding':cache_name='hand_guiding.pyz'
        transport=(LocalTransport(dict(program=str(self.program))) if self.simulation else
                   SSHTransport(self.config,payload=self.program.read_bytes(),cache_name=cache_name))
        try:
            transport.connect();next_ping=0.
            self.downloads=TraceDownloads(self.config,self.program.parent/'experiments/control_traces',self.simulation)
            while not self.stop_event.is_set():
                now=time.monotonic()
                if now>=next_ping:transport.send({'op':'ping'});next_ping=now+.1
                for _ in range(10):
                    try:
                        packet=self.outgoing.get_nowait()
                    except queue.Empty:break
                    if time.monotonic()<packet.pop('_send_until',float('inf')):
                        transport.send(packet)
                try:
                    packet=self.stream_mailbox.get_nowait()
                    if now-packet.pop('_pc_queued')<.15:transport.send(packet)
                except queue.Empty:pass
                for event in transport.poll():
                    kind=event['type']
                    if 'epoch' in event:self.epoch=max(self.epoch,event['epoch'])
                    if 'mode' in event:self.mode=event['mode']
                    if kind=='result' and 'mode' not in event:self.mode='HOLD' if event['status'] in ('succeeded','canceled','goal_tolerance') else 'FAULT'
                    if kind=='fatal':raise RuntimeError(event['error'])
                    if kind=='trace_ready':self.downloads.submit(event)
                    if kind=='hello':
                        if event.get('simulation')!=self.simulation or event.get('protocol')!=1:raise RuntimeError('Remote mode/protocol mismatch')
                        if event.get('command_interface')!=interface:raise RuntimeError('Remote command interface mismatch')
                        if event.get('gravity_scale',0.)!=expected_scale:raise RuntimeError('Remote gravity scale mismatch')
                        self.hello=event;self.error=''
                    if kind=='snapshot':
                        received=time.monotonic()
                        if self.snapshot_callback:self.snapshot_callback(event,received)
                        self.latest=event;self.received=received
                        diagnostic=event.get('diagnostics',{});goal=diagnostic.get('goal')
                        with self.condition:
                            if goal in self.traces:self.traces[goal].append(dict(received=time.time(),mode=event['mode'],**diagnostic))
                    if kind in ('reply','result'):
                        with self.condition:
                            (self.replies if kind=='reply' else self.results)[event['id'] if kind=='reply' else event['goal']]=event
                            self.condition.notify_all()
        except Exception as exc:
            self.error=str(exc)
            with self.condition:self.condition.notify_all()
        finally:
            transport.close();self.stop_event.set()

    def rpc(self,op,timeout=4.,request_id=None,*,pre_execute=None,**values):
        if self.stop_event.is_set() or not self.hello:raise RuntimeError(self.error or 'Session disconnected')
        rid=request_id or uuid.uuid4().hex
        deadline=time.monotonic()+timeout
        if op=='trajectory':
            payload=encode_trajectory(values['trajectory'])
            if len(payload)>MAX_BYTES:raise ValueError('轨迹载荷超过 2,000,000 字节')
            with self.condition:
                # Controller permits one active trajectory; retain a bounded
                # 20 Hz record for the complete maximum 120 s trajectory.
                self.traces.clear();self.traces[rid]=collections.deque(maxlen=2600)
            if len(payload)>INLINE_BYTES:
                return self._upload(rid,values.get('epoch'),payload,deadline,pre_execute)
            if pre_execute:pre_execute()
        return self._request(op,rid,deadline,**values)

    @staticmethod
    def chunked_trajectory(trajectory):
        return len(encode_trajectory(trajectory))>INLINE_BYTES

    @staticmethod
    def trajectory_timeout(trajectory):
        size=len(encode_trajectory(trajectory))
        return 6. if size<=INLINE_BYTES else min(MAX_SECONDS,12.+size/10_000.)

    def _upload(self,goal,epoch,payload,deadline,pre_execute):
        if not self.hello.get('trajectory_upload') or not self.fresh():
            raise ValueError('需要支持分块轨迹的 S600 执行器和新鲜板端反馈')
        deadline=min(deadline,time.monotonic()+MAX_LIFETIME)
        upload_cutoff=min(deadline,time.monotonic()+MAX_SECONDS)
        # The snapshot existed on the board before the PC received it. This
        # conversion makes the board cutoff conservative even on a delayed link.
        board_deadline=self.latest['monotonic']+max(0.,deadline-time.monotonic())
        token=goal
        try:
            self._request('upload_begin',uuid.uuid4().hex,upload_cutoff,goal=goal,epoch=epoch,length=len(payload),
                          digest=hashlib.sha256(payload).hexdigest(),deadline=board_deadline)
            for offset in range(0,len(payload),CHUNK_BYTES):
                chunk=base64.b64encode(payload[offset:offset+CHUNK_BYTES]).decode('ascii')
                self._request('upload_chunk',uuid.uuid4().hex,upload_cutoff,upload=token,offset=offset,chunk=chunk)
            self._request('upload_prepare',uuid.uuid4().hex,upload_cutoff,upload=token)
            if pre_execute:pre_execute()
            if not self.fresh() or self.epoch!=epoch or self.mode!='HOLD':
                raise ValueError('轨迹提交前实时状态或控制会话已变化')
            # Prepare is validation-only. Only this separately acknowledged request can move.
            return self._request('upload_execute',goal,deadline,upload=token)
        except BaseException:
            self.outgoing.put(dict(op='upload_abort',id=uuid.uuid4().hex,upload=token,goal=goal))
            raise

    def _request(self,op,rid,end,**values):
        if time.monotonic()>=end:raise TimeoutError(f'{op}: deadline expired')
        if self.stop_event.is_set():raise RuntimeError(self.error or 'Session disconnected')
        self.outgoing.put(dict(op=op,id=rid,_send_until=end,**values))
        with self.condition:
            while rid not in self.replies:
                if self.stop_event.is_set():raise RuntimeError(self.error or 'Disconnected')
                remaining=end-time.monotonic()
                if remaining<=0:raise TimeoutError(f'{op}: response timeout; inspect state before retrying')
                self.condition.wait(min(.2,remaining))
            reply=self.replies.pop(rid)
        if not reply['ok']:raise ValueError(reply.get('error','Remote request rejected'))
        return rid,reply

    def fresh(self):return self.latest is not None and time.monotonic()-self.received<.3 and not self.stop_event.is_set()
    def execution_link_error(self,now=None):
        if self.stop_event.is_set():return self.error or 'SSH 会话已关闭；S600 本地保护将失能'
        age=(time.monotonic() if now is None else now)-self.received
        # 300 ms is suitable for accepting a NEW command, but was too short
        # for active execution over Wi-Fi (a recorded gap was 347 ms). Keep
        # the S600's independent 650 ms heartbeat watchdog unchanged.
        if self.latest is None or age>.65:return f'PC 反馈已延迟 {age:.2f} s，已请求停止并保持；请检查连接'
        return ''
    def take_trace(self,rid):
        with self.condition:return list(self.traces.pop(rid,[]))
    def stream_target(self,packet):
        try:self.stream_mailbox.get_nowait()
        except queue.Empty:pass
        self.stream_mailbox.put_nowait(dict(op='vr_update',_pc_queued=time.monotonic(),**packet))
    def close(self):self.stop_event.set();self.join(timeout=5)
