#!/usr/bin/env python3
"""S600 stdio agent. Only query, disable and explicit set-current-zero frames.

Wire formats follow the archived openarm_can dm_motor_control.cpp. This file
uses Python's standard library so it runs on the S600 without a ROS environment.
"""
import collections
import fcntl
import json
import math
import os
from pathlib import Path
import queue
import secrets
import select
import socket
import struct
import subprocess
import sys
import threading
import time

VERSION = 1
STATUS = {0: '未使能', 1: '已使能', 8: '过压', 9: '欠压', 10: '过流',
          11: 'MOS 过温', 12: '电机过温', 13: '通信丢失', 14: '过载'}
PROFILES = {1: ('DM8009', 45., 54.), 2: ('DM8009', 45., 54.),
            3: ('DM4340', 10., 28.), 4: ('DM4340', 10., 28.),
            5: ('DM4310', 30., 10.), 6: ('DM4310', 30., 10.),
            7: ('DM4310', 30., 10.), 8: ('DM4310', 30., 10.)}
READ_RIDS = {7, 8, 10, 13, 14, 20, 21, 22, 23, 35}


def frame(can_id, data, fd=False):
    if not 0 <= can_id <= 0x7ff or len(data) != 8:
        raise ValueError('Invalid standard CAN frame')
    return struct.pack('=IBB2x', can_id, 8, 0) + data.ljust(64 if fd else 8, b'\0')


def query_frame(motor_id, rid=None, fd=True):
    if not 1 <= motor_id <= 0x7fe or (rid is not None and rid not in READ_RIDS):
        raise ValueError('Invalid read request')
    return frame(0x7ff, struct.pack('<HBBI', motor_id, 0xcc if rid is None else 0x33,
                                   0 if rid is None else rid, 0), fd)


def zero_frame(motor_id, command):
    if not 1 <= motor_id <= 0x7fe or command not in (0xfd, 0xfe):
        raise ValueError('Only disable and set-zero are permitted')
    return frame(motor_id, b'\xff' * 7 + bytes([command]), False)


def decode_state(data, limits):
    if len(data) != 8 or any(not math.isfinite(x) or x <= 0 for x in limits):
        raise ValueError('Invalid state or motor scale')
    p, v, t = limits
    scale = lambda n, mx, bits: n * 2 * mx / ((1 << bits) - 1) - mx
    return dict(status=data[0] >> 4, enabled=(data[0] >> 4) == 1,
                position_rad=scale((data[1] << 8) | data[2], p, 16),
                velocity=scale((data[3] << 4) | (data[4] >> 4), v, 12),
                torque=scale(((data[4] & 15) << 8) | data[5], t, 12),
                mos_temp=data[6], rotor_temp=data[7])


def enumerate_buses():
    rows = json.loads(subprocess.check_output(
        ['ip', '-j', '-details', '-statistics', 'link', 'show', 'type', 'can'], timeout=4))
    result = []
    for row in rows:
        name = row['ifname']
        path = Path('/sys/class/net') / name
        driver = (path / 'device/driver').resolve().name
        usb = (path / 'device').resolve().parent
        peak = False
        channel = None
        try:
            peak = (driver == 'peak_usb' and (usb / 'idVendor').read_text().strip() == '0c72'
                    and (usb / 'idProduct').read_text().strip() == '0011')
            channel = int((path / 'dev_id').read_text().strip(), 16)
        except (OSError, ValueError):
            pass
        data = row.get('linkinfo', {}).get('info_data', {})
        result.append(dict(name=name, ifindex=row['ifindex'], usb_path=str(usb),
                           up='UP' in row['flags'], fd=row.get('mtu') == 72,
                           state=data.get('state', row.get('operstate', 'UNKNOWN')),
                           bitrate=data.get('bittiming', {}).get('bitrate', 0),
                           dbitrate=data.get('data_bittiming', {}).get('bitrate', 0),
                           bus_errors=data.get('berr_counter', {}), driver=driver,
                           openarm=peak, channel=channel,
                           side=({0: '右臂', 1: '左臂'}.get(channel, '') if peak else ''),
                           stats=row.get('stats64', row.get('stats', {}))))
    return sorted(result, key=lambda r: r['name'])


class Motor:
    def __init__(self, motor_id, known=False):
        self.id = motor_id
        self.recv_id = motor_id + 0x10 if known else None
        model, v, t = PROFILES.get(motor_id, ('未知型号', 0., 0.)) if known else ('未知型号', 0., 0.)
        self.model = model
        self.limits = [12.5 if known else 0., v, t]
        self.params = {}
        self.confirmed = False
        self.state = None
        self.last = 0.
        self.responses = 0
        self.history = collections.deque(maxlen=30)

    def update(self, payload, now):
        self.state = decode_state(payload, self.limits)
        self.last = now
        self.responses += 1
        self.history.append((now, self.state['position_rad'], self.state['velocity']))

    def snapshot(self, now):
        state = self.state or dict(status=None, enabled=None, position_rad=None, velocity=None,
                                   torque=None, mos_temp=None, rotor_temp=None)
        return dict(id=self.id, recv_id=self.recv_id, model=self.model,
                    label=f'关节 J{self.id}' if self.id <= 7 else ('夹爪' if self.id == 8 else f'电机 {self.id}'),
                    confirmed=self.confirmed, fresh=now-self.last < .6,
                    age_ms=round((now-self.last)*1000) if self.last else None,
                    responses=self.responses, scale_source='设备寄存器' if all(r in self.params for r in (21,22,23)) else 'OpenArm 预设',
                    params=self.params, limits=self.limits, **state)


class Bus:
    def __init__(self, info, active=False):
        self.info = info
        self.sock = None
        self.error = ''
        self.active = active or info['openarm']
        self.motors = {i: Motor(i, True) for i in range(1, 9)} if info['openarm'] else {}
        self.pending = {}
        self.extra_reads = collections.deque()
        self.next_id = 1
        self.scan_round = 0
        self.last_poll = 0.
        self.last_scan = 0.
        self.external_control = -100.
        self.rx = 0
        self.tx = 0
        self.error_frames = 0
        self.connect()

    def connect(self):
        if not self.info['up'] or not self.active:
            return
        try:
            s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            # CAN_RAW_ERR_FILTER is enum value 2 in linux/can/raw.h; Python
            # 3.12 does not expose this name on the S600 distribution.
            s.setsockopt(socket.SOL_CAN_RAW, getattr(socket, 'CAN_RAW_ERR_FILTER', 2),
                         struct.pack('=I', 0x1fffffff))
            s.bind((self.info['name'],))
            s.setblocking(False)
            self.sock = s
            self.error = ''
        except OSError as exc:
            self.error = str(exc)

    def send(self, packet):
        if not self.sock or not self.info['up'] or self.info['state'] == 'BUS-OFF':
            raise RuntimeError(f"{self.info['name']} 总线不可用")
        sent = self.sock.send(packet)
        if sent != len(packet):
            raise RuntimeError('CAN frame write incomplete')
        self.tx += 1

    def query(self, mid, rid=None):
        self.send(query_frame(mid, rid, self.info['fd']))
        if rid is not None:
            self.pending[(mid, rid)] = time.monotonic()

    def tick(self, now, scanning=True):
        if not self.sock:
            return
        if not self.info['up'] or self.info['state'] in ('BUS-OFF', 'STOPPED'):
            self.error = '总线未就绪，等待接口恢复'
            return
        if self.error == '总线未就绪，等待接口恢复':
            self.error = ''
        try:
            if now-self.last_poll >= .1:
                for mid in self.motors:
                    self.query(mid)
                self.last_poll = now
            # Discovery reads the current baudrate without taking a live bus down.
            # Two sweeps of all standard motor IDs; a UI rescan restarts them.
            if scanning and now-self.last_scan >= .012:
                if self.extra_reads:
                    mid, rid = self.extra_reads.popleft()
                    self.query(mid, rid)
                elif self.scan_round < 2:
                    for _ in range(2):
                        self.query(self.next_id, 7)
                        self.next_id += 1
                        if self.next_id > 0x7fe:
                            self.next_id = 1
                            self.scan_round += 1
                            break
                self.last_scan = now
            self.pending = {k: t for k, t in self.pending.items() if now-t < 2}
        except (OSError, RuntimeError) as exc:
            self.error = str(exc)

    def ingest(self, packet, now):
        if len(packet) not in (16, 72):
            return
        raw_id, length = struct.unpack_from('=IB', packet)
        if raw_id & 0x20000000:
            self.error_frames += 1
            self.error = 'CAN 错误帧，检查总线状态'
            return
        if raw_id & 0xc0000000 or length != 8:
            return
        can_id = raw_id & 0x7ff
        data = packet[8:16]
        self.rx += 1
        mid = data[0] | data[1] << 8
        rid = data[3]
        if can_id != 0x7ff and data[2] == 0x33 and (mid, rid) in self.pending:
            value = struct.unpack('<I' if 7 <= rid <= 10 or 13 <= rid <= 16 or rid == 35 else '<f', data[4:])[0]
            if rid == 7 and value == can_id and 0 <= value <= 0x7fe:
                motor = self.motors.setdefault(mid, Motor(mid))
                first = not motor.confirmed
                motor.recv_id, motor.confirmed = int(value), True
                if first:
                    self.extra_reads.extend((mid, r) for r in [21, 22, 23, 8, 10, 13, 14, 20, 35] * 2)
            motor = self.motors.get(mid)
            if motor and motor.recv_id == can_id and math.isfinite(value):
                motor.params[rid] = value
                if rid in (21,22,23) and .001 < value < 10000:
                    motor.limits[rid-21] = float(value)
            return
        matches = [m for m in self.motors.values() if m.recv_id == can_id]
        # A shared receive ID is ambiguous above motor ID 15; never guess.
        if len(matches) > 1:
            matches = [m for m in matches if m.id <= 15 and m.id == data[0] & 15]
        if len(matches) == 1:
            m = matches[0]
            if data[0] & 15 == m.id & 15 and all(x > 0 for x in m.limits):
                m.update(data, now)
                return
        if can_id in self.motors or (can_id == 0x7ff and data[2] == 0x55):
            self.external_control = now

    def drain(self):
        if not self.sock:
            return
        for _ in range(500):
            try:
                self.ingest(self.sock.recv(72), time.monotonic())
            except BlockingIOError:
                break
            except OSError as exc:
                self.error = str(exc)
                break

    def snapshot(self, now):
        progress = min(100, (self.scan_round*2046+self.next_id-1)/4092*100)
        return dict(**self.info, monitoring=self.active, error=self.error, tx=self.tx, rx=self.rx,
                    error_frames=self.error_frames, scan_progress=round(progress),
                    motors=[m.snapshot(now) for m in sorted(self.motors.values(), key=lambda m: m.id)])


def validate_targets(buses, targets, now):
    if not isinstance(targets, list) or not 1 <= len(targets) <= 64:
        raise ValueError('请选择 1–64 个电机')
    normalized = []
    seen = set()
    for item in targets:
        name, mid = item['bus'], item['id']
        if not isinstance(mid, int) or isinstance(mid, bool) or (name, mid) in seen:
            raise ValueError('电机选择无效或重复')
        seen.add((name, mid))
        b = buses[name]
        m = b.motors[mid]
        if not b.sock or not b.info['up'] or b.info['state'] != 'ERROR-ACTIVE':
            raise ValueError(f'{name} 总线状态异常')
        if now-b.external_control < 2:
            raise ValueError(f'{name} 检测到其他控制命令，请先停止控制程序')
        if any(x.state and now-x.last < .6 and x.state['status'] != 0 for x in b.motors.values()):
            raise ValueError(f'{name} 存在使能或故障电机，请先停止驱动并解除使能')
        if not m.confirmed or not m.state or now-m.last > .35 or m.state['status'] != 0:
            raise ValueError(f'{name} / {mid} 必须有新鲜反馈且处于未使能状态')
        if len([x for x in b.motors.values() if x.recv_id == m.recv_id]) != 1:
            raise ValueError(f'{name} / {mid} 反馈 ID 冲突，不能确认目标')
        history = [x for x in m.history if now-x[0] <= .75]
        if (len(history) < 5 or history[-1][0]-history[0][0] < .45
                or max(x[1] for x in history)-min(x[1] for x in history) > .012
                or max(abs(x[2]) for x in history) > .08):
            raise ValueError(f'{name} / {mid} 尚未静止，请支撑好机械臂并保持零位约 1 秒')
        normalized.append((b, m))
    return normalized


class Agent:
    def __init__(self, read_only=False):
        self.read_only = read_only
        self.buses = {}
        self.commands = queue.Queue()
        self.tickets = {}
        self.running = True
        self.journal = Path.home()/'.local/state/openarm_console/zero_audit.jsonl'
        self.journal.parent.mkdir(parents=True, exist_ok=True)
        self.session = secrets.token_hex(8)
        self.last_ping = time.monotonic()
        self.lock_file = None

    def emit(self, kind, **kw):
        print(json.dumps(dict(type=kind, **kw), ensure_ascii=False, allow_nan=False), flush=True)

    def audit(self, entry):
        line = dict(timestamp=time.time(), session=self.session, **entry)
        with self.journal.open('a') as f:
            os.chmod(self.journal, 0o600)
            f.write(json.dumps(line, ensure_ascii=False, allow_nan=False)+'\n')
            f.flush()
            os.fsync(f.fileno())

    def refresh_buses(self):
        infos = enumerate_buses()
        present = {i['name'] for i in infos}
        for name in list(self.buses):
            if name not in present:
                b = self.buses.pop(name)
                if b.sock:
                    b.sock.close()
        for info in infos:
            name = info['name']
            if name in self.buses and self.buses[name].info.get('ifindex') != info['ifindex']:
                previous = self.buses.pop(name)
                if previous.sock:
                    previous.sock.close()
                self.tickets.clear()
            if name not in self.buses:
                self.buses[name] = Bus(info)
            else:
                b = self.buses[name]
                changed = (b.info['up'], b.info['fd']) != (info['up'], info['fd'])
                b.info = info
                if changed:
                    if b.sock:
                        b.sock.close()
                    b.sock = None
                if not b.sock:
                    b.connect()

    def snapshot(self):
        now = time.monotonic()
        self.emit('snapshot', session=self.session, time=time.time(),
                  buses=[b.snapshot(now) for b in self.buses.values()])

    def pump(self, seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            for b in self.buses.values():
                b.tick(time.monotonic(), scanning=False)
                b.drain()
            time.sleep(.004)

    def prepare(self, request):
        self.pump(.13)
        targets = request['targets']
        motors = validate_targets(self.buses, targets, time.monotonic())
        token = secrets.token_hex(24)
        before = [dict(bus=b.info['name'], **m.snapshot(time.monotonic())) for b, m in motors]
        identities = [(b.info.get('ifindex'), b.info.get('usb_path'), m.recv_id) for b,m in motors]
        self.tickets = {token: dict(created=time.monotonic(), targets=targets, before=before,
                                   identities=identities)}
        return dict(token=token, expires_in=60, before=before)

    def commit(self, request):
        ticket = self.tickets.pop(request.get('token', ''), None)
        if not ticket or time.monotonic()-ticket['created'] > 60:
            raise ValueError('确认已过期或已使用，请重新选择置零')
        self.pump(.15)
        motors = validate_targets(self.buses, ticket['targets'], time.monotonic())
        def check_confirmed_pose(index, b, m):
            identity = (b.info.get('ifindex'), b.info.get('usb_path'), m.recv_id)
            if identity != ticket['identities'][index]:
                raise ValueError('电机或总线标识已变化，请重新确认目标')
            if abs(m.state['position_rad']-ticket['before'][index]['position_rad']) > .02:
                raise ValueError(f"{b.info['name']} / {m.id} 已离开确认时的位置，请重新确认零位")
        for index, (b,m) in enumerate(motors):
            check_confirmed_pose(index,b,m)
        operation = secrets.token_hex(12)
        self.audit(dict(operation=operation, phase='intent', before=ticket['before']))
        results = []
        for index, (b, m) in enumerate(motors):
            row = dict(bus=b.info['name'], id=m.id, written=False, verified=False)
            try:
                if not self.running or time.monotonic()-self.last_ping > 12:
                    raise RuntimeError('连接已断开，停止后续置零')
                # Refresh and recheck the whole set before each irreversible write.
                validate_targets(self.buses, ticket['targets'], time.monotonic())
                baseline = m.responses
                b.send(zero_frame(m.id, 0xfd))
                self.pump(.15)
                if m.responses <= baseline or m.state['status'] != 0:
                    raise RuntimeError('停用状态未确认，未发送置零')
                validate_targets(self.buses, ticket['targets'], time.monotonic())
                check_confirmed_pose(index,b,m)
                self.audit(dict(operation=operation, phase='before_write', bus=row['bus'], id=m.id,
                                position_rad=m.state['position_rad']))
                baseline = m.responses
                b.send(zero_frame(m.id, 0xfe))
                row['written'] = True
                m.history.clear()
                self.pump(.15)
                b.send(zero_frame(m.id, 0xfd))
                self.pump(.85)
                row['after_rad'] = m.state['position_rad']
                row['verified'] = (m.responses >= baseline+3 and time.monotonic()-m.last < .35
                                   and m.state['status'] == 0 and abs(row['after_rad']) <= .015)
                if not row['verified']:
                    raise RuntimeError('置零已发出，但新反馈未确认归零；请检查日志，不要自动重试')
            except Exception as exc:
                row['error'] = str(exc)
            results.append(row)
            self.audit(dict(operation=operation, phase='motor_result', result=row))
            self.emit('zero_progress', operation=operation, index=index+1, total=len(motors), result=row)
            self.snapshot()
            if not row['verified']:
                for remaining_b, remaining_m in motors[index+1:]:
                    results.append(dict(bus=remaining_b.info['name'], id=remaining_m.id,
                                        written=False, verified=False, error='前一电机未确认，未执行'))
                break
        ok = all(r['verified'] for r in results)
        self.audit(dict(operation=operation, phase='complete', ok=ok, results=results))
        return dict(ok=ok, operation=operation, results=results, audit_path=str(self.journal))

    def handle(self, request):
        op = request.get('op')
        self.last_ping = time.monotonic()
        if op == 'ping':
            return
        try:
            result = {}
            if getattr(self, 'read_only', False) and op not in ('ping', 'rescan', 'quit'):
                raise ValueError('只读校验会话禁止配置、置零和任何电机写入')
            if op == 'prepare_zero':
                result = self.prepare(request)
            elif op == 'commit_zero':
                result = self.commit(request)
            elif op == 'rescan':
                self.refresh_buses()
                for b in self.buses.values():
                    b.next_id, b.scan_round = 1, 0
            elif op == 'scan_bus':
                b = self.buses[request['bus']]
                b.active = True
                if not b.sock:
                    b.connect()
                b.next_id, b.scan_round = 1, 0
            elif op == 'configure':
                path = Path.home()/'openarm_s600/configure_can.py'
                if not path.is_file():
                    raise RuntimeError('未安装已验证的 S600 CAN 配置工具')
                r = subprocess.run(['python3', str(path), '--apply'], capture_output=True, text=True, timeout=10)
                if r.returncode:
                    raise RuntimeError(r.stderr.strip()[-1200:])
                self.refresh_buses()
            elif op == 'quit':
                self.running = False
            else:
                raise ValueError('Unsupported operation')
            self.emit('reply', id=request.get('id'), op=op, ok=True, result=result)
        except Exception as exc:
            self.emit('reply', id=request.get('id'), op=op, ok=False, error=str(exc))

    def read_input(self):
        try:
            for line in sys.stdin:
                if len(line) > 32768:
                    break
                try:
                    item = json.loads(line)
                    if isinstance(item, dict):
                        self.last_ping = time.monotonic()
                        if item.get('op') != 'ping':
                            self.commands.put(item)
                except ValueError:
                    pass
        finally:
            self.running = False

    def run(self):
        lock = Path.home()/'openarm_s600/.driver.lock'
        if not lock.parent.is_dir():
            lock = self.journal.parent/'driver.lock'
        self.lock_file = lock.open('a')
        try:
            fcntl.flock(self.lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError('S600 上已有 OpenArm 驱动或检查程序占用总线，请先停止该程序')
        self.refresh_buses()
        self.emit('hello', version=VERSION, hostname=socket.gethostname(), session=self.session,
                  audit_path=str(self.journal), read_only=self.read_only,
                  mode='read_queries_only' if self.read_only else 'read_queries_with_explicit_zero')
        threading.Thread(target=self.read_input, daemon=True).start()
        last_snapshot = last_inventory = 0.
        while self.running and time.monotonic()-self.last_ping < 20:
            now = time.monotonic()
            for b in self.buses.values():
                b.tick(now)
                b.drain()
            try:
                self.handle(self.commands.get_nowait())
            except queue.Empty:
                pass
            if now-last_inventory > 3:
                self.refresh_buses()
                last_inventory = now
            if now-last_snapshot > .1:
                self.snapshot()
                last_snapshot = now
            time.sleep(.004)
        for b in self.buses.values():
            if b.sock:
                b.sock.close()
        self.lock_file.close()


if __name__ == '__main__':
    try:
        import argparse
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('--read-only', action='store_true')
        Agent(read_only=parser.parse_args().read_only).run()
    except (BrokenPipeError, KeyboardInterrupt):
        pass
    except Exception as exc:
        print(json.dumps(dict(type='fatal', error=str(exc)), ensure_ascii=False), flush=True)
        raise SystemExit(1)
