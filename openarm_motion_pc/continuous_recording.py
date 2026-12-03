"""Continuous, time-stamped 14-joint feedback from one hand-guiding session."""
from datetime import datetime
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import threading
import time
import uuid

from openarm_live_pc.model import map_feedback
from openarm_motion_pc.teach_planning import ARM_JOINT_NAMES, plannable_points


MAX_GAP = .3  # Same interval used by Session.fresh() on the PC.
MAX_SECONDS = 120.  # Joint trajectory time and point-count limits on the S600.
MAX_SAMPLES = 4000


def _directory(folder, simulation):
    return Path(folder) / 'continuous' / ('sim' if simulation else 's600')


def list_takes(folder, simulation):
    return sorted(p for p in _directory(folder, simulation).glob('take_*.json') if p.is_file())


def _number(value):
    if type(value) not in (float, int):
        raise ValueError('时间或关节反馈不是数值')
    try:
        n = float(value)
    except OverflowError as exc:
        raise ValueError('数值溢出') from exc
    if not math.isfinite(n):
        raise ValueError('时间或关节反馈不是有限数值')
    return n


def _check_time(stamp, previous):
    if previous is None:
        if stamp != 0.:
            raise ValueError('首帧相对时间必须为 0')
    elif not 1e-6 <= stamp - previous < MAX_GAP:
        raise ValueError('采样时间不连续（间隔须至少 1 µs 且小于 300 ms）')


def _arm_positions(q):
    positions = [_number(q[n]) for n in ARM_JOINT_NAMES]
    _, rejected = plannable_points({1: {'positions': dict(zip(ARM_JOINT_NAMES, positions))}})
    if rejected:
        raise ValueError(rejected[1])
    return positions


def load_take(path, simulation):
    """Validate a completed take and normalize its joint order for replay."""
    with Path(path).open(encoding='utf-8') as source:
        data = json.load(source)
    if (not isinstance(data, dict) or type(data.get('version')) is not int or data['version'] != 1
            or data.get('simulation') is not simulation):
        raise ValueError('连续录制文件版本或真机/模拟标记不匹配')
    names = data.get('joint_names')
    if (not isinstance(names, list) or len(names) != len(ARM_JOINT_NAMES)
            or not all(isinstance(n, str) for n in names) or set(names) != set(ARM_JOINT_NAMES)):
        raise ValueError('连续录制必须包含左右臂 14 个不重复的臂关节')
    rows = data.get('samples')
    if not isinstance(rows, list) or not 2 <= len(rows) <= MAX_SAMPLES:
        raise ValueError('连续录制每段需要 2 至 4000 帧')
    samples = []
    previous = None
    for index, row in enumerate(rows, start=1):
        try:
            if not isinstance(row, dict) or not isinstance(row.get('positions'), list) or len(row['positions']) != len(names):
                raise ValueError('关节反馈不完整')
            stamp = _number(row.get('t'))
            _check_time(stamp, previous)
            if stamp >= MAX_SECONDS:
                raise ValueError('单段回放的原始时长须短于 120 秒')
            positions = _arm_positions(dict(zip(names, row['positions'])))
        except ValueError as exc:
            raise ValueError(f'第 {index} 帧：{exc}') from exc
        samples.append(dict(t=stamp, positions=positions))
        previous = stamp
    return dict(data, joint_names=list(ARM_JOINT_NAMES), samples=samples)


def _save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = None
    try:
        with NamedTemporaryFile('w', encoding='utf-8', dir=path.parent, delete=False) as out:
            tmp = Path(out.name)
            json.dump(data, out, ensure_ascii=False, allow_nan=False, separators=(',', ':'))
            out.write('\n')
            out.flush()
            os.fsync(out.fileno())
        os.replace(tmp, path)
    finally:
        if tmp is not None:
            tmp.unlink(missing_ok=True)


class ContinuousRecording:
    def __init__(self, folder, simulation, clock=time.monotonic):
        self.folder = folder
        self.simulation = simulation
        self.clock = clock
        self.lock = threading.Lock()
        self.latest = None
        self.received = None
        self.samples = None
        self.pending = None
        self.error = ''
        self.notice = ''

    def _read(self, snapshot):
        if snapshot.get('mode') != 'HAND_GUIDING' or type(snapshot.get('epoch')) is not int:
            raise ValueError('需要已使能且连续的 HAND_GUIDING 会话')
        if snapshot['epoch'] != self.epoch:
            raise ValueError('控制会话已切换')
        q, _, _, raw = map_feedback(snapshot)
        for name, motor in raw.items():
            if motor.get('status') != 1 or not 0 <= _number(motor.get('age_ms')) <= 180:
                raise ValueError(f'{name} 未使能或电机反馈过期')
        return _number(snapshot.get('monotonic')), _arm_positions(q)

    def _invalidate(self, reason):
        self.samples = None
        self.error = str(reason)
        self.notice = f'本段录制已作废：{reason}。调整后输入 start 重新录制。'

    def _finish(self, *, at_limit=False):
        name = datetime.fromtimestamp(self.recorded_at).strftime('take_%Y%m%d_%H%M%S_%f_')
        path = _directory(self.folder, self.simulation) / (name + uuid.uuid4().hex + '.json')
        data = dict(version=1, simulation=self.simulation, recorded_at=self.recorded_at,
                    joint_names=list(ARM_JOINT_NAMES), samples=self.samples)
        self.pending = (path, data)
        self.samples = None
        if at_limit:
            self.notice = '本段已到上限，输入 stop 保存，再 start 录下一段。'

    def observe(self, snapshot, received):
        """Runs for each received board snapshot, including batches from the same SSH poll."""
        with self.lock:
            previous_received = self.received
            self.latest, self.received = snapshot, received
            if self.samples is None:
                return
            try:
                if not 0 <= received - previous_received < MAX_GAP:
                    raise ValueError('PC 接收反馈中断超过 300 ms')
                stamp, q = self._read(snapshot)
                t = stamp - self.origin
                _check_time(t, self.samples[-1]['t'])
                if t >= MAX_SECONDS:
                    self._finish(at_limit=True)
                else:
                    self.samples.append(dict(t=t, positions=q))
                    if len(self.samples) == MAX_SAMPLES:
                        self._finish(at_limit=True)
            except Exception as exc:
                # A malformed recording input must never terminate the SSH heartbeat.
                self._invalidate(exc)

    def _fresh(self, session):
        return (self.latest is not None and session.fresh()
                and 0 <= self.clock() - self.received < MAX_GAP)

    def start(self, session):
        with self.lock:
            if self.samples is not None or self.pending is not None:
                raise ValueError('已有录制，请先用 stop 保存或 discard 放弃')
            if not self._fresh(session):
                raise ValueError('没有新鲜的板端反馈')
            self.epoch = self.latest.get('epoch')
            try:
                self.origin, positions = self._read(self.latest)
            except (KeyError, TypeError, OverflowError) as exc:
                raise ValueError(f'首帧反馈无效：{exc}') from exc
            self.recorded_at = time.time()
            self.samples = [dict(t=0., positions=positions)]
            self.error = self.notice = ''

    def poll(self, session):
        with self.lock:
            if self.samples is not None and not self._fresh(session):
                self._invalidate('板端反馈断开或过期')
            notice, self.notice = self.notice, ''
            return notice

    def discard(self):
        with self.lock:
            had_take = self.samples is not None or self.pending is not None or bool(self.error)
            self.samples = self.pending = None
            self.error = self.notice = ''
            return had_take

    def status(self):
        with self.lock:
            if self.samples is not None:
                return f"录制中，已收 {len(self.samples)} 帧、{self.samples[-1]['t']:.3f} 秒"
            if self.pending is not None:
                return '录制已结束，输入 stop 保存'
            return f'本段已作废：{self.error}' if self.error else '当前未录制'

    def stop(self, session):
        with self.lock:
            if self.samples is not None:
                if not self._fresh(session):
                    self._invalidate('板端反馈断开或过期')
                elif len(self.samples) < 2:
                    self._invalidate('不足两帧')
                else:
                    self._finish()
            if self.pending is None:
                raise ValueError(f'本段未保存：{self.error or "没有正在录制的轨迹"}')
            path, data = self.pending
        # Saving a large file must not block the snapshot/heartbeat thread.
        # On a filesystem error the same finalized take may be saved again.
        try:
            _save(path, data)
        except OSError as exc:
            raise OSError(f'写盘失败：{exc}。录制内容仍在内存，可输入 stop 重试。') from exc
        with self.lock:
            self.pending = None
        return path, len(data['samples']), data['samples'][-1]['t']
