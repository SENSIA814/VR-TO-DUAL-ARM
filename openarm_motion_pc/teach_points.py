"""PC storage for numbered poses sampled during gravity hand guiding."""
import fcntl
import json
import math
import os
from pathlib import Path
from tempfile import NamedTemporaryFile
import time

import pinocchio as pin

from openarm_live_pc.model import JOINT_NAMES, map_feedback
from openarm_motion_pc.teach_planning import plannable_points


BASE = 'openarm_body_link0'
TIPS = {side: f'openarm_{side}_ee_base_link' for side in ('left', 'right')}


def points_file(folder, simulation):
    return Path(folder) / ('keypoints_sim.json' if simulation else 'keypoints.json')


def _finite(value):
    if type(value) not in (float, int):
        return False
    try:
        return math.isfinite(value)
    except OverflowError:
        return False


def _valid_pose(pose, frame):
    if not isinstance(pose, dict) or pose.get('frame') != frame or pose.get('reference_frame') != BASE:
        return False
    xyz, quat = pose.get('xyz_m'), pose.get('xyzw')
    return (isinstance(xyz, list) and len(xyz) == 3 and all(map(_finite, xyz))
            and isinstance(quat, list) and len(quat) == 4 and all(map(_finite, quat))
            and abs(math.hypot(*quat) - 1.) < 1e-5)


def _validate(point):
    if not isinstance(point, dict) or not all(_finite(point.get(k)) for k in ('time', 'snapshot_monotonic')):
        raise ValueError('关键点缺少有效的记录时间')
    q = point.get('positions')
    if not isinstance(q, dict) or q.keys() != set(JOINT_NAMES) or not all(map(_finite, q.values())):
        raise ValueError('关键点需要完整、有限的 16 个模型关节角')
    ends = point.get('end_effectors')
    if not isinstance(ends, dict) or not all(_valid_pose(ends.get(s), tip) for s, tip in TIPS.items()):
        raise ValueError('关键点缺少有效的左右末端位姿')


def load_points(path, simulation):
    """Read the current complete generation. An absent file has no recorded points."""
    try:
        with Path(path).open(encoding='utf-8') as src:
            data = json.load(src)
    except FileNotFoundError:
        return {}
    if (not isinstance(data, dict) or type(data.get('version')) is not int or data['version'] != 1
            or data.get('simulation') is not simulation or not isinstance(data.get('points'), dict)):
        raise ValueError('关键点文件版本、真机/模拟标记或格式不匹配')
    points = {}
    for key, point in data['points'].items():
        if not key.isascii() or not key.isdecimal() or key.startswith('0'):
            raise ValueError('关键点文件中有无效编号')
        _validate(point)
        points[int(key)] = point
    return points


def measured_point(session, model):
    if not session.fresh():
        raise ValueError('S600 反馈已断开或过期')
    snapshot = session.latest
    if snapshot.get('mode') != 'HAND_GUIDING':
        raise ValueError('请在已使能的 HAND_GUIDING 模式下记录')
    captured_at = time.time()
    try:
        q, _, _, raw = map_feedback(snapshot)
        for name, motor in raw.items():
            if motor.get('status') != 1 or not 0 <= motor['age_ms'] <= 180:
                raise ValueError(f'{name} 未使能或反馈过期')
        transforms = model.fk(q)
        from_base = transforms[BASE].inverse()
        ends = {}
        for side, frame in TIPS.items():
            pose = from_base * transforms[frame]
            ends[side] = dict(frame=frame, reference_frame=BASE,
                              xyz_m=pose.translation.tolist(), xyzw=pin.Quaternion(pose.rotation).coeffs().tolist())
        point = dict(time=captured_at, snapshot_monotonic=snapshot['monotonic'],
                     positions=q, end_effectors=ends)
        _validate(point)
    except (KeyError, TypeError, OverflowError) as exc:
        raise ValueError(f'关节反馈或末端位姿数据不完整：{exc}') from exc
    return point


def save_point(path, simulation, number, point, *, replace=False):
    if type(number) is not int or number < 1:
        raise ValueError('请输入正整数编号')
    _validate(point)
    _, rejected = plannable_points({number: point})
    if rejected:
        raise ValueError(rejected[number])
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.with_suffix('.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        points = load_points(path, simulation)
        if number in points and not replace:
            raise ValueError(f'点 {number} 已存在；要重录请输入 replace {number}')
        if replace and number not in points:
            raise ValueError(f'点 {number} 尚未记录；要新增请直接输入 {number}')
        points[number] = point
        data = dict(version=1, simulation=simulation, points=dict(sorted(points.items())))
        tmp = None
        try:
            with NamedTemporaryFile('w', encoding='utf-8', dir=path.parent, delete=False) as out:
                tmp = Path(out.name)
                json.dump(data, out, ensure_ascii=False, allow_nan=False, indent=2)
                out.write('\n')
                out.flush()
                os.fsync(out.fileno())
            os.replace(tmp, path)
        finally:
            if tmp is not None:
                tmp.unlink(missing_ok=True)
