"""Local operator console for the dedicated S600 gravity hand-guiding session."""
import argparse
import json
from pathlib import Path
import select
import signal
import sys
import time

from openarm_live_pc.model import PinocchioModel, map_feedback
from openarm_motion.session import Session
from openarm_motion_pc.continuous_recording import ContinuousRecording, list_takes
from openarm_motion_pc.prepare import prepare
from openarm_motion_pc.teach_planning import plannable_points
from openarm_motion_pc.teach_points import load_points, measured_point, points_file, save_point


FOLDER = Path(__file__).resolve().parent / 'log' / 'hand_guiding'
LOG_FIELDS = ('arm_phase', 'peak_speed_rad_s', 'kp_scale', 'gravity_ramp', 'gravity_model_nm',
              'torque_ff_nm', 'torques', 'actual_positions', 'actual_velocities', 'desired_positions',
              'position_errors', 'motor_status', 'loop_last_ms', 'max_feedback_age_ms')


def status_line(snap):
    mode = snap['mode']
    if mode == 'HAND_GUIDING':
        phases = snap['diagnostics'].get('arm_phase', {})
        labels = {'HOLD': '保持', 'DRAG': '拖动'}
        return 'HAND_GUIDING  左臂 {}  右臂 {}'.format(
            labels.get(phases.get('left'), '…'), labels.get(phases.get('right'), '…'))
    if mode == 'DISABLED' and snap.get('can_arm'):
        return 'DISABLED  16/16 就绪。支撑双臂并保持静止，输入 enable 再按回车。'
    return f"{mode}  {snap.get('preflight_error') or snap['reason']}"


def disable(session):
    snap = session.latest or {}
    previous_sample = snap.get('monotonic', 0.)
    capture = (snap.get('recorder') or {}).get('recording')
    session.rpc('disable')
    print('已发送失能，正在核对电机反馈。', flush=True)
    deadline = time.monotonic() + 4.
    while time.monotonic() < deadline:
        snap = session.latest or {}
        motors = [m for b in snap.get('buses', []) if b.get('openarm') for m in b['motors']]
        if (session.fresh() and snap.get('monotonic', 0.) > previous_sample
                and snap.get('mode') == 'DISABLED' and len(motors) == 16
                and all(m.get('fresh') and m.get('status') == 0 for m in motors)):
            print('已确认 16/16 电机失能。', flush=True)
            break
        time.sleep(.04)
    else:
        print('尚未确认全部电机失能，请继续支撑双臂并检查现场反馈。', flush=True)
    if capture:
        deadline = time.monotonic() + 4.
        while not session.stop_event.is_set() and time.monotonic() < deadline:
            result = session.downloads.records.get(capture, {})
            if result.get('path'):
                print('控制周期日志：', result['path'], flush=True)
                return
            if result.get('error'):
                print('控制周期日志：', result['error'], flush=True)
                return
            time.sleep(.05)
        print('控制周期日志仍在保存，板端目录 ~/.local/state/openarm_motion/traces/', flush=True)


def run(simulation, *, continuous=False):
    urdf, _, config = prepare(hand_guiding=True, log_dir=FOLDER)
    model = None
    keypoints = points_file(FOLDER, simulation)
    recording = ContinuousRecording(FOLDER, simulation) if continuous else None
    session = Session(dict(host='192.168.1.135', user='sunrise', port=22,
                           gravity_scale=config['gravity_scale'], command_interface='hand_guiding'),
                      FOLDER / 'motion.pyz', simulation, snapshot_callback=recording.observe if recording else None)
    path = FOLDER / f"{'sim' if simulation else 's600'}_{time.time_ns()}.jsonl"
    print('双臂重力拖动 ·', '模拟器' if simulation else 'S600 真机', flush=True)
    print('enable 使能  |  status 状态  |  disable 失能  |  reset 复位故障  |  quit 退出', flush=True)
    if recording:
        print('连续录制：start 开始，stop 结束并保存，discard 放弃，list 查看已保存的轨迹。', flush=True)
        print('每段短于 120 秒，最多 4000 帧。停顿也会录下；到达上限后输入 stop 保存，再 start 录下一段。失能或退出前请先保存。', flush=True)
    else:
        print('输入正整数记录编号点（如 1）；replace 1 重录；list 查看编号。', flush=True)
        print('关键点文件：', keypoints, flush=True)
    print('诊断日志：', path, flush=True)
    with path.open('x', encoding='utf-8', buffering=1) as log:
        log.write(json.dumps(dict(type='header', time=time.time(), simulation=simulation, config=config))+'\n')
        session.start()
        last_snap = last_status = None
        requested = False
        try:
            while not session.stop_event.is_set():
                if recording:
                    notice = recording.poll(session)
                    if notice:
                        print(notice, flush=True)
                snap = session.latest
                if snap and snap is not last_snap:
                    last_snap = snap
                    diagnostic = snap.get('diagnostics', {})
                    row = dict(type='snapshot', time=time.time(), monotonic=snap['monotonic'],
                               mode=snap['mode'], reason=snap['reason'], preflight_error=snap['preflight_error'])
                    if snap['mode'] in ('ARMING', 'HAND_GUIDING'):
                        row.update({k: diagnostic[k] for k in LOG_FIELDS if k in diagnostic})
                    log.write(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(',', ':'))+'\n')
                    status = status_line(snap)
                    if status != last_status:
                        print(status, flush=True)
                        last_status = status
                elif snap and not session.fresh() and last_status != 'STALE':
                    print('反馈已中断，请支撑双臂。等待新的 S600 状态。', flush=True)
                    last_status = 'STALE'
                if not select.select([sys.stdin], [], [], .04)[0]:
                    continue
                line = sys.stdin.readline()
                if not line or line.strip().lower() == 'quit':
                    break
                command = line.strip().lower()
                failure_label = '指令结果'
                try:
                    if command == 'enable':
                        if not session.fresh() or not snap or snap['mode'] != 'DISABLED' or not snap['can_arm']:
                            raise ValueError('请等待 DISABLED 和 16/16 就绪，再确认使能')
                        q, _, _, _ = map_feedback(snap)
                        requested = True
                        session.rpc('arm', expected_positions=q)
                    elif command == 'disable':
                        if recording and recording.discard():
                            print('已放弃未保存的录制。', flush=True)
                        disable(session)
                        requested = False
                    elif command == 'reset':
                        if not session.fresh() or not snap or snap['mode'] != 'FAULT':
                            raise ValueError('仅可在有反馈的 FAULT 状态下复位')
                        session.rpc('reset')
                    elif command == 'status':
                        print(status_line(snap) if session.fresh() else session.error or '等待新反馈', flush=True)
                        if recording:
                            print(recording.status(), flush=True)
                    elif recording:
                        if command == 'start':
                            recording.start(session)
                            print('录制中，请拖动双臂，结束时输入 stop。', flush=True)
                        elif command == 'stop':
                            saved, count, duration = recording.stop(session)
                            print(f'已保存连续轨迹：{saved}（{count} 帧，{duration:.3f} 秒）', flush=True)
                        elif command == 'discard':
                            print('已放弃未保存的录制。' if recording.discard() else '当前没有未保存的录制。', flush=True)
                        elif command == 'list':
                            takes = list_takes(FOLDER, simulation)
                            print('已保存的连续轨迹：', *(p.name for p in takes), sep='\n', flush=True)
                            if not takes:
                                print('暂无录制', flush=True)
                        elif command:
                            print('可用指令：start、stop、discard、list、enable、status、disable、reset、quit', flush=True)
                    elif command == 'list':
                        valid, rejected = plannable_points(load_points(keypoints, simulation))
                        print('已记录编号：', '、'.join(map(str, valid)) or '暂无有效点', flush=True)
                        for number, reason in rejected.items():
                            print(f'旧点 {number} 需重录：{reason}。调整后输入 replace {number}。', flush=True)
                    elif command.isdecimal() or command.split()[:1] == ['replace']:
                        parts = command.split()
                        replace = parts[0] == 'replace'
                        if (len(parts) != (2 if replace else 1) or not parts[-1].isascii()
                                or not parts[-1].isdecimal() or int(parts[-1]) < 1):
                            raise ValueError('用正整数新增，或用 replace N 重录已有编号')
                        number = int(parts[-1])
                        failure_label = f'点 {number} 未覆盖' if replace else f'点 {number} 未记录'
                        if model is None:
                            model = PinocchioModel(urdf)
                        point = measured_point(session, model)
                        save_point(keypoints, simulation, number, point, replace=replace)
                        print(f'已{"重录" if replace else "记录"}点 {number}（16 个实测关节和左右末端）', flush=True)
                    elif command:
                        print('可用指令：正整数、replace N、list、enable、status、disable、reset、quit', flush=True)
                except (RuntimeError, ValueError, OSError) as exc:
                    print(f'{failure_label}：{exc}', flush=True)
            if session.stop_event.is_set() and session.error:
                raise RuntimeError(session.error)
        finally:
            if recording and recording.discard():
                print('会话结束，未保存的录制已放弃。', flush=True)
            try:
                if requested and session.hello and not session.stop_event.is_set():
                    disable(session)
            finally:
                session.close()
                log.write(json.dumps(dict(type='end', time=time.time(), link_error=session.error))+'\n')


def main():
    parser = argparse.ArgumentParser(description='双臂重力拖动，停稳后就地保持')
    parser.add_argument('--simulate', action='store_true', help='使用本地无 CAN 模拟器')
    parser.add_argument('--continuous', action='store_true', help='按实际反馈时间连续录制双臂运动')
    args = parser.parse_args()
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        run(args.simulate, continuous=args.continuous)
    except KeyboardInterrupt:
        return 0
    except Exception as exc:
        print('拖动会话结束：', exc, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
