"""SSH stdio entrypoint. Starts DISABLED; no motor writes before user arm.

Trajectories are validated off the control thread. CAN/engine are owned by the
main thread. Input and bounded output queues prevent SSH IO blocking control.
"""
import argparse
import fcntl
import json
from pathlib import Path
import queue
import signal
import sys
import threading
import time
import zipfile

from .backend import CANBackend, SimBackend
from .engine import Engine
from .trajectory import Trajectory
from .trajectory_upload import TrajectoryUpload
from .recorder import TraceRecorder
from .gravity import GravityFeedforward, board_runtime


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--simulate',action='store_true');args=parser.parse_args()
    with zipfile.ZipFile(sys.argv[0]) as z:
        config=json.loads(z.read('settings.json'))
        urdf=z.read('gravity.urdf') if config.get('gravity_scale',0.) else None
    messages=queue.Queue(maxsize=32);output=queue.Queue(maxsize=128);stopping=threading.Event();heartbeat=[time.monotonic()]
    stream_mailbox=queue.Queue(maxsize=1)
    audit_path=Path.home()/'.local/state/openarm_motion/events.jsonl'
    if args.simulate:audit_path=Path('/tmp/openarm_motion_sim_events.jsonl')
    audit_path.parent.mkdir(parents=True,exist_ok=True)
    def emit(kind,**values):
        event=dict(type=kind,**values)
        if kind=='audit':
            with audit_path.open('a') as f:f.write(json.dumps(dict(time=time.time(),**event),ensure_ascii=False)+'\n')
        try:output.put_nowait(event)
        except queue.Full:stopping.set()
    def writer():
        try:
            while not stopping.is_set() or not output.empty():
                try:event=output.get(timeout=.1)
                except queue.Empty:continue
                print(json.dumps(event,ensure_ascii=False,allow_nan=False),flush=True)
        except Exception:stopping.set()
    def reader():
        try:
            while not stopping.is_set():
                line=sys.stdin.buffer.readline(2_000_001)
                if not line:break
                if len(line)>2_000_000:raise ValueError('Oversized input')
                request=json.loads(line)
                if request.get('op')=='ping':heartbeat[0]=time.monotonic()
                elif request.get('op')=='vr_update':
                    try:stream_mailbox.get_nowait()
                    except queue.Empty:pass
                    stream_mailbox.put_nowait(request)
                else:messages.put_nowait(request)
        except Exception:pass
        finally:stopping.set()
    for sig in (signal.SIGTERM,signal.SIGINT):signal.signal(sig,lambda *_:stopping.set())
    lock=None;backend=None;engine=None;recorder=None;can_configuration=None
    try:
        gravity=None
        if urdf:
            if not args.simulate:
                board_runtime()
            gravity=GravityFeedforward(urdf,config)
        if not args.simulate:
            lock=(Path.home()/'openarm_s600/.driver.lock').open('a')
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            # A reboot/USB reconnect leaves SocketCAN down. Initialize only
            # the identified PEAK pair, after acquiring the shared driver lock.
            # Never change a live port, and never enable a motor here.
            from openarm_s600.configure_can import configure
            try:
                can_configuration=configure(apply=True)
                if not can_configuration['ready']:raise RuntimeError('CAN pair did not become ERROR-ACTIVE at 1M/5M')
            except Exception as exc:
                raise RuntimeError(f'S600 CAN 初始化失败（电机尚未使能）：{exc}') from exc
            emit('audit',operation='can_startup',configuration=can_configuration)
        backend=SimBackend(config) if args.simulate else CANBackend(config)
        trace_folder=Path('/tmp/openarm_motion_sim_traces') if args.simulate else audit_path.parent/'traces'
        recorder=TraceRecorder(trace_folder,config,emit,simulation=args.simulate)
        engine=Engine(backend,config,emit,recorder=recorder,gravity=gravity)
        heartbeat[0]=time.monotonic()
        threading.Thread(target=writer,daemon=True).start();threading.Thread(target=reader,daemon=True).start()
        emit('hello',protocol=1,trajectory_upload=True,executor_revision=config['executor_revision'],command_interface=config['command_interface'],
            completion_policy=config['completion_policy'],control_hz=config['control_hz'],
            simulation=args.simulate,mode='DISABLED',read_only=False,kinematics='PC Pinocchio',audit_path=str(audit_path),
            can_configuration=can_configuration,gravity_scale=config.get('gravity_scale',0.),
            gravity_library=gravity.pin.__version__ if gravity else None)
        next_control=last_snapshot=0.;seen=set();validating=None;validated=queue.Queue();epoch=0
        upload=None;started_upload=None
        def validate(request,payload=None):
            try:
                data=request['trajectory'] if payload is None else json.loads(payload)
                validated.put((request,Trajectory(data,config),None))
            except Exception as exc:validated.put((request,None,str(exc)))
        while not stopping.is_set():
            now=time.monotonic();backend.poll();engine.last_ping=heartbeat[0]
            if upload and (upload.expired(now) or upload.epoch!=epoch or engine.mode!='HOLD'):
                if upload.validating:validating=None
                upload=None
            try:
                target=stream_mailbox.get_nowait()
                engine.expire_stream(now)
                if engine.stream and target.get('token')==engine.stream.token:
                    try:engine.stream.update(target,now)
                    except Exception as exc:engine.stop_stream(str(exc))
            except queue.Empty:pass
            if now>=next_control:
                engine.tick();next_control+=.01
                if next_control<now:next_control=now+.01
            # No dead connection may leave enabled motors or a trajectory running.
            if now-heartbeat[0]>3:break
            if now-last_snapshot>=.05:
                ready=False;preflight=''
                if engine.mode=='DISABLED':
                    try:
                        checked=engine.check(require_disabled=True)
                        if not engine.stationary(checked):raise ValueError('请支撑机械臂并保持静止后使能')
                        ready=True
                    except Exception as exc:preflight=str(exc)
                snap=backend.snapshot();snap.update(mode=engine.mode,reason=engine.reason,simulation=args.simulate,
                    goal=engine.goal['id'] if engine.goal else None,heartbeat_age=now-heartbeat[0],epoch=epoch,
                    can_arm=ready,preflight_error=preflight,diagnostics=engine.diagnostics,last_result=engine.last_result,
                    recorder=recorder.status(),monotonic=now,vr_token=engine.stream.token if engine.stream else None,
                    vr_resume_token=engine.vr_resume_token)
                emit('snapshot',**{k:v for k,v in snap.items() if k!='type'});last_snapshot=now
            try:
                request=messages.get_nowait();op=request.get('op');rid=request.get('id')
                if not isinstance(rid,str) or not 1<=len(rid)<=100:raise ValueError('Invalid request id')
                # Reserve one goal id for a staged trajectory. Internal packets
                # are deduplicated by goal, offset and staging phase.
                if op not in ('upload_chunk','upload_prepare','upload_execute','upload_abort'):
                    key=request.get('goal') if op=='upload_begin' else rid
                    if not isinstance(key,str) or not 1<=len(key)<=100 or key in seen:
                        raise ValueError('Invalid or duplicate request id')
                    if len(seen)<10000:seen.add(key)
                    elif op not in ('stop','disable','quit'):
                        raise ValueError('Session request budget exceeded; reconnect disabled')
                if engine.guiding and op not in ('arm','disable','reset','quit'):
                    raise ValueError('独立拖动模式仅接受使能、失能、故障复位和退出')
                if op in ('trajectory','upload_begin'):
                    if validating or upload or engine.mode!='HOLD':raise ValueError('Controller must be in HOLD and idle')
                    if request.get('epoch')!=epoch:raise ValueError('Control state changed; trajectory request expired')
                    if op=='trajectory':
                        validating=rid;threading.Thread(target=validate,args=(request,),daemon=True).start()
                        continue
                    upload=TrajectoryUpload(request,time.monotonic())
                elif op=='upload_abort':
                    if upload and request.get('upload')==upload.token:
                        if upload.validating:validating=None
                        upload=None
                    elif (started_upload==(request.get('upload'),request.get('goal'))
                          and engine.goal and engine.goal['id']==request.get('goal')):
                        epoch+=1;engine.stop(request['goal'])
                    # One-way cancellation, including after the caller timed out.
                    continue
                elif op in ('upload_chunk','upload_prepare','upload_execute'):
                    if (not upload or request.get('upload')!=upload.token or epoch!=upload.epoch
                            or engine.mode!='HOLD' or upload.expired(time.monotonic())):
                        raise ValueError('Trajectory upload canceled, expired or not in HOLD')
                    if op=='upload_chunk':
                        upload.append(request.get('offset'),request.get('chunk'),time.monotonic())
                    elif op=='upload_prepare':
                        payload=upload.finish_input()
                        request['epoch']=epoch
                        validating=rid
                        threading.Thread(target=validate,args=(request,payload),daemon=True).start()
                        del payload
                        continue
                    else:
                        if upload.goal!=rid or upload.path is None:raise ValueError('Trajectory upload not validated')
                        engine.start(rid,upload.path)
                        started_upload=(upload.token,rid);upload=None
                elif op=='arm':engine.arm(request['expected_positions']);epoch+=1
                elif op=='vr_start':engine.start_stream(rid);epoch+=1
                elif op=='vr_resume':
                    if validating:raise ValueError('正在验证规划轨迹')
                    engine.resume_stream(rid,request.get('previous_token'),request.get('reference_monotonic'));epoch+=1
                elif op=='vr_stop':engine.stop_stream('已关闭 VR，保持最后指令位置');epoch+=1
                elif op=='disable':epoch+=1;validating=None;engine.disable()
                elif op=='stop':
                    epoch+=1;validating=None;engine.stop(request.get('goal'))
                elif op=='reset':engine.reset();epoch+=1
                elif op=='quit':stopping.set()
                else:raise ValueError('Unsupported operation; zeroing and raw CAN writes are not exposed')
                emit('reply',id=rid,ok=True,mode=engine.mode,epoch=epoch)
            except queue.Empty:pass
            except Exception as exc:
                if upload and request.get('upload')==upload.token:
                    if upload.validating:validating=None
                    upload=None
                emit('reply',id=request.get('id'),ok=False,error=str(exc))
            try:
                req,path,error=validated.get_nowait()
                if validating!=req['id']:raise ValueError('Trajectory validation canceled')
                validating=None
                if req.get('epoch')!=epoch:raise ValueError('Trajectory validation canceled')
                if error:raise ValueError(error)
                if req['op']=='upload_prepare':
                    if not upload or upload.token!=req.get('upload') or upload.expired(time.monotonic()):
                        raise ValueError('Trajectory upload expired during validation')
                    upload.path=path;upload.validating=False;upload.last=time.monotonic()
                else:engine.start(req['id'],path)
                emit('reply',id=req['id'],ok=True,mode=engine.mode,epoch=epoch)
            except queue.Empty:pass
            except Exception as exc:
                if upload and req.get('upload')==upload.token:upload=None
                emit('reply',id=req['id'],ok=False,error=str(exc))
            time.sleep(.001)
    except Exception as exc:
        print(json.dumps(dict(type='fatal',error=str(exc)),ensure_ascii=False),flush=True)
    finally:
        if engine:engine.disable('Session closed')
        if recorder:recorder.close()
        if backend:backend.close()
        stopping.set()
        if lock:lock.close()


if __name__=='__main__':main()
