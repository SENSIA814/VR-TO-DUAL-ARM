"""S600 SocketCAN backend and separately selected, CAN-free simulator."""
import math
import time
from . import protocol
from .gripper import GRIPPERS
from openarm_console.agent import Bus, Motor, enumerate_buses, PROFILES


class CANBackend:
    def __init__(self,config):
        self.config=config;self.buses={};self.bindings={};self.last_reads=0.;self.reads=[]
        infos=enumerate_buses()
        for side,channel in [('left',1),('right',0)]:
            candidates=[b for b in infos if b['openarm'] and b['channel']==channel]
            if len(candidates)!=1:raise ValueError(f'Missing unique PEAK channel {channel}')
            b=Bus(candidates[0]);b.scan_round=2;self.buses[side]=b
            if not b.sock:raise ValueError(f'{side} / {b.info["name"]}: CAN 未就绪（UP={b.info["up"]}, 状态={b.info["state"]}）：{b.error or "无法打开 SocketCAN"}')
            for mid in range(1,9):
                n=f'openarm_{side}_{"joint"+str(mid) if mid<=7 else "finger_joint1"}'
                self.bindings[n]=(b,b.motors[mid])
                self.reads.extend((b,mid,rid) for rid in [7,21,22,23,8,10]*3)
        if self.buses['left'].info['usb_path']!=self.buses['right'].info['usb_path']:raise ValueError('Both channels must belong to the same PEAK USB adapter')

    def poll(self):
        now=time.monotonic()
        for b in self.buses.values():b.tick(now,scanning=False);b.drain()
        if self.reads and now-self.last_reads>.005:
            b,mid,rid=self.reads.pop(0);b.query(mid,rid);self.last_reads=now

    def state(self):
        now=time.monotonic();result={}
        for n,(b,m) in self.bindings.items():
            s=m.state or dict(position_rad=0.,velocity=0.,torque=0.,status=-1,mos_temp=0,rotor_temp=0)
            # Some DM8009 firmware does not reply to CTRL_MODE (RID 10).
            mode_ok=m.params.get(10,1 if m.id<=2 else None)==1
            stroke=GRIPPERS.get(n)
            result[n]=dict(q=stroke.model_position(s['position_rad']) if stroke else s['position_rad'],
              v=s['velocity']/stroke.ratio if stroke else s['velocity'],
              torque=s['torque']*stroke.ratio if stroke else s['torque'],status=s['status'],time=m.last,
              confirmed=m.confirmed and all(k in m.params for k in [21,22,23,8]) and m.params[8]==m.id and mode_ok,
              bus_ok=b.sock is not None and b.info['up'] and b.info['state']=='ERROR-ACTIVE' and not b.error,
              feedback_sequence=m.responses,bus=b.info['name'],motor_id=m.id,limits=list(m.limits),
              external=now-b.external_control<2,mos_temp=s['mos_temp'],rotor_temp=s['rotor_temp'])
        return result

    def enable(self,n):
        b,m=self.bindings[n];b.send(protocol.command(m.id,True,b.info['fd']))

    def disable(self,n):
        b,m=self.bindings[n];b.send(protocol.command(m.id,False,b.info['fd']))

    def command(self,n,q,v,gain,torque_ff=0.,*,kp_scale=1.):
        b,m=self.bindings[n];g=self.config['joints'][n]
        stroke=GRIPPERS.get(n)
        if stroke:
            if torque_ff!=0.:raise ValueError('Gripper gravity feedforward must be zero')
            q=stroke.motor_position(stroke.limit_open(q))
            v*=stroke.ratio
            # MIT truncates position toward negative angles. On the left keep
            # the lowest transmitted code on the inside of the working limit.
            if stroke.motor_open < stroke.motor_closed:
                q=max(q,stroke.motor_position(stroke.working_open)+2*m.limits[0]/65535)
        packet=protocol.mit(m.id,q,v,g['kp']*gain*kp_scale,g['kd']*gain,m.limits,b.info['fd'],torque_ff=torque_ff)
        started=time.monotonic();b.send(packet)
        return dict(payload=packet[8:16].hex(),sent=time.monotonic(),send_us=(time.monotonic()-started)*1e6)

    def metrics(self):
        return {b.info['name']:dict(tx=b.tx,rx=b.rx,error_frames=b.error_frames) for b in self.buses.values()}

    def snapshot(self):return dict(type='snapshot',buses=[b.snapshot(time.monotonic()) for b in self.buses.values()])

    def close(self):
        for b in self.buses.values():
            if b.sock:b.sock.close()


class SimBackend:
    def __init__(self,config):
        self.config=config;self.motors={};self.commands={};self.frames=[]
        start=config.get('sim_initial_positions',{})
        for n in config['joints']:
            self.motors[n]=dict(q=start.get(n,0.),v=0.,torque=0.,status=0,time=time.monotonic(),confirmed=True,bus_ok=True,external=False,mos_temp=25,rotor_temp=25)
        self.last=time.monotonic()

    def poll(self):
        now=time.monotonic();dt=now-self.last;self.last=now
        for n,m in self.motors.items():
            old=m['q'];target=self.commands.get(n,(old,0))[0]
            speed=self.config['joints'][n]['velocity']*1.1
            if m['status']==1:m['q']+=max(-dt*speed,min(dt*speed,target-old))
            m['v']=(m['q']-old)/dt if dt>0 else 0.;m['time']=now

    def state(self):return {n:dict(m) for n,m in self.motors.items()}
    def enable(self,n):self.motors[n]['status']=1;self.frames.append(('enable',n))
    def disable(self,n):self.motors[n]['status']=0;self.frames.append(('disable',n))
    def command(self,n,q,v,gain,torque_ff=0.,*,kp_scale=1.):
        self.commands[n]=(q if kp_scale else self.motors[n]['q'],v)
        self.frames.append(('command',n,q,v,gain))
        self.frames=self.frames[-200:]
    def close(self):pass

    def snapshot(self):
        buses=[]
        for side,channel in [('left',1),('right',0)]:
            motors=[]
            for i in range(1,9):
                name=f'openarm_{side}_{"joint"+str(i) if i<=7 else "finger_joint1"}'
                s=self.motors[name];model,v,t=PROFILES[i]
                stroke=GRIPPERS.get(name)
                motors.append(dict(id=i,recv_id=i+16,fresh=True,confirmed=True,age_ms=0,
                    position_rad=stroke.motor_position(s['q']) if stroke else s['q'],
                    velocity=s['v']*stroke.ratio if stroke else s['v'],
                    torque=s['torque']/stroke.ratio if stroke else s['torque'],
                    status=s['status'],enabled=s['status']==1,mos_temp=25,rotor_temp=25,limits=[12.5,v,t],params={}))
            buses.append(dict(name=f'sim_can{channel}',openarm=True,channel=channel,usb_path='SIMULATION',up=True,state='ERROR-ACTIVE',motors=motors))
        return dict(type='snapshot',buses=buses)
