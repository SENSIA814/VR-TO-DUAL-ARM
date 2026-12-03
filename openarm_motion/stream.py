"""S600-local bounded reference filter for operator-held VR targets."""
import math


class Stream:
    def __init__(self,token,positions,config,now):
        self.token=token;self.config=config;self.q=dict(positions);self.v={n:0. for n in positions}
        self.target=dict(positions);self.active=set();self.updated=now;self.last=now;self.sequence=-1

    def update(self,message,now):
        if message.get('token')!=self.token:raise ValueError('VR session expired')
        seq=message.get('sequence');reference=message.get('reference_monotonic')
        if not isinstance(seq,int) or seq<=self.sequence:raise ValueError('VR frame out of order')
        if not isinstance(reference,(float,int)) or not math.isfinite(reference) or not 0<=now-reference<=.3:
            raise ValueError('VR target references stale S600 feedback')
        values=message.get('positions');active=message.get('active',[])
        if not isinstance(values,dict) or set(values)!=set(self.q):raise ValueError('VR requires complete 16-joint target')
        if not isinstance(active,list) or len(set(active))!=len(active) or not set(active)<=set(self.q):raise ValueError('Invalid VR active joints')
        selected=set(active)
        for group in [self.config['arm_names'][:7],self.config['arm_names'][7:]]:
            if selected.intersection(group) and not set(group)<=selected:raise ValueError('VR requires a complete arm')
        for n,value in values.items():
            if isinstance(value,bool) or not isinstance(value,(float,int)) or not math.isfinite(value):raise ValueError('Invalid VR target')
            if n in selected:
                lim=self.config['joints'][n]
                if not min(self.q[n],lim['nominal_lower'])-.002<=value<=max(self.q[n],lim['nominal_upper'])+.002:raise ValueError(n+': VR target outside allowed start envelope')
                if abs(value-self.q[n])>.21:raise ValueError(n+': VR target jump')
        for n in self.q:
            if n in selected:self.target[n]=values[n]
            else:self.target[n]=self.q[n];self.v[n]=0.
        self.active=selected;self.updated=now;self.sequence=seq

    def sample(self,now):
        dt=max(0.,min(.03,now-self.last));self.last=now;result={}
        for n,q in self.q.items():
            lim=self.config['joints'][n];old_v=self.v[n]
            vmax=lim['planning_velocity'];amax=lim['planning_acceleration']
            error=self.target[n]-q
            # The braking term and proportional term avoid constantly jumping
            # to incoming network targets. Output remains position-only MIT.
            desired_v=math.copysign(min(vmax,abs(error)/.08,math.sqrt(2*amax*abs(error))),error)
            v=max(old_v-amax*dt,min(old_v+amax*dt,desired_v))
            step=v*dt
            if error*step>=0 and abs(step)>abs(error):step=error;v=0.
            next_q=q+step
            low=min(q,lim['nominal_lower']) if q<lim['nominal_lower'] else lim['nominal_lower']
            high=max(q,lim['nominal_upper']) if q>lim['nominal_upper'] else lim['nominal_upper']
            next_q=max(low,min(high,next_q))
            self.q[n]=next_q;self.v[n]=v
            result[n]=(next_q,v,(v-old_v)/dt if dt else 0.)
        return result
