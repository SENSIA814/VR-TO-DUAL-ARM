"""Partial feedback for diagnosis; never substitutes for control preflight."""
import math


def motor_table(snapshot,connected):
    rows={}
    for side,channel in [('left',1),('right',0)]:
        candidates=[b for b in (snapshot or {}).get('buses',[]) if b.get('openarm') and b.get('channel')==channel]
        bus=candidates[0] if len(candidates)==1 else {}
        motors={m['id']:m for m in bus.get('motors',[])}
        for mid in range(1,9):
            name=f'openarm_{side}_{"joint"+str(mid) if mid<=7 else "finger_joint1"}'
            motor=dict(motors.get(mid,{}));q=motor.get('position_rad');age=motor.get('age_ms')
            available=bool(connected and bus.get('up') and bus.get('state')=='ERROR-ACTIVE'
                and motor.get('fresh') and motor.get('confirmed') and age is not None and age<=350
                and isinstance(q,(int,float)) and math.isfinite(q))
            if not connected:label='连接中断'
            elif q is None:label='无反馈'
            elif not motor.get('fresh') or age is None or age>350:label='反馈过期'
            elif not motor.get('confirmed'):label='待确认身份'
            elif not available:label='总线异常'
            else:label={0:'未使能',1:'已使能'}.get(motor.get('status'),'故障 '+str(motor.get('status')))
            rows[name]=dict(motor,bus=bus.get('name','—'),id=mid,available=available,display_status=label)
    return rows
