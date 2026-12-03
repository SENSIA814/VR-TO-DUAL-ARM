"""Per-arm speed hysteresis from the archived OpenArmHW::write teaching mode."""
import math


class HandGuiding:
    def __init__(self, config):
        profile = config['hand_guiding']
        self.release_speed = profile['drag_velocity']
        self.hold_speed = profile['hold_velocity']
        self.hold_kp = profile['hold_kp_scale']
        if not 0 < self.hold_speed < self.release_speed or not math.isfinite(self.release_speed):
            raise ValueError('Invalid hand-guiding velocity thresholds')
        if not math.isfinite(self.hold_kp) or self.hold_kp <= 0:
            raise ValueError('Invalid hand-guiding hold stiffness')
        self.joints = {side: [f'openarm_{side}_joint{i}' for i in range(1, 8)]
                       for side in ('left', 'right')}
        self.reset()

    def reset(self):
        self.phase = dict(left='HOLD', right='HOLD')

    def update(self, state, hold_positions, allow_drag):
        scales, speeds = {}, {}
        for side, joints in self.joints.items():
            speed = max(abs(state[n]['v']) for n in joints)
            speeds[side] = speed
            if allow_drag:
                if speed > self.release_speed:
                    self.phase[side] = 'DRAG'
                elif speed < self.hold_speed:
                    self.phase[side] = 'HOLD'
            dragging = self.phase[side] == 'DRAG'
            for n in joints:
                if dragging:
                    hold_positions[n] = state[n]['q']
                scales[n] = 0. if dragging else self.hold_kp
        return scales, speeds
