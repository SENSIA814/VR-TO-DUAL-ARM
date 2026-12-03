"""Operator re-clutch of a timed-out, still-enabled VR session."""
import uuid


class ClutchRecovery:
    def __init__(self):
        self.token = None
        self.requested = None
        self.request_time = None
        self.neutral_seen = False
        self.last_input = None

    def pending(self, robot):
        return bool(self.token and robot.get('mode') == 'HOLD'
                    and robot.get('vr_resume_token') == self.token)

    def gesture(self, hands, stamp):
        if self.last_input is not None and stamp - self.last_input > .2:
            self.neutral_seen = False
        self.last_input = stamp
        if set(hands) != {'left', 'right'} or any(h['trigger'] > .05 for h in hands.values()):
            self.neutral_seen = False
        elif not any(h['grip'] for h in hands.values()):
            self.neutral_seen = True
        elif self.neutral_seen:
            self.neutral_seen = False
            if self.request_time is not None and stamp - self.request_time < 1.:
                return None
            self.requested = uuid.uuid4().hex
            self.request_time = stamp
            return dict(monotonic=stamp, resume_from=self.token, new_token=self.requested)
        return None
