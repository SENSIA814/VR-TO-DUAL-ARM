"""OpenArm 2.0 motor and URDF coordinates for the measured pair of grippers."""
from dataclasses import dataclass
from math import radians


@dataclass(frozen=True)
class GripperStroke:
    motor_closed: float
    motor_open: float
    model_open: float

    @property
    def ratio(self):
        """Motor radians per model radian. Model zero is physically closed."""
        return (self.motor_open - self.motor_closed) / self.model_open

    @property
    def working_open(self):
        return 0.95 * self.model_open

    def model_position(self, motor):
        return (motor - self.motor_closed) / self.ratio

    def motor_position(self, model):
        return self.motor_closed + self.ratio * model

    def limit_open(self, model):
        return min(model, self.working_open) if self.model_open > 0 else max(model, self.working_open)


# Median encoder readings at the hand-operated endpoints on 2026-12-02.
GRIPPERS = {
    'openarm_left_finger_joint1': GripperStroke(radians(0.185784), radians(-85.646415), 0.7854),
    'openarm_right_finger_joint1': GripperStroke(radians(1.234917), radians(81.712166), -0.7854),
}
