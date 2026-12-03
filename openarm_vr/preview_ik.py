"""Continuous, bounded Cartesian IK for the PC's VR tracking loop."""
from dataclasses import dataclass

import numpy as np
import pinocchio as pin
from scipy.linalg import solve


@dataclass
class _Arm:
    names: tuple
    frame: int
    q_indices: np.ndarray
    v_indices: np.ndarray
    lower: np.ndarray
    upper: np.ndarray


# Scale angular residuals into metres before balancing translation and rotation.
_ORIENTATION_WEIGHT = 0.15
_DAMPING = 0.008
_MAX_JOINT_UPDATE = 0.18  # rad per IK update; the live controller also bounds its output.


class PreviewIK:
    def __init__(self, model, config):
        self.model = model.model
        self.data = self.model.createData()
        self.arms = {}
        for side in ('left', 'right'):
            names = tuple(f'openarm_{side}_joint{i}' for i in range(1, 8))
            joints = [self.model.joints[self.model.getJointId(n)] for n in names]
            limits = config['joints']
            self.arms[side] = _Arm(
                names, model.frame_ids[f'openarm_{side}_ee_base_link'],
                np.array([j.idx_q for j in joints]), np.array([j.idx_v for j in joints]),
                np.array([max(model.bounds[n][0], limits[n]['nominal_lower']) for n in names]),
                np.array([min(model.bounds[n][1], limits[n]['nominal_upper']) for n in names]),
            )

    def _residual(self, q, frame, goal):
        pin.forwardKinematics(self.model, self.data, q)
        tip = pin.updateFramePlacement(self.model, self.data, frame)
        rotation_error = goal.rotation @ tip.rotation.T
        error = np.concatenate((goal.translation - tip.translation,
                                _ORIENTATION_WEIGHT * pin.log3(rotation_error)))
        return error, rotation_error

    def solve(self, side, pose, base):
        """Return the best nearby pose for this update, starting from accepted joints."""
        arm = self.arms[side]
        q = pin.neutral(self.model)
        # Both chains start at a fixed base. Fingers are downstream of the tip.
        angles = np.array([base[n] for n in arm.names], dtype=float)
        lower = np.maximum(arm.lower, angles - _MAX_JOINT_UPDATE)
        upper = np.minimum(arm.upper, angles + _MAX_JOINT_UPDATE)
        if not np.all(np.isfinite(angles)) or np.any(lower > upper):
            raise ValueError('随动逆解起始关节超出可用范围')
        angles = np.clip(angles, lower, upper)
        q[arm.q_indices] = angles
        error, rotation_error = self._residual(q, arm.frame, pose)
        for _ in range(6):
            cost = error @ error
            if cost < 1e-10:
                break
            jacobian = pin.computeFrameJacobian(
                self.model, self.data, q, arm.frame, pin.LOCAL_WORLD_ALIGNED
            )[:, arm.v_indices]
            jacobian[3:] = _ORIENTATION_WEIGHT * pin.Jlog3(rotation_error) @ jacobian[3:]
            # Fix saturated joints that would move farther out. Remaining joints
            # can still contribute to a reachable component of the hand motion.
            free = np.ones(len(angles), dtype=bool)
            step = np.zeros_like(angles)
            for _ in range(len(angles)):
                columns = jacobian[:, free]
                normal = columns.T @ columns
                normal.flat[::len(normal) + 1] += _DAMPING ** 2
                step[free] = solve(normal, columns.T @ error, assume_a='pos', check_finite=False)
                blocked = ((angles <= lower + 1e-8) & (step < 0)) | ((angles >= upper - 1e-8) & (step > 0))
                if not np.any(blocked):
                    break
                step[blocked] = 0
                free[blocked] = False
                if not np.any(free):
                    break
            # Backtracking ensures an unreachable goal never commits a worse
            # weighted pose or triggers a random jump to another IK branch.
            for scale in (1.0, 0.5, 0.25, 0.125):
                trial = np.clip(angles + scale * step, lower, upper)
                q[arm.q_indices] = trial
                next_error, next_rotation = self._residual(q, arm.frame, pose)
                if next_error @ next_error < cost - 1e-13:
                    angles, error, rotation_error = trial, next_error, next_rotation
                    break
            else:
                break
        return dict(zip(arm.names, angles.tolist()))
