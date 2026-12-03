"""Joint position ranges for user-planned trajectories, in model coordinates."""
from math import radians
from sys import float_info


# Left and right inclusive limits, in degrees. Finger 1 drives the mimic finger.
_JOINT_LIMITS_DEG = {
    'joint1': ((-160, 60), (-60, 160)),
    'joint2': ((-170, 10), (-10, 170)),
    'joint3': ((-90, 90), (-90, 90)),
    'joint4': ((0, 120), (0, 120)),
    'joint5': ((-90, 90), (-90, 90)),
    'joint6': ((-45, 45), (-45, 45)),
    'joint7': ((-90, 90), (-90, 90)),
    'finger_joint1': ((0, 42.75), (-42.75, 0)),
}
PLANNING_LIMITS = {
    f'openarm_{side}_{joint}': (radians(lo), radians(hi))
    for joint, bounds in _JOINT_LIMITS_DEG.items()
    for side, (lo, hi) in zip(('left', 'right'), bounds)
}
# Roundoff when reconstructing a quintic at the endpoint, in radians.
POSITION_EPSILON = 1e-9
# Humble's FixStartStateBounds takes a finite margin. Allow any finite
# measured start and let the adapter prepend it to the bounded OMPL path.
START_STATE_MAX_BOUNDS_ERROR = float_info.max


def session_position_limits(config):
    """Use the bounds shared by this session's motion model and board executor."""
    joints = config.get('joints', {})
    bounds = {}
    for name, (lower, upper) in PLANNING_LIMITS.items():
        joint = joints.get(name, {})
        bounds[name] = (joint.get('nominal_lower', lower), joint.get('nominal_upper', upper))
    return bounds


def apply_planning_limits(robot):
    for name, (lo, hi) in PLANNING_LIMITS.items():
        limit = robot.find(f"joint[@name='{name}']/limit")
        if limit is None:
            raise ValueError(f'Missing planning joint limit: {name}')
        limit.set('lower', str(lo))
        limit.set('upper', str(hi))

    for joint in robot.findall('joint[mimic]'):
        mimic = joint.find('mimic')
        source = mimic.get('joint')
        if source in PLANNING_LIMITS:
            scale = float(mimic.get('multiplier', '1'))
            offset = float(mimic.get('offset', '0'))
            ends = [q * scale + offset for q in PLANNING_LIMITS[source]]
            limit = joint.find('limit')
            limit.set('lower', str(min(ends)))
            limit.set('upper', str(max(ends)))
