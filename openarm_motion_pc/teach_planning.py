"""MoveIt joint goals for keypoints captured during hand guiding."""
from math import degrees, isfinite
from xml.etree import ElementTree as ET

from openarm_live_pc.model import JOINT_NAMES
from openarm_motion.planning_limits import PLANNING_LIMITS


ARM_JOINT_NAMES = tuple(n for n in JOINT_NAMES if 'finger' not in n)


def plannable_points(points):
    """Check the 14 commanded joints. Recorded grippers do not move on replay."""
    accepted, rejected = {}, {}
    for number, point in sorted(points.items()):
        errors = []
        for name in ARM_JOINT_NAMES:
            q = point['positions'].get(name)
            lower, upper = PLANNING_LIMITS[name]
            if type(q) not in (int, float) or not isfinite(q):
                errors.append(f'{name} 缺少有效角度')
            elif not lower <= q <= upper:
                joint = ('左' if '_left_' in name else '右') + ' J' + name[-1]
                errors.append(f'{joint} 实测 {degrees(q):+.4f}°，可规划范围 {degrees(lower):g}～{degrees(upper):g}°')
        if errors:
            rejected[number] = '，'.join(errors)
        else:
            accepted[number] = point
    return accepted, rejected


def add_keypoint_states(semantics, points):
    accepted, rejected = plannable_points(points)
    for number, point in accepted.items():
        state = ET.SubElement(semantics, 'group_state', group='both_arms', name=f'keypoint_{number}')
        for name in ARM_JOINT_NAMES:
            ET.SubElement(state, 'joint', name=name, value=str(point['positions'][name]))
    return rejected
