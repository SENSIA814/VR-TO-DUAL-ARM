"""Pinocchio gravity feedforward for the two seven-joint position controllers."""
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def board_runtime():
    """Relaunch once with the ARM64 libraries visible to the dynamic loader."""
    if os.environ.get('OPENARM_PIN_RUNTIME') == '1':
        return
    prefix = Path.home()/'.local/share/openarm_motion/pin-jazzy-4.1'
    paths = (prefix/'opt/ros/jazzy', Path('/opt/ros/jazzy'))
    version = f'python{sys.version_info.major}.{sys.version_info.minor}'
    libs = [prefix/'usr/lib/aarch64-linux-gnu']
    modules = []
    for root in paths:
        libs.extend((root/'lib', root/'lib/aarch64-linux-gnu'))
        modules.extend((root/'lib'/version/'site-packages', root/'local/lib'/version/'dist-packages'))
    env = dict(os.environ, OPENARM_PIN_RUNTIME='1', OPENBLAS_NUM_THREADS='1', PYTHONNOUSERSITE='1')
    for key, items in [('LD_LIBRARY_PATH', libs), ('PYTHONPATH', modules)]:
        env[key] = os.pathsep.join([str(p) for p in items if p.is_dir()] + list(filter(None, [env.get(key)])))
    os.execve(sys.executable, [sys.executable, '-u', *sys.argv], env)


class GravityFeedforward:
    def __init__(self, urdf, config):
        import pinocchio as pin
        self.pin = pin
        self.scale = config['gravity_scale']
        maximum = 1.1 if config.get('command_interface') == 'hand_guiding' else 1.
        if not 0 < self.scale <= maximum:
            raise ValueError(f'Gravity scale must be in (0, {maximum}]')
        self.arms = config['arm_names']
        self.settings = config['gravity_joints']
        root = ET.fromstring(urdf)
        self.mimics = []
        # Match the PC model: explicitly expand both coupled fingers.
        for joint in root.findall('joint'):
            mimic = joint.find('mimic')
            if mimic is not None:
                self.mimics.append((joint.get('name'), mimic.get('joint'),
                                    float(mimic.get('multiplier', '1')), float(mimic.get('offset', '0'))))
                joint.remove(mimic)
        self.model = pin.buildModelFromXML(ET.tostring(root, encoding='unicode'))
        self.data = self.model.createData()
        self.q = pin.neutral(self.model)
        self.inputs = {}
        self.outputs = {}
        for name in list(config['joints']) + [item[0] for item in self.mimics]:
            if not self.model.existJointName(name):
                raise ValueError(f'Missing gravity joint: {name}')
            joint = self.model.joints[self.model.getJointId(name)]
            if joint.nq != 1 or joint.nv != 1:
                raise ValueError(f'Expected a rotary joint: {name}')
            self.inputs[name] = joint.idx_q
            if name in self.arms:
                self.outputs[name] = joint.idx_v
        if len(self.outputs) != 14 or len(self.inputs) != self.model.nq:
            raise ValueError('Incomplete dual-arm gravity model')
        for name in self.arms:
            tuning = self.settings[name]
            if (tuning['direction'] not in (-1, 1) or not math.isfinite(tuning['offset_nm'])
                    or not math.isfinite(tuning['limit_nm']) or tuning['limit_nm'] <= 0):
                raise ValueError(f'Invalid gravity settings for {name}')
        self.motors = list(config['joints'])

    def evaluate(self, state, ramp):
        for name in self.motors:
            self.q[self.inputs[name]] = state[name]['q']
        for name, source, multiplier, offset in self.mimics:
            self.q[self.inputs[name]] = multiplier*self.q[self.inputs[source]] + offset
        gravity = self.pin.computeGeneralizedGravity(self.model, self.data, self.q)
        model_nm, command_nm = {}, {}
        for name, index in self.outputs.items():
            value = float(gravity[index])
            if not math.isfinite(value):
                raise ValueError(f'Nonfinite gravity torque: {name}')
            tuning = self.settings[name]
            target = tuning['direction'] * self.scale * value + tuning['offset_nm']
            limit = tuning['limit_nm']
            if 'limits' in state[name]:
                motor_limit = state[name]['limits'][2]
                if not math.isfinite(motor_limit) or motor_limit <= 0:
                    raise ValueError(f'Invalid motor torque range: {name}')
                limit = min(limit, motor_limit)
            model_nm[name] = value
            command_nm[name] = ramp * max(-limit, min(limit, target))
        return model_nm, command_nm
