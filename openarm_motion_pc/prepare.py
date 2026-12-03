"""Generate one model/limits configuration and a stdlib S600 zipapp."""
import io
import json
import math
import sys
from pathlib import Path
import xml.etree.ElementTree as ET
import zipfile
import yaml
from openarm_live_pc.model import build_description,build_semantics,JOINT_NAMES
from openarm_motion.gripper import GRIPPERS
from openarm_motion.planning_limits import PLANNING_LIMITS, apply_planning_limits
from openarm_motion_pc.teach_planning import add_keypoint_states

ROOT=Path(__file__).resolve().parent
WORK=ROOT.parent


def prepare(gravity_scale=0., *, hand_guiding=False, vr_session=False, log_dir=None, taught_points=None):
    if not math.isfinite(gravity_scale) or not 0. <= gravity_scale <= 1.:
        raise ValueError('重力倍率必须是 0 到 1 之间的有限数')
    log=ROOT/'log' if log_dir is None else Path(log_dir)
    log.mkdir(parents=True,exist_ok=True)
    source_urdf=build_description();srdf,_=build_semantics(source_urdf)
    (log/'source_robot.urdf').write_text(source_urdf)
    xml=ET.fromstring(source_urdf);margin=math.radians(5.)
    relaxed_lower={'openarm_left_joint4','openarm_right_joint4','openarm_left_finger_joint1'}
    relaxed_upper={'openarm_right_finger_joint1'}
    config=dict(version=12,executor_revision='position-v12',command_interface='position',gravity_scale=gravity_scale,vr_session=vr_session,
                completion_policy='command_timeline',accuracy_warning_rad=.04,control_hz=100,
                arm_names=[n for n in JOINT_NAMES if '_joint' in n and 'finger' not in n],
                gripper_names=[n for n in JOINT_NAMES if 'finger' in n],joints={})
    gains=yaml.safe_load((WORK/'openarm_live_pc/src/openarm_description/assets/robot/openarm_v2.0/config/arm/control/control_gains.yaml').read_text())
    # Normal PD mode of the archived VR/UMI hardware configuration.
    profile = yaml.safe_load(Path(__file__).with_name('gravity_profile.yaml').read_text())
    if hand_guiding:
        drag = profile['hand_guiding']
        config.update(command_interface='hand_guiding', executor_revision='hand-guiding-v2',
                      gravity_scale=drag['gravity_scale'], hand_guiding=drag)
    config['gravity_joints'] = {}
    for name in config['arm_names']:
        index = int(name[-1])-1
        side = profile['left' if '_left_' in name else 'right']
        config['gravity_joints'][name] = dict(direction=side['directions'][index],
            offset_nm=side['offsets_nm'][index],limit_nm=profile['limits_nm'][index])
    if hand_guiding:
        for name, offset in drag['offsets_nm'].items():
            config['gravity_joints'][name]['offset_nm'] = offset
    for n in JOINT_NAMES:
        j=xml.find(f"joint[@name='{n}']");lim=j.find('limit');gripper='finger' in n
        g=dict(kp=5.,kd=.1) if gripper else gains['joint'+n[-1]]
        source_lower,source_upper=float(lim.get('lower')),float(lim.get('upper'))
        lower=source_lower-margin if n in relaxed_lower else source_lower
        upper=source_upper+margin if n in relaxed_upper else source_upper
        nominal_lower,nominal_upper=PLANNING_LIMITS[n]
        stroke=GRIPPERS.get(n)
        ratio=abs(stroke.ratio) if stroke else 1.
        if stroke:
            if (source_lower,source_upper)!=tuple(sorted((0.,stroke.model_open))):
                raise ValueError(f'{n}: gripper calibration does not match URDF travel')
        config['joints'][n]=dict(lower=lower,upper=upper,nominal_lower=nominal_lower,nominal_upper=nominal_upper,
                                velocity=.5/ratio if gripper else 1.,acceleration=1.4/ratio if gripper else 2.,
                                planning_velocity=.4/ratio if gripper else .8,planning_acceleration=.8/ratio if gripper else 1.2,**g)
        if stroke:
            config['joints'][n].update(motor_closed=stroke.motor_closed,motor_open=stroke.motor_open,
                motor_working_open=stroke.motor_position(stroke.working_open),motor_per_model_rad=stroke.ratio)
    apply_planning_limits(xml)
    urdf=ET.tostring(xml,encoding='unicode');(log/'robot.urdf').write_text(urdf)
    # The panel and MoveIt presets share the same commanded stroke.
    semantics = ET.fromstring(srdf)
    if taught_points:
        for number, reason in add_keypoint_states(semantics, taught_points).items():
            print(f'示教点 {number} 无法作为 RViz 目标：{reason}', file=sys.stderr)
    if vr_session:
        preset = semantics.find("group_state[@group='both_arms'][@name='hands_up']")
        config['sim_initial_positions'] = {j.attrib['name']: float(j.attrib['value'])
                                           for j in preset.findall('joint')}
    for name in config['gripper_names']:
        group = name.removeprefix('openarm_').split('_')[0] + '_gripper'
        # Include the following finger in MoveIt's group visualization. Its
        # URDF mimic joint adds no independently commanded degree of freedom.
        members = semantics.find(f"group[@name='{group}']")
        for finger in xml.findall("joint[mimic]"):
            if finger.find('mimic').get('joint') == name and members.find(f"joint[@name='{finger.get('name')}']") is None:
                ET.SubElement(members, 'joint', name=finger.get('name'))
        joint = config['joints'][name]
        closed, opened = sorted((joint['nominal_lower'], joint['nominal_upper']), key=abs)
        for label, angle in [('closed', closed), ('open', opened)]:
            preset = ET.SubElement(semantics, 'group_state', name=label, group=group)
            ET.SubElement(preset, 'joint', name=name, value=str(angle))
    srdf = ET.tostring(semantics, encoding='unicode')
    (log/'robot.srdf').write_text(srdf)
    data=json.dumps(config,ensure_ascii=False,indent=2)
    (log/'settings.json').write_text(data)
    with zipfile.ZipFile(log/'motion.pyz','w',zipfile.ZIP_DEFLATED) as z:
        z.writestr('__main__.py','from openarm_motion.remote_agent import main\nmain()\n')
        z.writestr('settings.json',data)
        z.writestr('gravity.urdf',source_urdf)
        for path in (WORK/'openarm_motion').glob('*.py'):z.write(path,'openarm_motion/'+path.name)
        for name in ['LICENSE','NOTICE']:z.write(WORK/'openarm_motion'/name,'openarm_motion/'+name)
        z.writestr('openarm_console/__init__.py','')
        z.write(WORK/'openarm_console/agent.py','openarm_console/agent.py')
        z.writestr('openarm_s600/__init__.py','')
        z.write(WORK/'openarm_s600/configure_can.py','openarm_s600/configure_can.py')
    return urdf,srdf,config


if __name__=='__main__':prepare()
