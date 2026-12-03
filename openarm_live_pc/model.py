"""One V2 URDF for Pinocchio, TF, RViz and the MoveIt planning scene."""
from pathlib import Path
import copy
import itertools
import json
import math
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin
from openarm_motion.gripper import GRIPPERS

SIDES = ('left', 'right')
JOINT_NAMES = [f'openarm_{side}_{"joint"+str(i) if i<=7 else "finger_joint1"}'
               for side in SIDES for i in range(1,9)]


def build_description():
    import xacro
    from ament_index_python.packages import get_package_share_directory
    description = Path(get_package_share_directory('openarm_description'))
    path = description/'assets/robot/openarm_v2.0/urdf/openarm_v20.urdf.xacro'
    xml = xacro.process_file(str(path), mappings={
        'robot_preset':'default_bimanual', 'use_fake_hardware':'true'}).toxml()
    root = ET.fromstring(xml)
    # This inspection has no ros2_control process or hardware plugin.
    for node in root.findall('ros2_control'):
        root.remove(node)
    return ET.tostring(root, encoding='unicode')


def build_semantics(urdf):
    from ament_index_python.packages import get_package_share_directory
    path = Path(get_package_share_directory('openarm_bimanual_moveit_config'))/'config/openarm_v2.0/openarm_bimanual.srdf'
    srdf = ET.fromstring(path.read_text())
    root = ET.fromstring(urdf)
    parents = {n.attrib['name']:n.attrib['name'] for n in root.findall('link')}
    def representative(name):
        while name!=parents[name]:name=parents[name]
        return name
    for j in root.findall('joint'):
        if j.attrib['type']=='fixed':
            a,b=j.find('parent').attrib['link'],j.find('child').attrib['link']
            parents[representative(b)]=representative(a)
    links=[n.attrib['name'] for n in root.findall('link') if n.find('collision') is not None]
    existing={tuple(sorted((n.attrib['link1'],n.attrib['link2']))) for n in srdf.findall('disable_collisions')}
    added=[]
    for a,b in itertools.combinations(links,2):
        if representative(a)==representative(b) and tuple(sorted((a,b))) not in existing:
            ET.SubElement(srdf,'disable_collisions',link1=a,link2=b,reason='Fixed')
            added.append([a,b])
    return ET.tostring(srdf,encoding='unicode'),added


class PinocchioModel:
    def __init__(self,urdf):
        self.urdf=urdf
        self.root=ET.fromstring(urdf)
        self.links=[n.attrib['name'] for n in self.root.findall('link')]
        self.edges=[(j.find('parent').attrib['link'],j.find('child').attrib['link'])
                    for j in self.root.findall('joint')]
        self.mimics={}
        self.bounds={}
        for joint in self.root.findall('joint'):
            name=joint.attrib['name']
            mimic=joint.find('mimic')
            if mimic is not None:
                self.mimics[name]=(mimic.attrib['joint'],float(mimic.get('multiplier','1')),float(mimic.get('offset','0')))
            limit=joint.find('limit')
            if limit is not None and 'lower' in limit.attrib:
                self.bounds[name]=(float(limit.get('lower')),float(limit.get('upper')))
        # Keep mimic expansion explicit and version-independent. Geometry and
        # joint axes remain identical to the original MoveIt/RViz URDF.
        xml=copy.deepcopy(self.root)
        for j in xml.findall('joint'):
            for m in j.findall('mimic'):j.remove(m)
        self.model=pin.buildModelFromXML(ET.tostring(xml,encoding='unicode'))
        self.data=self.model.createData()
        self.indices={}
        for name in list(JOINT_NAMES)+list(self.mimics):
            if not self.model.existJointName(name):raise ValueError(f'Missing V2 joint {name}')
            joint=self.model.joints[self.model.getJointId(name)]
            if joint.nq!=1:raise ValueError(f'Expected one-DOF joint: {name}')
            self.indices[name]=joint.idx_q
        self.frame_ids={}
        for name in self.links:
            fid=self.model.getFrameId(name,pin.FrameType.BODY)
            if fid>=self.model.nframes:raise ValueError(f'Missing Pinocchio link frame {name}')
            self.frame_ids[name]=fid

    def fk(self,positions):
        if set(positions)!=set(JOINT_NAMES):raise ValueError('A complete 16-motor state is required')
        if not all(math.isfinite(v) for v in positions.values()):raise ValueError('Non-finite motor angle')
        values=dict(positions)
        for name,(source,multiplier,offset) in self.mimics.items():
            values[name]=values[source]*multiplier+offset
        q=pin.neutral(self.model)
        for name,value in values.items():q[self.indices[name]]=value
        pin.forwardKinematics(self.model,self.data,q)
        pin.updateFramePlacements(self.model,self.data)
        return {name:self.data.oMf[fid].copy() for name,fid in self.frame_ids.items()}

    def limit_violations(self,positions):
        return [name for name,value in positions.items() if name in self.bounds
                and not self.bounds[name][0]-.002<=value<=self.bounds[name][1]+.002]


def map_feedback(snapshot):
    """Model coordinates and a separate, unmodified motor telemetry table."""
    positions,velocities,efforts,raw={},{},{},{}
    selected=[]
    for side,channel in [('left',1),('right',0)]:
        candidates=[b for b in snapshot['buses'] if b.get('openarm') and b.get('channel')==channel]
        if len(candidates)!=1:raise ValueError(f'{side}: 未找到唯一的 PEAK 通道 {channel}')
        bus=candidates[0]
        selected.append(bus)
        if not bus['up'] or bus['state']!='ERROR-ACTIVE':raise ValueError(f"{bus['name']}: 总线未就绪")
        motors={m['id']:m for m in bus['motors']}
        for i in range(1,9):
            m=motors.get(i)
            if (not m or not m['fresh'] or not m['confirmed'] or m.get('age_ms') is None
                    or m['age_ms']>350):
                raise ValueError(f"{bus['name']} / ID {i}: 反馈缺失或过期")
            name=f'openarm_{side}_{"joint"+str(i) if i<=7 else "finger_joint1"}'
            for field in ['position_rad','velocity','torque']:
                if m[field] is None or not math.isfinite(m[field]):raise ValueError(f'{name}: 非法反馈')
            stroke=GRIPPERS.get(name)
            positions[name]=stroke.model_position(m['position_rad']) if stroke else m['position_rad']
            velocities[name]=m['velocity']/stroke.ratio if stroke else m['velocity']
            efforts[name]=m['torque']*stroke.ratio if stroke else m['torque']
            raw[name]=dict(bus=bus['name'],**m)
    if selected[0].get('usb_path')!=selected[1].get('usb_path'):
        raise ValueError('左右通道来自不同的 PEAK 设备，需确认接线')
    return positions,velocities,efforts,raw


if __name__=='__main__':
    folder=Path(__file__).with_name('log');folder.mkdir(exist_ok=True)
    urdf=build_description()
    srdf,excluded=build_semantics(urdf)
    engine=PinocchioModel(urdf)
    engine.fk({n:0. for n in JOINT_NAMES})
    (folder/'openarm_v2_live.urdf').write_text(urdf)
    (folder/'openarm_v2_live.srdf').write_text(srdf)
    print(json.dumps(dict(pinocchio=pin.__version__,nq=engine.model.nq,
                         links=len(engine.links),fixed_collision_exclusions=excluded),ensure_ascii=False))
