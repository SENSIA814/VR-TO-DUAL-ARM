"""Independent URDF-transform oracle and direct CAN-to-joint mapping tests."""
import copy
import math
import unittest
import numpy as np

from openarm_live_pc.model import PinocchioModel,JOINT_NAMES,build_description,map_feedback
from test_openarm_console import FakeAgent,FakeBus
import tempfile


def rotation(axis,angle):
    a=np.asarray(axis,dtype=float);a/=np.linalg.norm(a)
    x,y,z=a
    cross=np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
    return np.eye(3)+math.sin(angle)*cross+(1-math.cos(angle))*(cross@cross)


def reference_fk(root,positions):
    values=dict(positions)
    for j in root.findall('joint'):
        m=j.find('mimic')
        if m is not None:values[j.get('name')]=values[m.get('joint')]*float(m.get('multiplier','1'))+float(m.get('offset','0'))
    transforms={'world':np.eye(4)}
    pending=list(root.findall('joint'))
    while pending:
        progressed=False
        for j in pending[:]:
            parent,child=j.find('parent').get('link'),j.find('child').get('link')
            if parent not in transforms:continue
            t=np.eye(4);o=j.find('origin')
            if o is not None:
                t[:3,3]=[float(x) for x in o.get('xyz','0 0 0').split()]
                r,p,y=[float(x) for x in o.get('rpy','0 0 0').split()]
                t[:3,:3]=rotation([0,0,1],y)@rotation([0,1,0],p)@rotation([1,0,0],r)
            motion=np.eye(4)
            if j.get('type')!='fixed':
                axis=[float(x) for x in j.find('axis').get('xyz').split()]
                q=values[j.get('name')]
                if j.get('type')=='revolute':motion[:3,:3]=rotation(axis,q)
                elif j.get('type')=='prismatic':motion[:3,3]=np.asarray(axis)*q
                else:raise AssertionError(j.get('type'))
            transforms[child]=transforms[parent]@t@motion
            pending.remove(j);progressed=True
        if not progressed:raise AssertionError('URDF is not a rooted tree')
    return transforms


class LiveModelTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.engine=PinocchioModel(build_description())

    def test_pinocchio_matches_independent_urdf_fk_all_links(self):
        for seed in [None,0,1,2]:
            rng=np.random.default_rng(seed or 42)
            positions={n:0. if seed is None else float(rng.uniform(-.25,.25)) for n in JOINT_NAMES}
            expected=reference_fk(self.engine.root,positions)
            actual=self.engine.fk(positions)
            for link in self.engine.links:
                np.testing.assert_allclose(actual[link].homogeneous,expected[link],atol=2e-12,rtol=0,err_msg=link)

    def test_left_joint_change_preserves_right_arm_pose(self):
        q={n:0. for n in JOINT_NAMES};before=self.engine.fk(q)
        q['openarm_left_joint2']=.2;after=self.engine.fk(q)
        np.testing.assert_allclose(before['openarm_right_ee_base_link'].homogeneous,after['openarm_right_ee_base_link'].homogeneous,atol=1e-14)
        self.assertGreater(np.linalg.norm(before['openarm_left_ee_base_link'].translation-after['openarm_left_ee_base_link'].translation),.01)

    def snapshot(self):
        return {'buses':[{'name':f'can{channel}','openarm':True,'channel':channel,'up':True,
                           'state':'ERROR-ACTIVE','usb_path':'same-device',
                           'motors':[dict(id=i,fresh=True,confirmed=True,age_ms=50,
                                          position_rad=channel+i/100,velocity=.2,torque=.3,status=0) for i in range(1,9)]}
                         for channel in [0,1]]}

    def test_arm_mapping_is_direct_and_raw_gripper_feedback_is_preserved(self):
        p,v,t,raw=map_feedback(self.snapshot())
        self.assertEqual(p['openarm_left_joint1'],1.01)
        self.assertEqual(p['openarm_right_joint1'],.01)
        self.assertEqual(raw['openarm_left_finger_joint1']['position_rad'],1.08)
        self.assertEqual(set(p),set(JOINT_NAMES))

    def test_missing_stale_nan_and_ambiguous_channels_rejected(self):
        for mode in ['missing','stale','nan','duplicate','usb']:
            sample=self.snapshot()
            if mode=='missing':sample['buses'][0]['motors'].pop()
            if mode=='stale':sample['buses'][0]['motors'][0]['age_ms']=500
            if mode=='nan':sample['buses'][0]['motors'][0]['position_rad']=float('nan')
            if mode=='duplicate':sample['buses'].append(copy.deepcopy(sample['buses'][0]))
            if mode=='usb':sample['buses'][0]['usb_path']='other-device'
            with self.subTest(mode=mode),self.assertRaises(ValueError):map_feedback(sample)

    def test_model_does_not_clamp_bad_direction_or_offset(self):
        q={n:0. for n in JOINT_NAMES};q['openarm_left_joint1']=5.
        self.assertIn('openarm_left_joint1',self.engine.limit_violations(q))
        poses=self.engine.fk(q)
        expected=reference_fk(self.engine.root,q)
        np.testing.assert_allclose(poses['openarm_left_ee_base_link'].homogeneous,expected['openarm_left_ee_base_link'],atol=2e-12)

    def test_read_only_agent_rejects_all_write_operations(self):
        with tempfile.TemporaryDirectory() as d:
            agent=FakeAgent(FakeBus(),d);agent.read_only=True
            for op in ['prepare_zero','commit_zero','configure','scan_bus']:
                agent.handle({'op':op,'id':op,'targets':[dict(bus='can0',id=1)]})
                self.assertFalse(agent.events[-1][1]['ok'])
            self.assertEqual(agent.buses['can0'].sent,[])


if __name__=='__main__':unittest.main()
