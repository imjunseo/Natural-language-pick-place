import unittest
import math
import xml.etree.ElementTree as ET
import numpy as np
from chess_robot.arm_kinematics import ArmModel
from chess_robot.arm_approach import make_plan

def fixture():
    root=ET.Element('robot',name='kinematics_fixture')
    specs=[('joint1','0 0 1','-0.01125 0 0.034'),('joint2','0 1 0','0 0 0.0635'),
           ('joint3','0 1 0','0.0415 0 0.11315'),('joint4','0 1 0','0.162 0 0'),
           ('joint5','1 0 0','0.0287 0 0')]
    for i,(name,axis,pos) in enumerate(specs):
        j=ET.SubElement(root,'joint',name=name,type='revolute')
        ET.SubElement(j,'parent',link=f'link{i}');ET.SubElement(j,'child',link=f'link{i+1}')
        ET.SubElement(j,'origin',xyz=pos,rpy='0 0 0');ET.SubElement(j,'axis',xyz=axis)
        ET.SubElement(j,'limit',lower=str(-2*math.pi),upper=str(2*math.pi),velocity='4.8',effort='1000')
    j=ET.SubElement(root,'joint',name='end_effector_joint',type='fixed')
    ET.SubElement(j,'parent',link='link5');ET.SubElement(j,'child',link='end_effector_link')
    ET.SubElement(j,'origin',xyz='0.09193 -0.0016 0',rpy='0 0 0')
    return ET.tostring(root,encoding='unicode')

class KinematicsTests(unittest.TestCase):
    def test_zero_pose_hand_computed(self):
        tcp=ArmModel(fixture()).forward([0]*5)
        np.testing.assert_allclose(tcp[:3,3],[.31288,-.0016,.21065],atol=1e-9)
        np.testing.assert_allclose(tcp[:3,:3],np.eye(3),atol=1e-9)
    def test_yaw_hand_computed(self):
        tcp=ArmModel(fixture()).forward([math.pi/2,0,0,0,0])
        np.testing.assert_allclose(tcp[:3,3],[-.00965,.32413,.21065],atol=1e-9)
    def test_ik_targets_and_direction(self):
        model=ArmModel(fixture())
        for target in [[.1025,-.0175,.12],[.1725,-.0175,.12],[.1725,.0525,.15]]:
            q=model.solve_vertical(target);tcp=model.forward(q)
            np.testing.assert_allclose(tcp[:3,3],target,atol=1e-7)
            np.testing.assert_allclose(tcp[:3,0],[0,0,-1],atol=1e-7)
    def test_unreachable_rejected(self):
        with self.assertRaises(ValueError):ArmModel(fixture()).solve_vertical([.3125,.1225,.12])
    def test_changed_axis_rejected(self):
        r=ET.fromstring(fixture());r.find("joint[@name='joint2']/axis").set('xyz','1 0 0')
        with self.assertRaises(ValueError):ArmModel(ET.tostring(r,encoding='unicode'))
    def test_limits_rejected(self):
        r=ET.fromstring(fixture());lim=r.find("joint[@name='joint2']/limit")
        lim.set('lower','-.01');lim.set('upper','.01')
        with self.assertRaises(ValueError):ArmModel(ET.tostring(r,encoding='unicode')).solve_vertical([.1025,-.0175,.12])
    def test_board_clearance_guard(self):
        model=ArmModel(fixture())
        with self.assertRaises(ValueError):model.preview_path([0,math.pi/2,0,0,0],[0,math.pi/2,0,0,0])
    def test_preview_uses_slow_duration(self):
        plan=make_plan(ArmModel(fixture()),np.array([.1025,-.0175,.12]),np.zeros(5))
        self.assertLess(plan['fk_error_m'],1e-7)
        self.assertGreaterEqual(plan['duration_sim_s'],8)
        self.assertGreaterEqual(plan['duration_sim_s']-.1,1.5*max(abs(v) for v in plan['target_rad'])/.25)

if __name__=='__main__':unittest.main()
