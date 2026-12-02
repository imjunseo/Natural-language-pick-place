import math
import unittest
import xml.etree.ElementTree as ET
import numpy as np
from chess_robot.torque_limits import bounded_original_urdf,verify_sdf_limits
from chess_robot.arm_approach import execution_feedback,ArmExecutionError
from chess_robot.arm_kinematics import ArmModel
from test_arm_kinematics import fixture

def original():
    root=ET.fromstring(fixture())
    control=ET.SubElement(root,'ros2_control',is_async='true',name='OMXFSystem',type='system')
    ET.SubElement(ET.SubElement(control,'hardware'),'plugin').text='gz_ros2_control/GazeboSimSystem'
    for i,(link,name) in enumerate([('link6','follower_07_gripper_motorized.stl'),('link7','follower_08_gripper_gear.stl')],1):
        l=ET.SubElement(root,'link',name=link)
        ET.SubElement(l,'inertial')
        g=ET.SubElement(ET.SubElement(l,'collision'),'geometry')
        ET.SubElement(g,'mesh',filename='package://example/'+name,scale='0.001 0.001 0.001')
        j=ET.SubElement(root,'joint',name='gripper_joint_'+str(i))
        ET.SubElement(j,'limit',effort='1000',lower='-6.28',upper='6.28',velocity='4.8')
        entry=ET.SubElement(control,'joint',name='gripper_joint_'+str(i))
        if i==1:ET.SubElement(entry,'command_interface',name='position')
        else:
            ET.SubElement(j,'mimic',joint='gripper_joint_1',multiplier='-1')
            ET.SubElement(entry,'param',name='mimic').text='gripper_joint_1'
    return ET.tostring(root,encoding='unicode')

class TorqueLimitTests(unittest.TestCase):
    def test_only_two_effort_attributes_change(self):
        raw=original();before=ET.fromstring(raw);after=ET.fromstring(bounded_original_urdf(raw,.06))
        for n in ['gripper_joint_1','gripper_joint_2']:
            limit=after.find("joint[@name='"+n+"']/limit")
            self.assertEqual(limit.get('effort'),'0.06');limit.set('effort','1000')
        self.assertEqual(ET.tostring(before),ET.tostring(after))
        np.testing.assert_allclose(ArmModel(raw).forward([.1,-.6,1.1,1.07,0]),
            ArmModel(bounded_original_urdf(raw,.06)).forward([.1,-.6,1.1,1.07,0]))
    def test_bad_limits_and_hardware_rejected(self):
        for value in [0.,-.1,.201,math.nan,math.inf]:
            with self.assertRaises(ValueError):bounded_original_urdf(original(),value)
        with self.assertRaises(ValueError):
            bounded_original_urdf(original().replace('gz_ros2_control/GazeboSimSystem','real/driver'),.06)
    def test_sdf_must_retain_both_limits(self):
        sdf='<sdf version="1.9"><model name="test">'+''.join(
            '<joint name="gripper_joint_'+str(i)+'"><axis><limit><effort>0.06</effort></limit></axis></joint>' for i in [1,2])+'</model></sdf>'
        self.assertEqual(verify_sdf_limits(sdf,.06),{'gripper_joint_1':.06,'gripper_joint_2':.06})
        for bad in [sdf.replace('0.06','1000',1),sdf.replace('gripper_joint_2','wrong'),'']:
            with self.assertRaises(ValueError):verify_sdf_limits(bad,.06)
    def test_timeout_distinguishes_clock_and_position_criteria(self):
        m=ArmModel(fixture());q=m.solve_vertical([.1025,-.0175,.05]);target=[.1045,-.0175,.05]
        f=execution_feedback(m,q,q,target,1.,2.,25.)
        self.assertFalse(f['criteria']['planned_time_complete'])
        self.assertTrue(f['criteria']['joint_error_ok'])
        self.assertFalse(f['criteria']['tcp_error_ok'])
        self.assertAlmostEqual(f['tcp_error_m'],.002)
        self.assertIn('tcp_error_m',str(ArmExecutionError(f)))

    def test_hover_wrist_tolerance_preserves_other_joint_and_tcp_limits(self):
        model = ArmModel(fixture())
        goal = model.solve_vertical([.1025, -.0175, .05])
        observed = goal.copy()
        observed[-1] += .009082
        target = model.forward(observed)[:3, 3]
        strict = execution_feedback(model, observed, goal, target, 2., 2., 10.)
        hover = execution_feedback(model, observed, goal, target, 2., 2., 10.,
                                   wrist_tolerance_rad=.01)
        self.assertFalse(strict['criteria']['joint_error_ok'])
        self.assertTrue(all(hover['criteria'].values()))
        observed[0] += .006
        hover = execution_feedback(model, observed, goal, target + [.002, 0., 0.],
                                   2., 2., 10., wrist_tolerance_rad=.01)
        self.assertFalse(hover['criteria']['joint_error_ok'])
        self.assertFalse(hover['criteria']['tcp_error_ok'])

    def test_compact_hover_accepts_logged_tracking_error(self):
        model = ArmModel(fixture())
        goal = model.solve_vertical([.1375, -.0625, .12], tool_yaw=math.pi / 2)
        observed = goal + [.00842, .00263, -.00343, .00080, .01940]
        target = model.forward(observed)[:3, 3] + [.00137, 0., 0.]
        strict = execution_feedback(model, observed, goal, target, 4., 3.8, 25.)
        self.assertFalse(strict['criteria']['joint_error_ok'])
        self.assertFalse(strict['criteria']['tcp_error_ok'])
        hover = execution_feedback(model, observed, goal, target, 4., 3.8, 25.,
                                   wrist_tolerance_rad=.025, joint_tolerance_rad=.012,
                                   tcp_tolerance_m=.002)
        self.assertTrue(all(hover['criteria'].values()))
