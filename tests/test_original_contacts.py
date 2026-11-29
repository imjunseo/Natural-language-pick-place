import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as N
import xml.etree.ElementTree as ET
from chess_robot.original_contacts import summarize,center_of_pawn,original_mesh_info,compact
from chess_robot.prepare_robot_world import prepare,ROOT

def v(x=0.,y=0.,z=0.):return N(x=x,y=y,z=z)
def contact(first=True,point_count=1,force=None):
    a='white_pawn_e2::body::col';b='omx_f::link6::collision'
    if not first:a,b=b,a
    f=force or v(0.,1. if first else -1.,0.)
    return N(collision1=N(name=a,id=1),collision2=N(name=b,id=2),
        positions=[v(.11,0,.0175)]*point_count,normals=[v(0,1,0)]*point_count,
        depths=[.0001],wrenches=[N(body_1_wrench=N(force=f,torque=v()))])
def message(c):return N(header=N(stamp=N(sec=2,nanosec=500000000),frame_id=''),contacts=c)
POSE={'xyz_m':[.1,0,.005],'quaternion_xyzw':[0,0,0,1]}

class OriginalContactTests(unittest.TestCase):
    def test_force_sign_and_moment_are_on_pawn_for_either_collision_order(self):
        for first in [True,False]:
            frame=summarize(message([contact(first)]),POSE);p=frame['pairs'][0]
            self.assertEqual(p['force_on_pawn_N'],[0.,1.,0.])
            self.assertAlmostEqual(p['force_moment_about_pawn_center_Nm'][2],.01)
            self.assertEqual(p['kind'],'finger1')
            self.assertEqual(frame['sensor_stamp_s'],2.5)
    def test_center_uses_model_rotation_and_body_offset(self):
        pose={'xyz_m':[0,0,.005],'quaternion_xyzw':[0,math.sqrt(.5),0,math.sqrt(.5)]}
        c=center_of_pawn(pose)
        self.assertAlmostEqual(c[0],.0125);self.assertAlmostEqual(c[2],.005)
    def test_mismatched_points_do_not_silently_produce_moments(self):
        p=summarize(message([contact(point_count=2)]),POSE)['pairs'][0]
        self.assertEqual(p['force_on_pawn_N'],[0.,1.,0.])
        self.assertFalse(p['point_force_counts_match'])
        self.assertIsNone(p['force_moment_about_pawn_center_Nm'])
    def test_missing_names_and_nonfinite_force_are_not_zero_force(self):
        c=contact();c.collision1.name=''
        self.assertIsNone(summarize(message([c]),POSE)['pairs'][0]['force_on_pawn_N'])
        c=contact(force=v(math.nan,0,0))
        self.assertIsNone(summarize(message([c]),POSE)['pairs'][0]['force_on_pawn_N'])
        self.assertEqual(summarize(message([contact(force=v())]),POSE)['pairs'][0]['force_on_pawn_N'],[0.,0.,0.])
    def test_raw_points_normals_and_centroid_are_preserved(self):
        frame=summarize(message([contact()]),POSE)
        frame.update(stage='close',received_sim_s=2.6,pawn_pose_age_sim_s=.01)
        p=compact(frame)['pairs'][0]
        self.assertEqual(p['contact_centroid_world_m'],[.11,0,.0175])
        self.assertEqual(p['normals_world'],[[0.,1.,0.]])
        self.assertEqual(summarize(message([]),POSE)['pairs'],[])
    def test_world_contact_mode_is_opt_in_and_keeps_physical_properties(self):
        with tempfile.TemporaryDirectory() as d:
            normal=ET.parse(prepare(ROOT/'sim/chess_world.sdf',ROOT/'sim/models',Path(d)/'a.sdf',True)).getroot().find('world')
            enabled=ET.parse(prepare(ROOT/'sim/chess_world.sdf',ROOT/'sim/models',Path(d)/'b.sdf',True,True)).getroot().find('world')
            a=normal.find("model[@name='white_pawn_e2']");b=enabled.find("model[@name='white_pawn_e2']")
            self.assertIsNone(a.find('link/sensor'))
            self.assertEqual(b.findtext('link/sensor/contact/topic'),'/chess/grasp_contacts')
            self.assertIsNotNone(enabled.find("plugin[@name='gz::sim::systems::Contact']"))
            for path in ['link/inertial','link/collision','link/pose','static']:
                self.assertEqual(ET.tostring(a.find(path)),ET.tostring(b.find(path)))
            self.assertEqual(normal.find('physics/max_step_size').text,enabled.find('physics/max_step_size').text)
            with self.assertRaises(ValueError):prepare(ROOT/'sim/chess_world.sdf',ROOT/'sim/models',Path(d)/'x.sdf',False,True)
    def test_non_original_gripper_is_rejected_before_motion(self):
        root=ET.Element('robot')
        control=ET.SubElement(root,'ros2_control',is_async='true')
        ET.SubElement(ET.SubElement(control,'hardware'),'plugin').text='gz_ros2_control/GazeboSimSystem'
        for i,(link,name) in enumerate([('link6','follower_07_gripper_motorized.stl'),('link7','follower_08_gripper_gear.stl')],1):
            l=ET.SubElement(root,'link',name=link)
            g=ET.SubElement(ET.SubElement(l,'collision'),'geometry')
            ET.SubElement(g,'mesh',filename='package://example/'+name,scale='0.001 0.001 0.001')
            j=ET.SubElement(root,'joint',name='gripper_joint_'+str(i))
            ET.SubElement(j,'limit',effort='1000')
            entry=ET.SubElement(control,'joint',name='gripper_joint_'+str(i))
            if i==1:ET.SubElement(entry,'command_interface',name='position')
            else:ET.SubElement(j,'mimic',joint='gripper_joint_1',multiplier='-1')
        self.assertEqual(original_mesh_info(ET.tostring(root,encoding='unicode'))['hardware_is_async'],'true')
        root.find("link[@name='link6']/collision/geometry/mesh").set('filename','flat_pad.stl')
        with self.assertRaises(ValueError):original_mesh_info(ET.tostring(root,encoding='unicode'))
