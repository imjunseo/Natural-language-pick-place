import tempfile
from pathlib import Path
import unittest
from unittest.mock import patch
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
from chess_robot.prepare_robot_world import ROOT,prepare
from chess_robot.grasp_probe import check_scene,build_preview,GRASP_Z
from chess_robot.arm_kinematics import ArmModel
from test_arm_kinematics import fixture

class GraspProbeTests(unittest.TestCase):
    def test_only_one_dynamic_pawn_and_static_board(self):
        with tempfile.TemporaryDirectory() as tmp:
            out=prepare(ROOT/'sim/chess_world.sdf',ROOT/'sim/models',Path(tmp)/'test.sdf',True)
            world=ET.parse(out).getroot().find('world')
            self.assertEqual(world.get('name'),'chess_grasp_test')
            pieces=[m for m in world.findall('model') if m.get('name').startswith(('white_','black_'))]
            self.assertEqual([p.get('name') for p in pieces],['white_pawn_e2'])
            self.assertEqual(pieces[0].findtext('static'),'false')
            self.assertEqual(pieces[0].findtext('plugin/topic'),'/chess/grasp_pawn_pose')
            self.assertEqual(pieces[0].findtext('plugin/publish_model_pose'),'true')
            self.assertIsNotNone(pieces[0].find('link/inertial'))
            self.assertEqual(world.find("model[@name='chessboard']/static").text,'true')
    def test_contact_path_goes_down_and_returns(self):
        m=ArmModel(fixture());plans=build_preview(m,np.zeros(5))
        heights=[p['target_xyz_m'][2] for p in plans]
        self.assertEqual(heights,[.12,.08,.05,GRASP_Z,GRASP_Z+.005,.05,.08,.12])
        for plan in plans:
            np.testing.assert_allclose(m.forward(plan['target_rad'])[:3,3],plan['target_xyz_m'],atol=1e-6)
    def test_default_clearance_rejects_contact_height(self):
        m=ArmModel(fixture());high=m.solve_vertical([.1025,-.0175,.12]);low=m.solve_vertical([.1025,-.0175,GRASP_Z])
        with self.assertRaises(ValueError):m.preview_path(high,low)
        m.preview_path(high,low,terminal_zone=[.1025,-.0175,GRASP_Z])
    @patch('chess_robot.grasp_probe.subprocess.run')
    def test_scene_gate(self,run):
        run.return_value=subprocess.CompletedProcess([],0,'/world/chess_grasp_test/stats\n','')
        check_scene()
        for topics in ['/world/chess_world/stats\n','/world/chess_grasp_test/stats\n/world/chess_world/stats\n','']:
            run.return_value=subprocess.CompletedProcess([],0,topics,'')
            with self.assertRaises(RuntimeError):check_scene()

if __name__=='__main__':unittest.main()
