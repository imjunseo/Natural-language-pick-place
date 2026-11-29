import math
import unittest
import numpy as np
from chess_robot.arm_kinematics import ArmModel
from chess_robot.arm_approach import make_plan
from chess_robot.grasp_probe import build_preview,probe_targets,probe_plan
from chess_robot.carry_geometry import pawn_lowest_z,check_clearance,tallest_piece_top
from chess_robot.arm_approach import ROOT
from test_arm_kinematics import fixture

class RecoveryTests(unittest.TestCase):
    def setUp(self):self.model=ArmModel(fixture())
    def test_default_path_and_timing_are_unchanged(self):
        plans=build_preview(self.model,np.zeros(5))
        self.assertEqual([p['target_xyz_m'][2] for p in plans],[.12,.08,.05,.015,.020,.05,.08,.12])
        for p in plans:
            original=make_plan(self.model,p['target_xyz_m'],p['start_rad'],terminal_zone=p['target_xyz_m'])
            self.assertEqual(p['duration_sim_s'],original['duration_sim_s'])
            self.assertEqual(p['target_rad'],original['target_rad'])
    def test_short_timing_changes_lifts_only_and_preserves_joint_goals(self):
        normal=build_preview(self.model,np.zeros(5),8.,.075)
        shorter=build_preview(self.model,np.zeros(5),2.,.075)
        for before,after in zip(normal,shorter):
            self.assertEqual(before['target_rad'],after['target_rad'])
            if after['stage'].startswith(('test_lift','lift_')):
                self.assertLess(after['duration_sim_s'],before['duration_sim_s'])
                self.assertLessEqual(after['timing_check']['peak_velocity_rad_s'],.25+1e-9)
                self.assertLessEqual(after['timing_check']['peak_acceleration_rad_s2'],.5+1e-9)
            else:self.assertEqual(before['duration_sim_s'],after['duration_sim_s'])
    def test_stop_height_does_not_overshoot_or_skip_small_test(self):
        path=probe_targets(.075)
        self.assertEqual([p[1][2] for p in path],[.12,.08,.05,.015,.02,.05,.075])
        self.assertEqual(path[-1][0],'lift_clearance')
        self.assertEqual([p[1][2] for p in probe_targets(.05)][-2:],[.02,.05])

    def test_safe_final_lift_inserts_only_a_midpoint_before_clearance(self):
        normal=probe_targets(.075,.0175)
        safe=probe_targets(.075,.0175,True)
        self.assertEqual([name for name,_ in normal],['hover','descend_80mm','descend_50mm','grasp_height','test_lift_5mm','lift_50mm','lift_clearance'])
        self.assertEqual([name for name,_ in safe],['hover','descend_80mm','descend_50mm','grasp_height','test_lift_5mm','lift_50mm','lift_final_midpoint','lift_clearance'])
        self.assertAlmostEqual(safe[-2][1][2],.0625)
        self.assertEqual(probe_targets(.08,.0175,True)[-1][0],'lift_80mm')
    def test_invalid_timing_and_height_rejected(self):
        for value in [1.,8.1,math.nan,math.inf]:
            with self.assertRaises(ValueError):build_preview(self.model,np.zeros(5),value)
        for value in [.04,.13,math.nan,math.inf]:
            with self.assertRaises(ValueError):probe_targets(value)
    def test_height_uses_actual_tilted_body_not_tcp(self):
        q=[math.sin(math.radians(10)),0,0,math.cos(math.radians(10))]
        pose={'xyz_m':[0,0,.065],'quaternion_xyzw':q}
        self.assertAlmostEqual(pawn_lowest_z(pose),.065-.01155*math.sin(math.radians(20)))
        self.assertGreater(check_clearance(pose,.05)['pawn_lowest_z_m'],.06)
        pose['xyz_m'][2]=.06
        with self.assertRaises(RuntimeError):check_clearance(pose,.05)
    def test_maximum_current_piece_top_includes_king(self):
        self.assertAlmostEqual(tallest_piece_top(ROOT/'sim/models'),.05)
    def test_existing_tilt_and_drop_guards_still_block(self):
        from chess_robot.object_feedback import check_lift
        base={'xyz_m':[.1025,-.0175,.005]}
        pose={'xyz_m':[.1025,-.0175,.04],'upright_cos':math.cos(math.radians(21))}
        with self.assertRaisesRegex(RuntimeError,'20도'):check_lift(pose,base,.035)
        pose.update(xyz_m=[.1025,-.0175,.005],upright_cos=1.)
        with self.assertRaisesRegex(RuntimeError,'들기/유지 실패'):check_lift(pose,base,.035)

    def test_grasp_height_moves_only_grasp_and_small_lift_targets(self):
        old=build_preview(self.model,np.zeros(5),2.,.075,.015)
        new=build_preview(self.model,np.zeros(5),2.,.075,.0175)
        before={p["stage"]:p for p in old};after={p["stage"]:p for p in new}
        self.assertEqual(set(before),set(after))
        for name in before:
            if name not in ("grasp_height","test_lift_5mm"):
                np.testing.assert_allclose(before[name]["target_xyz_m"],after[name]["target_xyz_m"])
        self.assertAlmostEqual(after["grasp_height"]["target_xyz_m"][2],.0175)
        self.assertAlmostEqual(after["test_lift_5mm"]["target_xyz_m"][2]-.0175,.005)
        for p in new:
            np.testing.assert_allclose(self.model.forward(p["target_rad"])[:3,3],p["target_xyz_m"],atol=1e-6)
        for height in [.01,.023,math.nan,math.inf]:
            with self.assertRaises(ValueError):probe_targets(.075,height)

