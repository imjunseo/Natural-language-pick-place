import unittest
from chess_robot.carry_current import source_square_status,destination_square_status,transport_targets


def pose(x,y):
    return {'xyz_m':[x,y,.073],'quaternion_xyzw':[0,0,0,1],'upright_cos':1.}


class CarryCurrentTests(unittest.TestCase):
    def test_held_pawn_must_be_at_source_before_motion(self):
        self.assertLess(source_square_status(pose(.1025,-.0175),'e2')['source_xy_error_m'],1e-9)
        with self.assertRaises(RuntimeError):
            source_square_status(pose(.1725,-.0175),'e2')

    def test_carried_pawn_must_reach_destination_center(self):
        self.assertLess(destination_square_status(pose(.1728,-.0178),'e4')['destination_xy_error_m'],.004)
        with self.assertRaises(RuntimeError):
            destination_square_status(pose(.18,-.0175),'e4')

    def test_transport_is_split_at_same_safe_height(self):
        targets=transport_targets([.1025,-.0175,.074],{'x':.1725,'y':-.0175},2)
        self.assertEqual(len(targets),2)
        self.assertAlmostEqual(targets[0][0],.1375)
        self.assertAlmostEqual(targets[0][2],.074)
        self.assertAlmostEqual(targets[-1][0],.1725)
        self.assertEqual(len(transport_targets([.1,0,.07],{'x':.17,'y':0},1)), 1)
        with self.assertRaises(ValueError):
            transport_targets([.1,0,.07],{'x':.17,'y':0},0)
