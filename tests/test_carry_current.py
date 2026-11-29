import unittest
from chess_robot.carry_current import source_square_status,destination_square_status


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
