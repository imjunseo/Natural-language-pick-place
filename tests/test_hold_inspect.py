import math
import unittest
from types import SimpleNamespace as N
import numpy as np
from chess_robot.hold_inspect import static_status,inspect_current
from chess_robot.arm_kinematics import ArmModel
from test_arm_kinematics import fixture

def pose(z=.0731):
    return {'xyz_m':[.1025,-.0175,z],'quaternion_xyzw':[0,0,0,1],'upright_cos':1.}

class HoldTests(unittest.TestCase):
    def test_higher_reseated_pawn_is_checked_by_clearance_and_stability(self):
        p=pose();tcp=np.array([.1025,-.0175,.075])
        self.assertGreater(static_status(p,p,tcp,tcp,.05)['pawn_lowest_z_m'],.06)
    def test_slip_and_tilt_and_low_height_are_still_rejected(self):
        initial=pose();tcp=np.array([.1025,-.0175,.075])
        for current in [pose(.069),pose(.05)]:
            with self.assertRaises(RuntimeError):static_status(initial,current,tcp,tcp,.05)
        current=pose();current['upright_cos']=math.cos(math.radians(21))
        with self.assertRaises(RuntimeError):static_status(initial,current,tcp,tcp,.05)
        with self.assertRaises(RuntimeError):static_status(initial,initial,tcp,tcp+np.array([.002,0,0]),.05)
    def run_fake(self,kinds):
        model=ArmModel(fixture());clock={'t':0.}
        # No publisher or execute method: a motion attempt would fail this test.
        sim=N(sample=model.solve_vertical([.1025,-.0175,.075]),
              node=N(get_clock=lambda:N(now=lambda:N(nanoseconds=int(clock['t']*1e9)))))
        recorder=N(stage='',error=None,latest=None,sequence=0)
        def fresh():
            clock['t']+=.25;recorder.sequence+=1
            recorder.latest={'received_sim_s':clock['t'],
                'pairs':[{'kind':kind,'pawn_body':1} for kind in kinds]}
            return pose()
        return inspect_current(sim,model,N(contacts=recorder,fresh=fresh),5.,.05)
    def test_five_second_inspection_sends_no_motion(self):
        result=self.run_fake(['finger1','finger2'])
        self.assertEqual(result['status'],'read-only-static-hold-verified')
        self.assertGreaterEqual(result['hold_sim_s'],5)
        self.assertGreaterEqual(result['pose_samples'],20)
    def test_single_finger_or_board_contact_cannot_pass(self):
        for kinds in [['finger1'],['finger1','finger2','board']]:
            with self.assertRaises(RuntimeError):self.run_fake(kinds)
