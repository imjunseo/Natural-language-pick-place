import copy
from types import SimpleNamespace as N
import unittest
import math
from chess_robot.object_feedback import pose_values,check_lift,PawnTracker

def packet(z=.005,frame='chess_grasp_test'):
    return N(header=N(frame_id=frame),pose=N(position=N(x=.1025,y=-.0175,z=z),orientation=N(x=0,y=0,z=0,w=1)))

class ObjectFeedbackTests(unittest.TestCase):
    def test_real_height_rise_required(self):
        base=pose_values(packet());lift=pose_values(packet(.010))
        result=check_lift(lift,base,.005)
        self.assertAlmostEqual(result['rise_m'],.005)
        with self.assertRaises(RuntimeError):check_lift(base,base,.005)
    def test_extra_rise_is_allowed_only_by_opt_in(self):
        base=pose_values(packet())
        high=pose_values(packet(.0432))
        with self.assertRaises(RuntimeError):
            check_lift(high,base,.0325)
        self.assertAlmostEqual(check_lift(high,base,.0325,allow_extra_rise=True)['rise_m'],.0382)
        with self.assertRaises(RuntimeError):
            check_lift(base,base,.0325,allow_extra_rise=True)

    def test_slip_after_larger_lift_rejected(self):
        base=pose_values(packet())
        with self.assertRaises(RuntimeError):check_lift(pose_values(packet(.010)),base,.035)
    def test_sideways_push_and_tip_rejected(self):
        base=pose_values(packet());pose=pose_values(packet(.010))
        pushed=copy.deepcopy(pose);pushed['xyz_m'][0]+=.012
        with self.assertRaises(RuntimeError):check_lift(pushed,base,.005)
        tipped=copy.deepcopy(pose);tipped['upright_cos']=math.cos(math.radians(30))
        with self.assertRaises(RuntimeError):check_lift(tipped,base,.005)
    def test_invalid_data_rejected(self):
        msg=packet();msg.pose.position.z=float('nan')
        with self.assertRaises(ValueError):pose_values(msg)
        msg=packet();msg.pose.orientation.w=0
        with self.assertRaises(ValueError):pose_values(msg)
    def test_world_parent_only(self):
        tracker=PawnTracker.__new__(PawnTracker);tracker.error=None;tracker.sequence=0;tracker.pose=None
        tracker.pawn_geometry={'pawn_height_m': .030, 'pawn_radius_m': .008}
        tracker.sim=N(node=N(get_clock=lambda:N(now=lambda:N(nanoseconds=2000000000))))
        for frame in ['chess_grasp_test','world','chess_full_board_test','']:
            tracker.receive(packet(frame=frame))
        self.assertEqual(tracker.sequence,4)
        self.assertEqual(tracker.pose_received_sim_s,2.)
        self.assertEqual(tracker.pose['pawn_height_m'], .030)
        self.assertEqual(tracker.pose['pawn_radius_m'], .008)
        tracker.receive(packet(frame='link5'))
        self.assertIn('프레임',tracker.error);self.assertEqual(tracker.sequence,4)

if __name__=='__main__':unittest.main()
