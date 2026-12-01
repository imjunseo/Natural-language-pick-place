import unittest
from chess_robot.grasp_probe import GripSettler,GripFeedbackError

class GripSettlingTests(unittest.TestCase):
    def test_quick_close_requires_contact_and_three_stable_samples(self):
        settling = GripSettler(.10, False, minimum_seconds=1.)
        for seq in range(1, 4):
            self.assertIsNone(settling.update(seq, 1.1, .19, -.19, 0., 0., contact_ready=False))
        for seq in (4, 5):
            self.assertIsNone(settling.update(seq, 1.2, .19, -.19, 0., 0.))
        self.assertEqual(settling.update(6, 1.3, .19, -.19, 0., 0.)['settled_samples'], 3)

    def test_transient_asymmetry_can_settle(self):
        s=GripSettler(.10,False)
        self.assertIsNone(s.update(1,4,.16,-.23,.1,-.1))
        for seq in [2,3]:self.assertIsNone(s.update(seq,5+seq*.1,.10003,-.10003,.00003,-.00003))
        result=s.update(4,6,.10003,-.10003,.00003,-.00003)
        self.assertEqual(result['settled_samples'],3)
    def test_persistent_asymmetry_stops_with_values(self):
        s=GripSettler(.10,False)
        self.assertIsNone(s.update(1,4,.16,-.23,0,0))
        with self.assertRaises(GripFeedbackError) as ctx:s.update(2,12,.16,-.23,0,0)
        self.assertEqual(ctx.exception.feedback['observed_rad'],[.16,-.23])
    def test_moving_samples_not_accepted(self):
        s=GripSettler(.10,False)
        for n in range(1,5):self.assertIsNone(s.update(n,4+n*.1,.10,-.10,.02,-.02))
        self.assertEqual(s.stable,0)
    def test_repeated_sample_not_counted(self):
        s=GripSettler(.10,False)
        s.update(1,5,.10,-.10,0,0)
        for _ in range(10):self.assertIsNone(s.update(1,5.1,.10,-.10,0,0))
        self.assertEqual(s.stable,1)
    def test_open_requires_target_but_close_allows_contact_stop(self):
        opening=GripSettler(.25,True);closing=GripSettler(.10,False)
        for n in range(1,4):
            self.assertIsNone(opening.update(n,5+n*.1,.16,-.16,0,0))
            result=closing.update(n,5+n*.1,.16,-.16,0,0)
        self.assertIsNotNone(result);self.assertFalse(result['contact_verified'])
    def test_recovery_resets_consecutive_count(self):
        s=GripSettler(.10,False)
        s.update(1,5,.1,-.1,0,0);s.update(2,5.1,.1,-.1,0,0)
        s.update(3,5.2,.1,-.2,0,0)
        self.assertEqual(s.stable,0)
    def test_invalid_velocity_rejected(self):
        with self.assertRaises(GripFeedbackError):GripSettler(.1,False).update(1,5,.1,-.1,float('nan'),0)

if __name__=='__main__':unittest.main()
