import unittest
from chess_robot.grasp_probe import GripSettler,GripFeedbackError,pawn_side_contact_fingers,check_compact_grip_contacts,probe_targets,COMPACT_GRASP_Z

class GripSettlingTests(unittest.TestCase):
    def test_compact_grasp_lifts_directly_without_seating(self):
        heights = {name: target[2] for name, target in probe_targets(
            .075, COMPACT_GRASP_Z, True, full_board=True)}
        self.assertNotIn('seat_grip', heights)
        self.assertAlmostEqual(heights['test_lift_5mm'] - heights['grasp_height'], .005)

    def test_seating_blocks_top_load_but_allows_lateral_contact(self):
        pair = {'kind': 'finger2', 'pawn_body': 1, 'force_on_pawn_N': [-.46, .04, -.05],
                'normals_world': [[-.98, .09, -.18]]}
        check_compact_grip_contacts([pair])
        pair.update(force_on_pawn_N=[0., 0., -2.], normals_world=[[0., 0., -1.]])
        with self.assertRaisesRegex(RuntimeError, '윗면'):
            check_compact_grip_contacts([pair])

    def test_top_contacts_do_not_count_as_side_grasp(self):
        top = [0., 0., -1.]
        side = [1., 0., 0.]
        pairs = [
            {'kind': 'finger1', 'pawn_body': 1, 'normals_world': [top, top, side]},
            {'kind': 'finger2', 'pawn_body': 1, 'normals_world': [top]},
        ]
        self.assertEqual(pawn_side_contact_fingers(pairs), set())
        pairs[0]['normals_world'] = [side, side, top]
        pairs[1]['normals_world'] = [[-1., 0., 0.], None]
        self.assertEqual(pawn_side_contact_fingers(pairs), {'finger1', 'finger2'})

    def test_compact_grasp_rejects_side_normals_at_top_rim(self):
        pairs = [{'kind': kind, 'pawn_body': 1, 'normals_world': [[direction, 0., -.14]],
                  'positions_world_m': [[.14, -.06, .030]]}
                 for kind, direction in (('finger1', 1.), ('finger2', -1.))]
        self.assertEqual(pawn_side_contact_fingers(pairs, max_contact_z=.0285), set())
        for pair in pairs:
            pair['positions_world_m'][0][2] = .027
        self.assertEqual(pawn_side_contact_fingers(pairs, max_contact_z=.0285),
                         {'finger1', 'finger2'})

    def test_under_head_grip_rejects_downward_contacts_from_either_body_order(self):
        pairs = [
            {'kind': 'finger1', 'pawn_body': 1, 'normals_world': [[.88, 0., .48]]},
            {'kind': 'finger2', 'pawn_body': 2, 'normals_world': [[.88, 0., -.48]]},
        ]
        self.assertEqual(pawn_side_contact_fingers(pairs, grip_under_head=True),
                         {'finger1', 'finger2'})
        pairs[0]['normals_world'] = [[.994, 0., -.11]]
        pairs[1]['normals_world'] = [[.994, 0., .11]]
        self.assertEqual(pawn_side_contact_fingers(pairs, grip_under_head=True), set())

    def test_airborne_pawn_counts_shallow_neck_contact_below_the_head(self):
        pairs = [
            {'kind': 'finger1', 'pawn_body': 1, 'normals_world': [[.997, 0., -.083]],
             'positions_world_m': [[.217, -.075, .024]], 'body1_forces_N': [[2.47, 0., .04]]},
            {'kind': 'finger2', 'pawn_body': 1, 'normals_world': [[-.997, 0., -.083]],
             'positions_world_m': [[.227, -.075, .024]], 'body1_forces_N': [[-2.47, 0., .06]]},
        ]
        self.assertEqual(pawn_side_contact_fingers(pairs, grip_under_head=True), set())
        self.assertEqual(pawn_side_contact_fingers(
            pairs, grip_under_head=True, pawn_airborne=True, max_contact_z=.029),
            {'finger1', 'finger2'})
        pairs[1]['normals_world'] = [[0., 0., -1.]]
        self.assertEqual(pawn_side_contact_fingers(
            pairs, grip_under_head=True, pawn_airborne=True, max_contact_z=.029), {'finger1'})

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
