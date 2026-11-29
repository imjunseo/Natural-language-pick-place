import unittest
from unittest.mock import Mock
import chess
from chess_robot.core import Session,CommandError
from chess_robot.camera_play import execute_verified,VerificationError
from chess_robot.vision import expected_occupancy

class CameraPlayTests(unittest.TestCase):
    def observations(self):
        initial=chess.Board();after=initial.copy();after.push_uci('e2e4')
        return expected_occupancy(initial),expected_occupancy(after)
    def test_commit_only_after_three_matching_frames(self):
        before,after=self.observations();s=Session();backend=Mock()
        observe=Mock(side_effect=[before,before,after,after,after])
        execute_verified(s,backend,'e2e4',observe)
        self.assertEqual(s.board.piece_at(chess.E4).symbol(),'P')
        self.assertEqual(observe.call_count,5);backend.execute.assert_called_once()
    def test_before_mismatch_never_moves(self):
        before,after=self.observations();s=Session();backend=Mock()
        with self.assertRaises(VerificationError): execute_verified(s,backend,'e2e4',lambda:after)
        backend.execute.assert_not_called();self.assertTrue(s.blocked)
        self.assertEqual(s.board.fen(),chess.STARTING_FEN)
    def test_failed_move_does_not_commit(self):
        before,_=self.observations();s=Session()
        with self.assertRaises(VerificationError): execute_verified(s,Mock(),'e2e4',lambda:before)
        self.assertTrue(s.blocked);self.assertEqual(s.board.fen(),chess.STARTING_FEN)
    def test_unknown_square_blocks(self):
        before,_=self.observations();before['a1']='unknown';s=Session();backend=Mock()
        with self.assertRaises(VerificationError): execute_verified(s,backend,'e2e4',lambda:before)
        backend.execute.assert_not_called()
    def test_illegal_request_keeps_session_usable(self):
        s=Session();backend=Mock();observe=Mock()
        with self.assertRaises(CommandError): execute_verified(s,backend,'e2e5',observe)
        observe.assert_not_called();backend.execute.assert_not_called();self.assertFalse(s.blocked)
    def test_capture_timeout_blocks(self):
        s=Session();backend=Mock()
        with self.assertRaises(TimeoutError): execute_verified(s,backend,'e2e4',Mock(side_effect=TimeoutError()))
        self.assertTrue(s.blocked);backend.execute.assert_not_called()
if __name__=='__main__':unittest.main()
