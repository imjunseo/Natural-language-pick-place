import unittest
from unittest.mock import patch
import subprocess
import chess
from chess_robot.core import Session, CommandError
from chess_robot.backends import MemoryBackend, GazeboPoseBackend
from chess_robot.vision import render_reference,detect_occupancy,expected_occupancy

class FlowTests(unittest.TestCase):
    def apply(self,s,text):
        plan=s.plan(text); s.commit(plan); return plan
    def test_korean_and_capture_entity_identity(self):
        s=Session()
        self.apply(s,'e2 폰을 e4로 옮겨'); self.apply(s,'d7d5')
        p=self.apply(s,'e4d5')
        self.assertEqual(p['transfers'][0]['to'],'capture_bin')
        self.assertEqual(s.entities[chess.D5],'white_pawn_e2')
        self.assertEqual(len(s.entities),31)
    def test_reject_without_mutation(self):
        for text in ['e2e5','e7e5','폰 앞으로','e2 룩을 e4로','e2 e4 e5','흑 폰 e2 e4','e2에서 e4로 옮기지 말고','e2 e4 취소']:
            s=Session(); before=s.board.fen()
            with self.assertRaises(CommandError): s.plan(text)
            self.assertEqual(s.board.fen(),before)
    def test_check_requires_legal_escape_without_changing_board(self):
        s = Session('4r2k/8/8/8/2B5/8/P7/4K3 w - - 0 1')
        before = s.board.fen()
        with self.assertRaisesRegex(CommandError, '체크 상황.*다시 입력'):
            s.plan('a2 폰을 a3으로 옮겨')
        self.assertEqual(s.board.fen(), before)
        self.assertFalse(s.blocked)
        self.apply(s, 'c4 비숍을 e2로 옮겨')
        self.assertEqual(s.board.piece_at(chess.E2), chess.Piece(chess.BISHOP, chess.WHITE))

    def test_san_and_korean_destination_resolve_legal_moves(self):
        s = Session()
        self.assertEqual(s.plan('나이트를 f3으로 옮겨')['uci'], 'g1f3')
        self.assertEqual(s.plan('Nf3')['uci'], 'g1f3')
        for command in ('e4', 'd5'):
            self.apply(s, command)
        self.assertEqual(s.plan('폰으로 d5를 잡아')['uci'], 'e4d5')
        self.assertEqual(s.plan('exd5')['uci'], 'e4d5')

    def test_ambiguous_destination_requests_source(self):
        s = Session('7k/8/8/8/8/8/8/KN3N2 w - - 0 1')
        for command in ('나이트를 d2로 옮겨', 'Nd2'):
            with self.assertRaisesRegex(CommandError, '출발 칸을 지정.*b1, f1'):
                s.plan(command)
        self.assertEqual(s.plan('Nbd2')['uci'], 'b1d2')

    def test_castle(self):
        s=Session('r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1')
        p=self.apply(s,'e1g1')
        self.assertEqual(len(p['transfers']),2)
        self.assertEqual(s.entities[chess.F1],'white_rook_h1')
    def test_en_passant(self):
        s=Session()
        for cmd in ['e2e4','a7a6','e4e5','d7d5']: self.apply(s,cmd)
        p=self.apply(s,'e5d6')
        self.assertEqual(p['transfers'][0]['from'],'d5')
        self.assertNotIn(chess.D5,s.entities)
    def test_promotion_replaces_pawn_with_selected_piece(self):
        for name, piece in (('퀸', chess.QUEEN), ('룩', chess.ROOK),
                            ('비숍', chess.BISHOP), ('나이트', chess.KNIGHT)):
            with self.subTest(piece=name):
                s = Session('7k/P7/8/8/8/8/8/7K w - - 0 1')
                with self.assertRaisesRegex(CommandError, '승격할 기물'):
                    s.plan('a7a8')
                backend = MemoryBackend(s.board)
                plan = s.plan(f'a7 폰을 a8에서 {name}으로 승격해')
                backend.execute(plan)
                self.assertTrue(backend.verify(plan))
                s.commit(plan)
                self.assertEqual(s.board.piece_type_at(chess.A8), piece)
                self.assertEqual(s.entities[chess.A8], plan['promotion']['replacement_entity'])
                self.assertNotIn(chess.A7, s.entities)

    def test_promotion_can_capture(self):
        s = Session('1r5k/P7/8/8/8/8/8/7K w - - 0 1')
        plan = self.apply(s, 'a7b8n')
        self.assertEqual(plan['transfers'][0]['to'], 'capture_bin')
        self.assertEqual(s.board.piece_at(chess.B8), chess.Piece(chess.KNIGHT, chess.WHITE))
    def test_failed_verification_blocks(self):
        s=Session(); p=s.plan('e2e4'); s.blocked=True
        with self.assertRaises(CommandError): s.commit(p)
        with self.assertRaises(CommandError): s.plan('e2e4')
        self.assertEqual(s.board.fen(),chess.STARTING_FEN)
    def test_reference_image_after_capture(self):
        s=Session(); b=MemoryBackend(s.board)
        for cmd in ['e2e4','d7d5','e4d5']:
            p=s.plan(cmd); b.execute(p)
            self.assertTrue(b.verify(p)); s.commit(p)
            self.assertEqual(detect_occupancy(render_reference(b.board)),expected_occupancy(s.board))
    @patch('chess_robot.backends.subprocess.run')
    def test_pose_false_response_is_failure(self,run):
        run.return_value=subprocess.CompletedProcess([],0,'data: false','')
        b=GazeboPoseBackend(chess.Board())
        with self.assertRaises(RuntimeError): b.set_pose('white_pawn_e2',(0,0,0))
    def test_stale_plan(self):
        s=Session(); p=s.plan('e2e4'); self.apply(s,'d2d4')
        with self.assertRaises(CommandError): s.commit(p)

if __name__=='__main__': unittest.main()
