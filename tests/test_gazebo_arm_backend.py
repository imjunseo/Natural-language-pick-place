import contextlib
import io
import json
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import patch

import chess

from chess_robot.__main__ import main
from chess_robot.backends import GazeboArmBackend, TWO_PAWN_FEN, PAWN_CAPTURE_FEN
from chess_robot.core import Session


class GazeboArmCommandTests(unittest.TestCase):
    def run_command(self, command, returncode=0, destination="e4"):
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / 'session.jsonl'
            argv = ['chess_robot', '--backend', 'gazebo-arm',
                    '--log', str(log), '--command', command]
            result = subprocess.CompletedProcess(['bash'], returncode)
            with patch('sys.argv', argv), patch('chess_robot.backends.subprocess.run',
                                                return_value=result) as execute:
                with contextlib.redirect_stdout(io.StringIO()):
                    code = main()
                if execute.called:
                    self.assertEqual(execute.call_args.args[0][-1], destination)
                record = json.loads(log.read_text(encoding='utf-8'))
                return code, record, execute.call_count

    def test_korean_command_commits_only_after_success(self):
        code, record, calls = self.run_command('e2 폰을 e4로 옮겨')
        board = chess.Board()
        board.push_uci('e2e4')
        self.assertEqual((code, calls, record['status'], record['fen']),
                         (0, 1, 'committed', board.fen()))
        self.assertEqual(record['verification'], 'gazebo-placement-after-retreat')

    def test_pawn_capture_runs_both_transfers_before_committing(self):
        before = {'e4': {'white_fraction': .35, 'black_fraction': 0.},
                  'd5': {'white_fraction': 0., 'black_fraction': .35}}
        after = {'e4': {'white_fraction': 0., 'black_fraction': 0.},
                 'd5': {'white_fraction': .35, 'black_fraction': 0.}}
        for returncode, expected in ((0, 'committed'), (1, 'blocked')):
            with self.subTest(returncode=returncode), tempfile.TemporaryDirectory() as directory:
                log = Path(directory) / 'session.jsonl'
                argv = ['chess_robot', '--backend', 'gazebo-arm', '--pawn-capture-test',
                        '--log', str(log), '--command', 'e4 폰으로 d5 폰을 잡아']
                with patch('sys.argv', argv), patch(
                    'chess_robot.camera_vision.compact_board_scores', side_effect=[before, after]
                ), patch('chess_robot.backends.subprocess.run', side_effect=[
                    subprocess.CompletedProcess([], 0), subprocess.CompletedProcess([], returncode)
                ]) as motion, contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(main(), returncode)
                record = json.loads(log.read_text(encoding='utf-8'))
                self.assertEqual(record['status'], expected)
                self.assertEqual(record['plan']['transfers'], [
                    {'entity': 'black_pawn_d5', 'from': 'd5', 'to': 'capture_bin'},
                    {'entity': 'white_pawn_e4', 'from': 'e4', 'to': 'd5'},
                ])
                self.assertIn('--pawn-capture-test', motion.call_args.args[0])
                board = chess.Board(PAWN_CAPTURE_FEN)
                if not returncode:
                    board.push_uci('e4d5')
                self.assertEqual(record['fen'], board.fen())

    def test_e3_command_passes_destination_and_commits(self):
        code, record, calls = self.run_command('e2 폰을 e3로 옮겨', destination='e3')
        board = chess.Board()
        board.push_uci('e2e3')
        self.assertEqual((code, calls, record['status'], record['fen']),
                         (0, 1, 'committed', board.fen()))

    def test_failed_motion_preserves_initial_fen(self):
        code, record, calls = self.run_command('e2e4', returncode=1)
        self.assertEqual((code, calls, record['status'], record['fen']),
                         (1, 1, 'blocked', chess.STARTING_FEN))
        self.assertNotIn('verification', record)

    def test_unsupported_legal_move_does_not_start_arm(self):
        code, record, calls = self.run_command('d2d4')
        self.assertEqual((code, calls, record['status'], record['fen']),
                         (1, 0, 'rejected', chess.STARTING_FEN))

    def test_camera_failure_after_motion_does_not_verify_plan(self):
        session = Session()
        plan = session.plan('e2e3')
        backend = GazeboArmBackend(session.board, camera_verify=True)
        with patch('chess_robot.camera_vision.verify_test_pawn_camera',
                   side_effect=[None, RuntimeError('frame mismatch')]) as observe, patch(
                       'chess_robot.backends.subprocess.run',
                       return_value=subprocess.CompletedProcess(['bash'], 0)) as motion:
            with contextlib.redirect_stdout(io.StringIO()), self.assertRaisesRegex(RuntimeError, 'frame mismatch'):
                backend.execute(plan)
        self.assertEqual([call.args for call in observe.call_args_list], [('e2',), ('e3',)])
        self.assertEqual(motion.call_args.args[0][-2:], ['e3', '--camera-clear'])
        self.assertFalse(backend.verify(plan))

    def test_two_pawn_session_commits_in_order(self):
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / 'session.jsonl'
            argv = ['chess_robot', '--backend', 'gazebo-arm', '--two-pawn-test',
                    '--log', str(log), '--command', 'e2e3', '--command', 'd4d3']
            with patch('sys.argv', argv), patch('chess_robot.backends.subprocess.run',
                    return_value=subprocess.CompletedProcess(['bash'], 0)) as motion:
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(main(), 0)
            self.assertEqual([call.args[0][-1] for call in motion.call_args_list], ['e3', 'd3'])
            board = chess.Board(TWO_PAWN_FEN)
            records = [json.loads(line) for line in log.read_text().splitlines()]
            for move, record in zip(('e2e3', 'd4d3'), records, strict=True):
                board.push_uci(move)
                self.assertEqual((record['status'], record['fen']), ('committed', board.fen()))

    def test_two_pawn_camera_checks_black_transfer_before_committing(self):
        before = {'d4': {'black_fraction': .45}, 'd3': {'black_fraction': .06}}
        moved = {'d4': {'black_fraction': .06}, 'd3': {'black_fraction': .45}}
        for after, expected_status in ((moved, 'committed'), (before, 'blocked')):
            with self.subTest(status=expected_status), tempfile.TemporaryDirectory() as directory:
                log = Path(directory) / 'session.jsonl'
                argv = ['chess_robot', '--backend', 'gazebo-arm', '--two-pawn-test',
                        '--camera-verify', '--log', str(log), '--command', 'e2e3',
                        '--command', 'd4d3', '--command', 'e3e4']
                with patch('sys.argv', argv), patch(
                    'chess_robot.camera_vision.verify_test_pawn_camera',
                    side_effect=[None, None, before, after, None, None],
                ) as observe, patch(
                    'chess_robot.backends.subprocess.run',
                    return_value=subprocess.CompletedProcess(['bash'], 0),
                ) as motion, contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(main(), int(expected_status == 'blocked'))
                records = [json.loads(line) for line in log.read_text().splitlines()]
                expected_frames = [('e2',), ('e3',), ('e3',), ('e3',)]
                expected_motion = [['e3', '--camera-clear'], ['d3', '--camera-clear']]
                expected_records = ['committed', expected_status]
                if expected_status == 'committed':
                    expected_frames += [('e3',), ('e4',)]
                    expected_motion.append(['e4', '--from-square', 'e3', '--camera-clear'])
                    expected_records.append('committed')
                self.assertEqual([call.args for call in observe.call_args_list], expected_frames)
                self.assertEqual([call.args[0][2:] for call in motion.call_args_list], expected_motion)
                self.assertEqual([r['status'] for r in records], expected_records)
                board = chess.Board(TWO_PAWN_FEN)
                board.push_uci('e2e3')
                if expected_status == 'committed':
                    board.push_uci('d4d3')
                    board.push_uci('e3e4')
                    self.assertEqual(records[-1]['plan']['transfers'][0]['entity'], 'white_pawn_e2')
                self.assertEqual(records[-1]['fen'], board.fen())

    def test_full_board_camera_blocks_changed_neighbor(self):
        session = Session()
        plan = session.plan('e2e4')
        backend = GazeboArmBackend(session.board, full_board_test=True)
        blank = {'white_fraction': .01, 'black_fraction': .02}
        white = {'white_fraction': .70, 'black_fraction': .02}
        before = {'e2': white, 'e4': blank, 'd2': white}
        for neighbor, accepted in ((white, True), (blank, False)):
            with self.subTest(accepted=accepted), patch(
                'chess_robot.camera_vision.compact_board_scores',
                side_effect=[before, {'e2': blank, 'e4': white, 'd2': neighbor}],
            ), patch('chess_robot.backends.subprocess.run',
                     return_value=subprocess.CompletedProcess([], 0)) as motion:
                if accepted:
                    backend.execute(plan)
                else:
                    with self.assertRaisesRegex(RuntimeError, 'd2'):
                        backend.execute(plan)
                self.assertEqual(backend.verify(plan), accepted)
                self.assertIn('--camera-park', motion.call_args_list[0].args[0])
                self.assertEqual(motion.call_args.args[0][-3:],
                                 ['e4', '--full-board-test', '--camera-clear'])
