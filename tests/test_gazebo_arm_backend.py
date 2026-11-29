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


class GazeboArmCommandTests(unittest.TestCase):
    def run_command(self, command, returncode=0):
        with tempfile.TemporaryDirectory() as directory:
            log = Path(directory) / 'session.jsonl'
            argv = ['chess_robot', '--backend', 'gazebo-arm',
                    '--log', str(log), '--command', command]
            result = subprocess.CompletedProcess(['bash'], returncode)
            with patch('sys.argv', argv), patch('chess_robot.backends.subprocess.run',
                                                return_value=result) as execute:
                with contextlib.redirect_stdout(io.StringIO()):
                    code = main()
                record = json.loads(log.read_text(encoding='utf-8'))
                return code, record, execute.call_count

    def test_korean_command_commits_only_after_success(self):
        code, record, calls = self.run_command('e2 폰을 e4로 옮겨')
        board = chess.Board()
        board.push_uci('e2e4')
        self.assertEqual((code, calls, record['status'], record['fen']),
                         (0, 1, 'committed', board.fen()))
        self.assertEqual(record['verification'], 'gazebo-placement-after-retreat')

    def test_failed_motion_preserves_initial_fen(self):
        code, record, calls = self.run_command('e2e4', returncode=1)
        self.assertEqual((code, calls, record['status'], record['fen']),
                         (1, 1, 'blocked', chess.STARTING_FEN))
        self.assertNotIn('verification', record)

    def test_unsupported_legal_move_does_not_start_arm(self):
        code, record, calls = self.run_command('d2d4')
        self.assertEqual((code, calls, record['status'], record['fen']),
                         (1, 0, 'rejected', chess.STARTING_FEN))
