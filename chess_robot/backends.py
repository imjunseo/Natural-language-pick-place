"""Execution backends for memory and Gazebo chess sessions."""
import json
import re
import subprocess
import sys
import time
from pathlib import Path
import chess
from .core import CommandError

ROOT = Path(__file__).resolve().parents[1]
COORDS = json.loads((ROOT / 'sim/square_centers.json').read_text())

class MemoryBackend:
    label = 'memory-reference'
    def __init__(self, board):
        self.board = board.copy()
    def execute(self, plan):
        self.board.push_uci(plan['uci'])
    def verify(self, plan):
        return self.board.fen() == plan['after_fen']

class GazeboPoseBackend:
    label = 'gazebo-pose-test-NO-ARM'
    def __init__(self, board):
        if board.fen() != chess.STARTING_FEN:
            raise ValueError('Gazebo 경로는 새로 시작한 초기 배치 장면만 지원합니다.')
        self.captured = 0
    def set_pose(self, name, xyz):
        req = f'name: "{name}", position: {{x: {xyz[0]}, y: {xyz[1]}, z: {xyz[2]}}}, orientation: {{w: 1}}'
        result = subprocess.run(['gz','service','-s','/world/chess_world/set_pose',
            '--reqtype','gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','5000','--req',req],
            capture_output=True, text=True, timeout=8)
        if result.returncode or not re.search(r'data:\s*true\b', result.stdout):
            raise RuntimeError('Gazebo 위치 변경 응답 실패: ' + result.stdout + result.stderr)
    def execute(self, plan):
        if 'promotion' in plan:
            raise CommandError('Gazebo 위치 시험에는 승격 기물 교체가 연결되어 있지 않습니다.')
        # Service responses acknowledge commands, not grasp or physical completion.
        for action in plan['transfers']:
            a = COORDS['squares'][action['from']]
            start = (a['x'], a['y'], a['z'])
            if action['to'] == 'capture_bin':
                end = (0.10 + (self.captured % 8)*0.03, 0.22 + (self.captured//8)*0.03, 0.005)
                self.captured += 1
            else:
                b = COORDS['squares'][action['to']]
                end = (b['x'], b['y'], b['z'])
            # Pose animation for integration testing only: no inverse kinematics/contact.
            waypoints = [start, (start[0],start[1],0.10), (end[0],end[1],0.10),end]
            for left,right in zip(waypoints,waypoints[1:]):
                for step in range(1,7):
                    t=step/6
                    self.set_pose(action['entity'], tuple(x+(y-x)*t for x,y in zip(left,right)))
                    time.sleep(0.04)
    def verify(self, plan):
        # Never pretend a service acknowledgement is camera verification.
        return False

TWO_PAWN_FEN = '7k/8/8/8/3p4/8/4P3/K7 w - - 0 1'
PAWN_CAPTURE_FEN = 'rnbqkbnr/ppp1pppp/8/3p4/4P3/8/PPPP1PPP/RNBQKBNR w KQkq - 0 2'
TWO_PAWN_SEQUENCE = ('e2e3', 'd4d3', 'e3e4')

class GazeboArmBackend:
    """Move pawns in the isolated Gazebo contact scenes."""

    label = 'gazebo-arm-e2-e4'

    def __init__(self, board, *, camera_verify=False,two_pawn_test=False,full_board_test=False,pawn_capture_test=False,feature=None):
        if pawn_capture_test and not full_board_test:
            raise ValueError('폰 포획 시험은 전체 보드 전용입니다.')
        initial_fen = PAWN_CAPTURE_FEN if pawn_capture_test else TWO_PAWN_FEN if two_pawn_test else chess.STARTING_FEN
        if feature:
            from .feature_scenes import feature_trial
            initial_fen, _ = feature_trial(feature)
        if board.fen() != initial_fen:
            raise ValueError('물리 팔 시험은 초기 보드 상태만 지원합니다.')
        self.verified_plan = None
        self.camera_verify = camera_verify or full_board_test
        self.full_board_test = full_board_test
        self.two_pawn_test = two_pawn_test
        self.pawn_capture_test = pawn_capture_test
        self.feature = feature
        if full_board_test:
            self.label = 'gazebo-arm-full-board'
        elif two_pawn_test:
            self.label = 'gazebo-arm-two-pawn'

    def execute(self, plan):
        self.verified_plan = None
        if self.feature:
            from .feature_scenes import execute_feature
            execute_feature(self.feature, plan, ROOT)
            self.verified_plan = plan
            return
        if 'promotion' in plan:
            raise CommandError('Gazebo 로봇팔에는 승격 기물 교체가 연결되어 있지 않습니다.')
        moves = {'e2e3': ('white_pawn_e2', 'e2', 'e3'),
                 'e2e4': ('white_pawn_e2', 'e2', 'e4')}
        if self.full_board_test:
            moves = {'e2e4': moves['e2e4']}
        expected = chess.Board()
        if self.pawn_capture_test:
            moves = {'e4d5': ('white_pawn_e4', 'e4', 'd5')}
            expected = chess.Board(PAWN_CAPTURE_FEN)
        if self.two_pawn_test:
            moves = {'e2e3': moves['e2e3'], 'd4d3': ('black_pawn_d4', 'd4', 'd3'),
                     'e3e4': ('white_pawn_e2', 'e3', 'e4')}
            expected = chess.Board(TWO_PAWN_FEN)
            for previous_move in TWO_PAWN_SEQUENCE:
                if previous_move == plan['uci']:
                    break
                expected.push_uci(previous_move)
        move = moves.get(plan['uci'])
        if move is None:
            raise CommandError('이 물리 시험 장면에서 지원하지 않는 이동입니다.')
        entity, source, destination = move
        before = chess.Board(plan['before_fen'])
        expected_fen = expected.fen()
        transfers = [{'entity': entity, 'from': source, 'to': destination}]
        if self.pawn_capture_test:
            transfers.insert(0, {'entity': 'black_pawn_d5', 'from': 'd5', 'to': 'capture_bin'})
        if before.fen() != expected_fen or plan['transfers'] != transfers:
            raise CommandError('이 물리 시험 장면의 이동 순서와 배치가 일치하지 않습니다.')
        # The script returns zero only after the placement and post-retreat checks pass.
        command = ['bash', str(ROOT / 'sim/move_e2_e4.sh'), destination]
        if source == 'e3':
            command.extend(['--from-square', source])
        black_move = entity == 'black_pawn_d4'
        if self.full_board_test:
            from .camera_vision import compact_board_scores, verify_compact_move_camera
            from .demo_reach import check_demo_transfers
            check_demo_transfers(transfers, ROOT / 'runs/original_limited_robot.urdf')
            park = subprocess.run(
                [sys.executable, '-m', 'chess_robot.arm_approach', '--full-board-test', '--camera-park',
                 '--urdf', 'runs/original_limited_robot.urdf', '--execute'], cwd=ROOT)
            if park.returncode:
                raise RuntimeError('전체 배치 카메라 촬영 자세로 이동하지 못했습니다.')
            before_scores = compact_board_scores()
            verify_compact_move_camera(before_scores, source, destination)
            if self.pawn_capture_test:
                if before_scores[destination]['black_fraction'] <= .18:
                    raise RuntimeError('카메라에서 d5의 포획 대상 흑 폰을 확인하지 못했습니다.')
                command.append('--pawn-capture-test')
            command.extend(['--full-board-test', '--camera-clear'])
        elif self.camera_verify:
            from .camera_vision import verify_dark_pawn_transfer, verify_test_pawn_camera
            print('가상 카메라로 출발 위치 확인 중', flush=True)
            before_scores = verify_test_pawn_camera('e3' if black_move else source)
            command.append('--camera-clear')
        result = subprocess.run(command, cwd=ROOT)
        if result.returncode:
            raise RuntimeError(f'Gazebo 파지·운반·내려놓기 실패 (종료 코드 {result.returncode}).')
        if self.full_board_test:
            verify_compact_move_camera(before_scores, source, destination, compact_board_scores())
        elif self.camera_verify:
            print('가상 카메라로 도착 위치 확인 중', flush=True)
            after_scores = verify_test_pawn_camera('e3' if black_move else destination)
            if black_move:
                verify_dark_pawn_transfer(before_scores, after_scores, source, destination)
        self.verified_plan = plan

    def verify(self, plan):
        return self.verified_plan is not None and self.verified_plan == plan
