#!/usr/bin/env python3
"""OMX-F 팔로 폰을 집어서 옮기는 동작 (ROS 2 액션 사용).

직접 실행해서 시험할 수 있다 (컨테이너 안, Gazebo 켜진 상태):
  python3 robot.py gripper open        # 그리퍼 열기
  python3 robot.py gripper close       # 그리퍼 닫기
  python3 robot.py pick b1             # b1 에서 집어 올리기만
  python3 robot.py move b1 b3          # b1 → b3 로 옮기기
  python3 robot.py home                # 접힌 자세 = 사진 자세 (판을 안 가림)
  python3 robot.py zero                # 관절 전부 0 ("ㄱ" 자세, Gazebo 켠 직후 모습. 판을 가림)

12/2 바뀐 점: home 이 예전엔 관절 전부 0("ㄱ")이었는데, 그 자세는 카메라에서 판 가운데 줄을 가려서
  SRDF 의 home [0, -90도, 90도, 90도, 0] (접힌 자세)로 바꿈. 판 위를 지날 때 손끝이 낮게 스치지 않도록
  "판 앞 높은 곳(PRE_FOLD)"을 거쳐서 접고 폄.
"""
import argparse
import math
import sys

import move_arm as M
from make_pieces import load_config, pawn_size, square_center

JOINTS = M.JOINTS

# ---- 조정할 수 있는 값 (시뮬레이션 보면서 바꾸기) ----
GRIP_OPEN = 0.25          # rad, 손끝 사이 약 30mm (메시로 추정)
GRIP_CLOSE = 0.12         # rad, 손끝 사이 약 14.5mm → 18mm 폰을 살짝 누름
GRIP_EFFORT = 5.0
GRASP_ABOVE = 0.010       # 집을 때 손끝 기준점(end_effector) 높이 = 판 윗면 + 1cm
CLEARANCE = 0.03          # 이동할 때 폰 꼭대기보다 3cm 위
T_TRAVEL = 2.5            # 칸 사이 이동 시간(초)
T_VERTICAL = 1.5          # 내려가기/올라오기 시간(초)
STEPS = 8                 # 직선 경로를 나누는 점 개수

# ---- 실물 팔 모드 (12/4) ----
# 컨테이너에서 `export CHESS_REAL=1` 하면 느리고 높게 움직임 (진행 기록 6번의 실물 맞추기 계획 시작값).
# chess_cmd.py 도 robot.py 를 가져다 쓰므로 같은 창에서 export 하면 같이 적용됨.
import os
REAL = os.environ.get('CHESS_REAL') == '1'
if REAL:
    T_TRAVEL = 5.0
    T_VERTICAL = 3.0
    CLEARANCE = 0.05
    GRASP_ABOVE = 0.03
    STEPS = 12

FOLD = [0.0, -1.57, 1.57, 1.57, 0.0]      # SRDF home: 팔꿈치 뒤로, 손끝은 로봇 몸 앞(x 3.8cm) 아래로
PRE_FOLD_XYZ = (0.04, 0.0, 0.10)          # 접고 펼 때 거치는 점: 판 앞(x 4cm), 높이 10cm, 손끝 아래
# 계산(12/2): ㄱ→PRE_FOLD 는 판 위에서 손끝이 10.4cm 아래로 안 내려가고, 칸 위 hover→PRE_FOLD 는 7cm 아래로 안 내려감.
#   PRE_FOLD→FOLD 는 판 밖(x ≤ 4.1cm)에서만 움직임. 접힌 자세 손끝 높이 1.8cm (베이스판 윗면 ≈1.25cm, 실제 간섭은 미확인)


class Robot:
    def __init__(self):
        import rclpy
        from rclpy.action import ActionClient
        from control_msgs.action import FollowJointTrajectory, GripperCommand
        self.rclpy = rclpy
        rclpy.init()
        self.node = rclpy.create_node('chess_robot')
        self.FJT, self.GC = FollowJointTrajectory, GripperCommand
        self.arm = ActionClient(self.node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self.node, GripperCommand, '/gripper_controller/gripper_cmd')
        self.cfg = load_config()
        self.pawn_d, self.pawn_h = pawn_size(self.cfg)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()

    # ---- 액션 보내고 끝날 때까지 기다리기 ----
    def _run(self, client, goal, timeout, what):
        if not client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError(f'{what} 액션 서버를 못 찾았어요 (Gazebo, zenohd 켜져 있나요?)')
        fut = client.send_goal_async(goal)
        self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=5.0)
        handle = fut.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f'{what} 명령이 거절됐어요')
        res = handle.get_result_async()
        self.rclpy.spin_until_future_complete(self.node, res, timeout_sec=timeout)
        if res.result() is None:
            raise RuntimeError(f'{what} 이(가) {timeout}초 안에 끝나지 않았어요')
        return res.result().result

    def joints(self, waypoints, total_time):
        """관절 각도 목록을 순서대로 지나가게 함."""
        from trajectory_msgs.msg import JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        goal = self.FJT.Goal()
        goal.trajectory.joint_names = JOINTS
        n = len(waypoints)
        for i, q in enumerate(waypoints, start=1):
            t = total_time * i / n
            pt = JointTrajectoryPoint()
            pt.positions = [float(v) for v in q]
            pt.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            goal.trajectory.points.append(pt)
        r = self._run(self.arm, goal, total_time + 10, '팔')
        if r.error_code != 0:
            raise RuntimeError(f'팔 이동 실패 (error_code={r.error_code}) {r.error_string}')

    def line(self, p0, p1, total_time):
        """손끝을 p0 → p1 직선으로 움직임 (수직 아래 자세 유지)."""
        pts = [tuple(a + (b - a) * k / STEPS for a, b in zip(p0, p1)) for k in range(1, STEPS + 1)]
        self.joints([M.ik(*p) for p in pts], total_time)

    def goto(self, p, total_time=T_TRAVEL):
        self.joints([M.ik(*p)], total_time)

    def gripper(self, position):
        goal = self.GC.Goal()
        goal.command.position = float(position)
        goal.command.max_effort = GRIP_EFFORT
        self._run(self.grip, goal, 10, '그리퍼')     # 말을 잡으면 끝까지 못 닫혀도(stalled) 정상

    def home(self):
        """접힌 자세(사진 자세). 판 앞 높은 곳을 거쳐서 접음."""
        self.joints([M.ik(*PRE_FOLD_XYZ), FOLD], T_TRAVEL + 1.0)

    def zero(self):
        """관절 전부 0 ("ㄱ" 자세)."""
        self.joints([M.ik(*PRE_FOLD_XYZ), [0.0] * 5], T_TRAVEL + 1.0)

    # ---- 칸 기준 좌표 ----
    def _points_xy(self, x, y):
        top = self.cfg['top_z']
        hover = (x, y, top + self.pawn_h + CLEARANCE)
        grasp = (x, y, top + GRASP_ABOVE)
        return hover, grasp

    def _points(self, square):
        x, y, _ = square_center(self.cfg, square)
        return self._points_xy(x, y)

    def pick_xy(self, x, y):
        """(x, y) 에 있는 폰을 집어 올림. 카메라로 찾은 실제 위치를 그대로 씀 (칸 중심이 아니어도 됨)."""
        hover, grasp = self._points_xy(x, y)
        M.ik(*grasp)                                   # 닿는지 먼저 확인 (안 닿으면 ValueError)
        self.gripper(GRIP_OPEN)
        self.joints([M.ik(*PRE_FOLD_XYZ), M.ik(*hover)], T_TRAVEL + 1.0)   # 접힌 자세에서도 안전하게
        self.line(hover, grasp, T_VERTICAL)
        self.gripper(GRIP_CLOSE)
        self.line(grasp, hover, T_VERTICAL)
        return hover

    def pick(self, square):
        x, y, _ = square_center(self.cfg, square)
        return self.pick_xy(x, y)

    def place(self, square, start):
        hover, grasp = self._points(square)
        self.line(start, hover, T_TRAVEL)
        self.line(hover, (grasp[0], grasp[1], grasp[2] + 0.002), T_VERTICAL)
        self.gripper(GRIP_OPEN)
        self.line(grasp, hover, T_VERTICAL)

    def move_xy(self, x, y, dst, label=None):
        """(x, y) 에서 집어 dst 칸 중심에 놓고, 접힌 자세로 돌아감."""
        print(f'  {label or f"({x*100:.1f}, {y*100:.1f})cm"} 에서 집기...')
        start = self.pick_xy(x, y)
        print(f'  {dst} 에 놓기...')
        self.place(dst, start)
        print('  접기...')
        self.home()

    def visit(self, squares, above=None):
        """폰을 집지 않고, 칸들 위를 순서대로 찾아감 → 마지막에 접기.
        above = 판 윗면에서 손끝 기준점까지 높이(m). 없으면 폰 높이 + CLEARANCE (실물 모드 8cm)."""
        top = self.cfg['top_z']
        h = top + (above if above is not None else self.pawn_h + CLEARANCE)
        pts = []
        for sq in squares:
            x, y, _ = square_center(self.cfg, sq)
            p = (x, y, h)
            M.ik(*p)                                   # 닿는지 먼저 전부 확인 (안 닿으면 출발 안 함)
            pts.append((sq, p))
        prev = None
        for sq, p in pts:
            print(f'  {sq} 위로 (x {p[0]*100:.1f}, y {p[1]*100:.1f}, 판 위 {(p[2]-top)*100:.1f}cm)')
            if prev is None:
                self.joints([M.ik(*PRE_FOLD_XYZ), M.ik(*p)], T_TRAVEL + 1.0)   # 접힌 자세에서 안전하게
            else:
                self.line(prev, p, T_TRAVEL)
            prev = p
        print('  접기...')
        self.home()

    def move(self, src, dst):
        x, y, _ = square_center(self.cfg, src)
        self.move_xy(x, y, dst, label=src)


def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest='cmd', required=True)
    g = sub.add_parser('gripper'); g.add_argument('state', help='open | close | 숫자(rad, 예: 0.2)')
    pk = sub.add_parser('pick'); pk.add_argument('square')
    mv = sub.add_parser('move'); mv.add_argument('src'); mv.add_argument('dst')
    vs = sub.add_parser('visit', help='칸 위를 순서대로 찾아가기 (집지 않음). 예: visit a1 e1 c3')
    vs.add_argument('squares', nargs='+')
    vs.add_argument('--above', type=float, default=None, help='판 윗면에서 높이(cm). 기본 = 폰 높이 + CLEARANCE')
    sub.add_parser('home')
    sub.add_parser('zero')
    a = p.parse_args()
    print(f'[{"실물" if REAL else "시뮬"} 모드] T_TRAVEL={T_TRAVEL}s, T_VERTICAL={T_VERTICAL}s, '
          f'CLEARANCE={CLEARANCE*100:.0f}cm, GRASP_ABOVE={GRASP_ABOVE*100:.0f}cm')
    r = Robot()
    try:
        if a.cmd == 'gripper':
            if a.state in ('open', 'close'):
                pos = GRIP_OPEN if a.state == 'open' else GRIP_CLOSE
            else:
                pos = float(a.state)                 # 손끝 틈 재기용: 값 하나씩 넣어 보기
                if not 0.0 <= pos <= 1.0:
                    raise ValueError('그리퍼 값은 0 ~ 1 사이로 넣어 주세요')
            print(f'그리퍼 → {pos}')
            r.gripper(pos)
        elif a.cmd == 'pick':
            r.pick(a.square)
        elif a.cmd == 'move':
            r.move(a.src, a.dst)
        elif a.cmd == 'visit':
            r.visit(a.squares, None if a.above is None else a.above / 100)
        elif a.cmd == 'zero':
            r.zero()
        else:
            r.home()
        print('완료')
    except (RuntimeError, ValueError) as e:
        print('오류:', e)
        sys.exit(1)
    finally:
        r.close()


if __name__ == '__main__':
    main()
