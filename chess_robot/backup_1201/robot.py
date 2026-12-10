#!/usr/bin/env python3
"""OMX-F 팔로 폰을 집어서 옮기는 동작 (ROS 2 액션 사용).

직접 실행해서 시험할 수 있다 (컨테이너 안, Gazebo 켜진 상태):
  python3 robot.py gripper open        # 그리퍼 열기
  python3 robot.py gripper close       # 그리퍼 닫기
  python3 robot.py pick b1             # b1 에서 집어 올리기만
  python3 robot.py move b1 b3          # b1 → b3 로 옮기기
  python3 robot.py home                # 기본 자세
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
        self.joints([[0.0] * 5], T_TRAVEL)

    # ---- 칸 기준 좌표 ----
    def _points(self, square):
        x, y, top = square_center(self.cfg, square)
        hover = (x, y, top + self.pawn_h + CLEARANCE)
        grasp = (x, y, top + GRASP_ABOVE)
        return hover, grasp

    def pick(self, square):
        hover, grasp = self._points(square)
        self.gripper(GRIP_OPEN)
        self.goto(hover)
        self.line(hover, grasp, T_VERTICAL)
        self.gripper(GRIP_CLOSE)
        self.line(grasp, hover, T_VERTICAL)
        return hover

    def place(self, square, start):
        hover, grasp = self._points(square)
        self.line(start, hover, T_TRAVEL)
        self.line(hover, (grasp[0], grasp[1], grasp[2] + 0.002), T_VERTICAL)
        self.gripper(GRIP_OPEN)
        self.line(grasp, hover, T_VERTICAL)

    def move(self, src, dst):
        print(f'  {src} 집기...')
        start = self.pick(src)
        print(f'  {dst} 에 놓기...')
        self.place(dst, start)
        self.home()


def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest='cmd', required=True)
    g = sub.add_parser('gripper'); g.add_argument('state', choices=['open', 'close'])
    pk = sub.add_parser('pick'); pk.add_argument('square')
    mv = sub.add_parser('move'); mv.add_argument('src'); mv.add_argument('dst')
    sub.add_parser('home')
    a = p.parse_args()
    r = Robot()
    try:
        if a.cmd == 'gripper':
            r.gripper(GRIP_OPEN if a.state == 'open' else GRIP_CLOSE)
        elif a.cmd == 'pick':
            r.pick(a.square)
        elif a.cmd == 'move':
            r.move(a.src, a.dst)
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
