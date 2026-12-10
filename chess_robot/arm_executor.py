#!/usr/bin/env python3
"""
motion.py 세그먼트 실행기.
  RosExecutor : ROS 2 액션으로 Gazebo(또는 실제) OMX-F 를 움직임
                 /arm_controller/follow_joint_trajectory  (control_msgs/FollowJointTrajectory)
                 /gripper_controller/gripper_cmd           (control_msgs/GripperCommand)
                 액션 이름은 open_manipulator_bringup / moveit_config(omx_f) 설정 기준
  DryRunExecutor : ROS 없이 관절값만 출력 (계획 확인용)

carry 모드 (시뮬레이션에서 기물을 어떻게 옮길지)
  teleport : 집게를 닫는 순간 기물을 화면 밖으로 치우고, 놓는 순간 목적 칸에 다시 놓음 (기본, 확실함)
  physics  : 순간이동 없이 실제 물리로 집기 시도. 놓은 뒤 칸 중심으로 위치만 보정(snap)
"""
import time

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]


def _fmt(q):
    return "[" + ", ".join(f"{v:+.3f}" for v in q) + "]"


class DryRunExecutor:
    def __init__(self, verbose=True):
        self.verbose = verbose

    def go_joints(self, q, sec=4.0):
        print(f"   [dry-run] 관절 이동 {_fmt(q)} ({sec:.1f}s)")
        return True

    def run(self, segs, world=None, layout=None, carry="teleport"):
        for s in segs:
            if s[0] == "traj":
                pts = s[1]
                if self.verbose:
                    print(f"   [팔] {s[2]:<18} {len(pts):3d}점 {pts[-1][1]:5.2f}s  끝 관절 {_fmt(pts[-1][0])}")
            elif s[0] == "grip":
                print(f"   [집게] {s[2]} ({s[1]:.2f})")
            elif s[0] == "say":
                print("   " + s[1])
            elif s[0] == "wait":
                print("   [사람] " + s[1])
            elif s[0] in ("gz_park", "gz_place", "gz_promote") and self.verbose:
                print(f"   [시뮬] {s[0]} {s[1]}")
        return True

    def close(self):
        pass


class RosExecutor:
    def __init__(self, timeout=10.0):
        import rclpy
        from rclpy.action import ActionClient
        from control_msgs.action import FollowJointTrajectory, GripperCommand
        from sensor_msgs.msg import JointState
        self.rclpy = rclpy
        self.FJT, self.GC = FollowJointTrajectory, GripperCommand
        rclpy.init()
        self.node = rclpy.create_node("chess_robot")
        self.arm = ActionClient(self.node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip = ActionClient(self.node, GripperCommand, "/gripper_controller/gripper_cmd")
        self.q_now = None
        self.grip_time = 0.0          # 집게 여닫는 데 걸리는 시간 [s] (0 = 모터 기본 속도)
        self.g_now = None             # 지금 집게 위치 (joint_states)
        self.g_last = None            # 마지막으로 보낸 집게 위치
        self.q4_offset = 0.0          # 손목(joint4, 14번) 조립 각도 보정 [rad] — 명령에 더하고, 읽을 때 뺌
        self.node.create_subscription(JointState, "/joint_states", self._js, 10)
        if not self.arm.wait_for_server(timeout_sec=timeout):
            raise RuntimeError("arm_controller 액션 서버가 없습니다. Gazebo + 컨트롤러가 켜져 있나요?")
        if not self.grip.wait_for_server(timeout_sec=timeout):
            raise RuntimeError("gripper_controller 액션 서버가 없습니다.")

    def _js(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if "gripper_joint_1" in pos:
            self.g_now = pos["gripper_joint_1"]
        if all(j in pos for j in ARM_JOINTS):
            self.q_now = [pos[j] for j in ARM_JOINTS]
            self.q_now[3] -= self.q4_offset

    def _wait(self, fut, timeout):
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        return fut.done()

    def _send_traj(self, pts):
        from trajectory_msgs.msg import JointTrajectoryPoint
        from builtin_interfaces.msg import Duration
        goal = self.FJT.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        for q, t in pts:
            p = JointTrajectoryPoint()
            p.positions = [float(v) for v in q]
            p.positions[3] += float(self.q4_offset)
            p.time_from_start = Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))
            goal.trajectory.points.append(p)
        f = self.arm.send_goal_async(goal)
        if not self._wait(f, 5.0) or not f.result().accepted:
            print("   !! 팔 궤적이 거부되었습니다.")
            return False
        rf = f.result().get_result_async()
        if not self._wait(rf, pts[-1][1] + 10.0):
            print("   !! 팔 동작이 시간 안에 끝나지 않았습니다.")
            return False
        res = rf.result().result
        if res.error_code != 0:
            print(f"   !! 팔 동작 실패 (error_code {res.error_code}) {res.error_string}")
            return False
        return True

    def _send_grip(self, pos):
        start = self.g_last if self.g_last is not None else self.g_now
        self.g_last = float(pos)
        if self.grip_time > 0 and start is not None and abs(pos - start) > 0.02:
            # 천천히: 0.1초마다 조금씩 목표를 옮겨 보냄 (앞 목표는 새 목표가 대신함)
            n = max(2, int(round(self.grip_time / 0.1)))
            for k in range(1, n):
                g = self.GC.Goal()
                g.command.position = float(start + (pos - start) * k / n)
                g.command.max_effort = 10.0
                self.grip.send_goal_async(g)
                end = time.time() + self.grip_time / n
                while time.time() < end:
                    self.rclpy.spin_once(self.node, timeout_sec=0.02)
        goal = self.GC.Goal()
        goal.command.position = float(pos)
        goal.command.max_effort = 10.0
        f = self.grip.send_goal_async(goal)
        if not self._wait(f, 5.0) or not f.result().accepted:
            print("   !! 집게 명령이 거부되었습니다.")
            return False
        rf = f.result().get_result_async()
        self._wait(rf, 4.0)          # 기물에 막혀 멈춘(stalled) 경우도 정상으로 보고 진행
        return True

    def go_joints(self, q, sec=4.0):
        return self._send_traj([(q, sec)])

    def current_q(self, timeout=3.0):
        end = time.time() + timeout
        while self.q_now is None and time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        return self.q_now

    def run(self, segs, world=None, layout=None, carry="teleport"):
        for s in segs:
            kind = s[0]
            if kind == "traj":
                print(f"   [팔] {s[2]}")
                if not self._send_traj(s[1]):
                    return False
            elif kind == "grip":
                if not self._send_grip(s[1]):
                    return False
                time.sleep(0.3)
            elif kind == "say":
                print("   " + s[1])
            elif kind == "wait":
                input("   [사람] " + s[1] + " — 다 했으면 엔터 > ")
            elif world is None:
                continue
            elif kind == "gz_park" and carry == "teleport":
                world.park(s[1])
            elif kind == "gz_place":
                world.set_pose(s[1], s[2])          # teleport: 다시 나타나기 / physics: 칸 중심으로 보정
            elif kind == "gz_promote":
                _, pawn, pawn_xyz, new_piece, new_model, place = s
                if not world.promote(layout, pawn, pawn_xyz, new_piece, new_model, place):
                    print("   !! 승격 기물 생성 실패 (ros_gz_sim create)")
        return True

    def close(self):
        try:
            self.node.destroy_node()
            self.rclpy.shutdown()
        except Exception:
            pass
