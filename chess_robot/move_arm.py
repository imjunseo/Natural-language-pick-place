#!/usr/bin/env python3
"""OMX-F 팔을 좌표(x, y, z)나 체스 칸 이름으로 움직인다. 손끝은 항상 바닥을 향함(위에서 집기).

사용 예 (컨테이너 안, Gazebo가 켜진 상태)
  python3 move_arm.py xyz 0.20 0.0 0.08        # world 좌표(m)로 이동
  python3 move_arm.py square e4                # e4 칸 위 5cm로 이동
  python3 move_arm.py square e4 --above 0.02   # e4 칸 위 2cm로 이동
  python3 move_arm.py home                     # 모든 관절 0도
  python3 move_arm.py map                      # 64칸 도달 가능 지도 출력 (ROS 필요 없음)
  python3 move_arm.py xyz 0.20 0.0 0.08 --dry-run   # 각도만 계산하고 보내지 않음

좌표 약속: world = 로봇 바닥. x = 로봇 앞, y = 로봇 왼쪽, z = 위. 단위 m.
"""
import argparse
import json
import math
from pathlib import Path

from board import load_config, square_center

# ---- 설계도(URDF)에서 읽은 값 ----
J1 = (-0.01125, 0.0)                   # joint1(허리) 축의 x, y
SHOULDER_Z = 0.034 + 0.0635            # joint2(어깨) 높이 0.0975
UA = (0.0415, 0.11315)                 # 위팔 벡터 (앞, 위) - 관절이 0도일 때
L1 = math.hypot(*UA)                   # 위팔 길이 0.1205
A1 = math.atan2(UA[1], UA[0])          # 위팔이 0도일 때 기울기
L2 = 0.162                             # 아래팔 길이 (joint3 ~ joint4)
TIP = 0.0287 + 0.09193                 # 손목(joint4) ~ 손끝(end_effector) 0.1206
TIP_SIDE = -0.0016                     # 손끝이 옆으로 비켜난 거리
JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']



def ik(x, y, z):
    """손끝을 (x, y, z)에 수직 아래 방향으로 두는 관절 각도 [j1..j5]. 안 닿으면 ValueError."""
    X, Y = x - J1[0], y - J1[1]
    rho = math.hypot(X, Y)
    if rho < abs(TIP_SIDE) + 1e-6:
        raise ValueError('허리 축 바로 위라서 계산할 수 없어요')
    r = math.sqrt(rho ** 2 - TIP_SIDE ** 2)               # 팔이 뻗는 평면 안의 수평 거리
    j1 = math.atan2(Y, X) - math.atan2(TIP_SIDE, r)
    # 손끝이 아래를 보므로 손목은 손끝 바로 위 TIP 만큼
    dx, dz = r, (z + TIP) - SHOULDER_Z
    d = math.hypot(dx, dz)
    c = (d ** 2 - L1 ** 2 - L2 ** 2) / (2 * L1 * L2)
    if c > 1 or c < -1:
        raise ValueError(f'닿지 않아요 (어깨~손목 필요 거리 {d*100:.1f}cm, 최대 {(L1+L2)*100:.1f}cm)')
    delta = math.acos(c)                                  # 팔꿈치가 위로 꺾이는 해
    b1 = math.atan2(dz, dx) + math.atan2(L2 * math.sin(delta), L1 + L2 * math.cos(delta))
    b2 = b1 - delta                                       # 아래팔의 절대 기울기
    j2 = A1 - b1
    j3 = -b2 - j2
    j4 = math.pi / 2 + b2                                 # 손끝을 수직 아래로
    return [j1, j2, j3, j4, 0.0]


def fk(q):
    """관절 각도 → 손끝 world 좌표. ik() 검산용."""
    j1, j2, j3, j4, _ = q
    a2, a23, a234 = j2, j2 + j3, j2 + j3 + j4
    r = (UA[0] * math.cos(a2) + UA[1] * math.sin(a2)) + L2 * math.cos(a23) + TIP * math.cos(a234)
    z = SHOULDER_Z + (-UA[0] * math.sin(a2) + UA[1] * math.cos(a2)) - L2 * math.sin(a23) - TIP * math.sin(a234)
    x = J1[0] + r * math.cos(j1) - TIP_SIDE * math.sin(j1)
    y = J1[1] + r * math.sin(j1) + TIP_SIDE * math.cos(j1)
    return x, y, z


def print_map(cfg, above):
    n = cfg.get('n', 8)
    files = 'abcdefgh'[:n]
    print(f'도달 가능 지도 ({n}x{n} 판 {cfg["size"]*100:.0f}cm, 칸 위 {above*100:.0f}cm, 위에서 수직으로)')
    print('  O = 닿음,  . = 안 닿음')
    ok = 0
    for rank in range(n, 0, -1):
        row = []
        for f in files:
            x, y, z = square_center(cfg, f'{f}{rank}')
            try:
                ik(x, y, z + above)
                row.append('O')
                ok += 1
            except ValueError:
                row.append('.')
        print(f' {rank} ' + ' '.join(row))
    print('   ' + ' '.join(files) + '   (아래 1랭크 = 로봇 쪽, 위에서 내려다본 모습)')
    print(f'{n*n}칸 중 {ok}칸')


def send(q, seconds):
    import rclpy
    from builtin_interfaces.msg import Duration
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init()
    node = rclpy.create_node('move_arm')
    pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
    # 받을 사람(arm_controller)이 연결될 때까지 최대 5초 기다림
    for _ in range(50):
        if pub.get_subscription_count() > 0:
            break
        rclpy.spin_once(node, timeout_sec=0.1)
    else:
        print('arm_controller 를 못 찾았어요. Gazebo 와 zenohd 가 켜져 있는지 확인하세요.')
    msg = JointTrajectory()
    msg.joint_names = JOINTS
    pt = JointTrajectoryPoint()
    pt.positions = [float(v) for v in q]
    pt.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
    msg.points = [pt]
    pub.publish(msg)
    rclpy.spin_once(node, timeout_sec=0.5)               # 메시지가 나갈 시간
    node.destroy_node()
    rclpy.shutdown()


def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest='cmd', required=True)
    a = sub.add_parser('xyz'); a.add_argument('x', type=float); a.add_argument('y', type=float); a.add_argument('z', type=float)
    b = sub.add_parser('square'); b.add_argument('name'); b.add_argument('--above', type=float, default=0.05)
    sub.add_parser('home')
    m = sub.add_parser('map'); m.add_argument('--above', type=float, default=0.02)
    for sp in (a, b, sub.choices['home']):
        sp.add_argument('--time', type=float, default=2.0, help='움직이는 데 걸리는 시간(초)')
        sp.add_argument('--dry-run', action='store_true', help='계산만 하고 보내지 않음')
    args = p.parse_args()

    if args.cmd == 'map':
        print_map(load_config(), args.above)
        return
    if args.cmd == 'home':
        q, target = [0.0] * 5, None
    else:
        if args.cmd == 'xyz':
            target = (args.x, args.y, args.z)
        else:
            try:
                x, y, z = square_center(load_config(), args.name)
            except ValueError as e:
                raise SystemExit(str(e))
            target = (x, y, z + args.above)
            print(f'{args.name} 칸 중심 = ({x:.4f}, {y:.4f}), 목표 높이 z = {target[2]:.4f}')
        try:
            q = ik(*target)
        except ValueError as e:
            raise SystemExit(f'목표 {target}: {e}')
        chk = fk(q)
        err = math.dist(chk, target)
        print(f'목표 = ({target[0]:.4f}, {target[1]:.4f}, {target[2]:.4f})  검산 오차 = {err*1000:.2f} mm')
    print('관절 각도(rad) = ' + ', '.join(f'{v:.3f}' for v in q))
    print('관절 각도(deg) = ' + ', '.join(f'{math.degrees(v):.1f}' for v in q))
    if not args.dry_run:
        send(q, args.time)
        print('명령을 보냈어요.')


if __name__ == '__main__':
    main()
