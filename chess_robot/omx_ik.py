#!/usr/bin/env python3
"""
OMX-F 순기구학(FK) / 역기구학(IK) — ROS 없이 numpy만 사용.

치수 출처: ROBOTIS open_manipulator (jazzy 브랜치)
  open_manipulator_description/urdf/omx_f/omx_f_arm.urdf.xacro, omx_f.urdf.xacro
  joint1 (yaw,  z축)  link0 기준 (-0.01125, 0, 0.034)
  joint2 (pitch,y축)  link1 기준 (0, 0, 0.0635)
  joint3 (pitch,y축)  link2 기준 (0.0415, 0, 0.11315)
  joint4 (pitch,y축)  link3 기준 (0.162, 0, 0)
  joint5 (roll, x축)  link4 기준 (0.0287, 0, 0)
  end_effector_link   link5 기준 (0.09193, -0.0016, 0)
그리퍼: gripper_joint_1 (link5의 z축 회전, SRDF 기준 open=1.0, close=0.0)

로봇 베이스(link0)는 Gazebo world 원점에 있음 (omx_f_gazebo.launch.py: -x 0 -y 0 -z 0).
"수직으로 집기" = end_effector_link의 x축이 정확히 아래(-z)를 향하는 자세.
URDF에는 실제 관절 한계가 ±2π로만 적혀 있어서, 여기서는 기하학적 도달 여부와
'팔이 바닥 아래로 내려가지 않는지'만 검사한다.
"""
import math
import numpy as np

J1 = np.array([-0.01125, 0.0, 0.034])
J2_Z = 0.0635
J3 = np.array([0.0415, 0.0, 0.11315])
J4_X = 0.162
J5_X = 0.0287
EE = np.array([0.09193, -0.0016, 0.0])

A = math.hypot(J3[0], J3[2])            # 어깨(j2) ~ 팔꿈치(j3)  0.1205 m
ALPHA = math.atan2(J3[2], J3[0])         # 그 링크가 기울어진 각도
B = J4_X                                 # 팔꿈치(j3) ~ 손목(j4)  0.162 m
L3 = J5_X + EE[0]                        # 손목(j4) ~ 그리퍼 끝     0.1206 m
SHOULDER_Z = J1[2] + J2_Z                # 0.0975 m
REACH_MARGIN = 0.004                     # 팔을 완전히 펴지 않도록 4 mm 여유

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5"]
HOME = [0.0, -1.57, 1.57, 1.57, 0.0]     # SRDF 'home' 자세


def _rx(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.0]])


def _ry(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1.0]])


def _rz(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def _t(v):
    m = np.eye(4); m[:3, 3] = v
    return m


def fk(q, all_frames=False):
    """q = [j1..j5] -> end_effector_link 4x4 (world). all_frames=True면 관절 위치 목록도 반환"""
    q1, q2, q3, q4, q5 = q
    frames = []
    T = _t(J1) @ _rz(q1); frames.append(T)
    T = T @ _t([0, 0, J2_Z]) @ _ry(q2); frames.append(T)
    T = T @ _t(J3) @ _ry(q3); frames.append(T)
    T = T @ _t([J4_X, 0, 0]) @ _ry(q4); frames.append(T)
    T = T @ _t([J5_X, 0, 0]) @ _rx(q5); frames.append(T)      # link5 (그리퍼 몸통)
    T = T @ _t(EE); frames.append(T)
    return (T, frames) if all_frames else T


def jaw_dir_deg(q):
    """그리퍼가 벌어지고 닫히는 방향(link5의 y축)을 위에서 본 각도[deg], 0 = +x(판 쪽)"""
    _, fr = fk(q, all_frames=True)
    y = fr[4][:3, 1]
    return math.degrees(math.atan2(y[1], y[0]))


class IKError(Exception):
    pass


def _planar(r, z):
    """수직 자세에서 (반경 r, 끝점 높이 z) -> (q2,q3,q4) 후보 목록. 팔꿈치 위쪽 해 먼저"""
    dx, dz = r, z + L3 - SHOULDER_Z          # 어깨 -> 손목 벡터 (손목은 끝점 바로 위 L3)
    d = math.hypot(dx, dz)
    if d > A + B - REACH_MARGIN:
        raise IKError(f"팔 길이 부족 (어깨~손목 {d*100:.1f} cm > 최대 {(A+B-REACH_MARGIN)*100:.1f} cm)")
    if d < abs(A - B) + 0.002:
        raise IKError("로봇에 너무 가까움")
    c = (d * d - A * A - B * B) / (2 * A * B)
    c = max(-1.0, min(1.0, c))
    sols = []
    for sgn in (-1, 1):                      # sgn=-1: 팔꿈치가 위로 꺾인 해
        rel = sgn * math.acos(c)             # (b 링크 각) - (a 링크 각)
        ta = math.atan2(dz, dx) - math.atan2(B * math.sin(rel), A + B * math.cos(rel))
        tb = ta + rel
        q2 = ALPHA - ta
        q3 = -tb - q2
        q4 = math.pi / 2 - q2 - q3
        elbow_z = SHOULDER_Z + A * math.sin(ta)
        sols.append((elbow_z, [q2, q3, q4]))
    sols.sort(key=lambda s: -s[0])
    return [s[1] for s in sols]


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _residual(q, target):
    T = fk(q)
    e_pos = T[:3, 3] - target
    e_dir = T[:3, 0] - np.array([0.0, 0.0, -1.0])    # 그리퍼 축이 아래를 보도록
    return np.concatenate([e_pos, e_dir[:2]])


def ik_down(target, jaw="diagonal", q_hint=None):
    """
    그리퍼 끝(end_effector_link)을 target=(x,y,z)에, 그리퍼 축은 수직 아래로.
    jaw: "diagonal" = 집게가 판의 대각선 방향(45도)으로 닫힘 -> 가로/세로 이웃 기물과 덜 부딪힘
         "radial"   = joint5 = 0 (손목 회전 안 함)
         숫자(deg)  = 위에서 본 집게 방향을 직접 지정
    반환: [q1..q5] (rad).  도달 불가면 IKError
    """
    target = np.asarray(target, dtype=float)
    x, y, z = target
    q1 = math.atan2(y - J1[1], x - J1[0])
    r = math.hypot(x - J1[0], y - J1[1])
    best = None
    for q234 in _planar(r, z):
        q = np.array([q1, *q234, 0.0])
        # joint5 (손목 회전)으로 집게 방향 맞추기
        if jaw != "radial":
            want = 45.0 if jaw == "diagonal" else float(jaw)
            base = jaw_dir_deg(q)
            q_probe = q.copy(); q_probe[4] = 0.01
            sgn = 1.0 if _wrap(math.radians(jaw_dir_deg(q_probe) - base)) > 0 else -1.0
            period = 90.0 if jaw == "diagonal" else 180.0  # 집게는 180도 대칭, 대각선은 90도마다
            delta = (want - base + period / 2) % period - period / 2
            cands = [sgn * math.radians(delta + k * period) for k in (-2, -1, 0, 1, 2)]
            ref = q_hint[4] if q_hint is not None else 0.0   # 경로 중 손목이 갑자기 90도 도는 것 방지
            q[4] = min((c for c in cands if abs(c) <= math.pi), key=lambda c: abs(c - ref))
        # 집게 끝 1.6 mm 옆 오프셋 등 보정 (뉴턴법 몇 번)
        for _ in range(20):
            e = _residual(q, target)
            if np.linalg.norm(e) < 1e-7:
                break
            J = np.zeros((5, 4))
            for i in range(4):
                dq = np.zeros(5); dq[i] = 1e-6
                J[:, i] = (_residual(q + dq, target) - e) / 1e-6
            q[:4] -= np.linalg.lstsq(J, e, rcond=None)[0]
        e = _residual(q, target)
        if np.linalg.norm(e[:3]) > 5e-4 or np.linalg.norm(e[3:]) > 1e-3:
            continue
        q = np.array([_wrap(v) for v in q])
        _, fr = fk(q, all_frames=True)
        if min(f[2, 3] for f in fr[1:]) < 0.0:          # 관절이 바닥 아래로 가면 안 됨
            continue
        if best is None:
            best = q
    if best is None:
        raise IKError("수직 자세로 그 위치에 갈 수 없음")
    return [float(v) for v in best]


def max_down_z(x, y, z_cap=0.30):
    """그 (x,y)에서 수직 자세로 올라갈 수 있는 가장 높은 끝점 높이 (대략, 1 mm 단위)"""
    lo, hi = None, z_cap
    z = 0.0
    while z <= z_cap:
        try:
            ik_down((x, y, z), jaw="radial"); lo = z
        except IKError:
            if lo is not None:
                break
        z += 0.002
    return lo


if __name__ == "__main__":
    # 자체 확인: SRDF home 자세 FK, IK 왕복 오차
    T = fk(HOME)
    print("home 끝점:", np.round(T[:3, 3], 4), "그리퍼 축:", np.round(T[:3, 0], 3))
    for p in [(0.15, 0.0, 0.03), (0.25, 0.077, 0.03), (0.09, -0.077, 0.04), (0.05, 0.12, 0.03)]:
        q = ik_down(p)
        err = np.linalg.norm(fk(q)[:3, 3] - p)
        print(p, "->", [round(v, 3) for v in q], f"오차 {err*1000:.3f} mm, 집게 방향 {jaw_dir_deg(q):.1f}도")
