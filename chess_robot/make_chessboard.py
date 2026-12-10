#!/usr/bin/env python3
"""Gazebo용 체스판 모델(SDF)과 설정 파일(board_config.json)을 만든다.

좌표 약속 (world = 로봇 바닥 기준, 단위 m)
  - 로봇은 +x 방향을 바라본다. joint1(허리) 축은 (x=-0.01125, y=0).
  - 베이스판은 x = -0.06 ~ +0.06, y = -0.075 ~ +0.075, 두께 약 1.25cm.
  - 체스판은 베이스판 앞쪽(+x)에 놓인다.
  - 칸 이름 약속은 board.py 참고: 1랭크가 로봇 쪽, a파일이 로봇 왼쪽(+y).
    로봇을 아래에 두고 위에서 내려다보면 보통 체스판처럼 읽힘.

사용 예
  python3 make_chessboard.py --n 5 --size 0.15
  python3 make_chessboard.py --size 0.16          # 8x8
"""
import argparse
import json
import math
from pathlib import Path

from board import CONVENTION, square_center

# ---- 설계도(URDF/메시)에서 읽은 값 ----
JOINT1_X = -0.01125            # 허리 회전축 x
BASE_FRONT_X = 0.06            # 베이스판 앞쪽 끝 x
SHOULDER_Z = 0.034 + 0.0635    # joint2 높이 = 0.0975
ARM_MAX = math.hypot(0.0415, 0.11315) + 0.162   # 어깨~손목 최대 0.2825
WRIST_TO_TIP = 0.0287 + 0.09193                  # joint4 ~ end_effector 0.1206

DARK = '0.36 0.22 0.12 1'
LIGHT = '0.93 0.85 0.70 1'
FRAME = '0.25 0.15 0.08 1'


def files_ranks():
    return 'abcdefgh', '12345678'


def box_visual(name, x, y, z, sx, sy, sz, rgba):
    return f"""      <visual name="{name}">
        <pose>{x:.5f} {y:.5f} {z:.5f} 0 0 0</pose>
        <geometry><box><size>{sx:.5f} {sy:.5f} {sz:.5f}</size></box></geometry>
        <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
      </visual>
"""


def build_sdf(cfg):
    L, s, t, b, n = cfg['size'], cfg['square'], cfg['thickness'], cfg['border'], cfg['n']
    outer = L + 2 * b
    skin = 0.0005                      # 칸 무늬 두께 (몸통 위에 얹음)
    body_t = t - skin
    # 모델 원점 = 체스판 중심의 바닥 (spawn 할 때 x = center_x 로 둔다)
    parts = [box_visual('body', 0, 0, body_t / 2, outer, outer, body_t, FRAME)]
    for f in range(n):
        for r in range(n):
            x = -L / 2 + (r + 0.5) * s                      # 랭크: 로봇에서 멀어지는 방향
            y = L / 2 - (f + 0.5) * s                       # 파일: a가 로봇 왼쪽
            rgba = DARK if (f + r) % 2 == 0 else LIGHT     # a1 = 어두운 칸
            name = 'abcdefgh'[f] + str(r + 1)
            parts.append(box_visual(name, x, y, body_t + skin / 2, s, s, skin, rgba))
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="chessboard">
    <static>true</static>
    <link name="board">
      <collision name="collision">
        <pose>0 0 {t / 2:.5f} 0 0 0</pose>
        <geometry><box><size>{outer:.5f} {outer:.5f} {t:.5f}</size></box></geometry>
      </collision>
{''.join(parts)}    </link>
  </model>
</sdf>
"""


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--n', type=int, default=8, help='한 줄의 칸 수 (8 = 체스판, 5 = 5x5 판)')
    p.add_argument('--size', type=float, default=0.25, help='칸 부분 한 변 길이(m)')
    p.add_argument('--border', type=float, default=0.0, help='칸 바깥 테두리 폭(m)')
    p.add_argument('--thickness', type=float, default=0.01, help='판 두께(m)')
    p.add_argument('--gap', type=float, default=0.005, help='베이스판 앞끝 ~ 체스판 바깥끝 거리(m)')
    p.add_argument('--grip-height', type=float, default=0.02, help='말을 잡는 높이(판 윗면 기준, m)')
    p.add_argument('--out', default='.', help='저장 폴더')
    a = p.parse_args()

    outer = a.size + 2 * a.border
    near_x = BASE_FRONT_X + a.gap                  # 체스판 바깥 테두리 앞쪽 끝
    cfg = {
        'n': a.n, 'size': a.size, 'square': a.size / a.n, 'border': a.border,
        'thickness': a.thickness, 'gap': a.gap,
        'center_x': near_x + outer / 2, 'center_y': 0.0,
        'play_x0': near_x + a.border,              # a파일 쪽 칸 시작 x
        'top_z': a.thickness,
        'convention': CONVENTION,
    }

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'chessboard.sdf').write_text(build_sdf(cfg))
    (out / 'board_config.json').write_text(json.dumps(cfg, indent=2))

    # ---- 간이 도달 추정 (위에서 수직으로 집는 경우) ----
    wrist_z = a.thickness + a.grip_height + WRIST_TO_TIP
    dz = wrist_z - SHOULDER_Z
    reach = math.sqrt(ARM_MAX ** 2 - dz ** 2)      # 팔을 끝까지 쭉 편 경우
    safe = reach - 0.02                            # 쭉 펴면 불안정 → 2cm 여유

    print(f"저장: {out/'chessboard.sdf'}, {out/'board_config.json'}")
    print(f"{a.n}x{a.n} 판 중심 x = {cfg['center_x']:.4f} m, 칸 한 변 = {cfg['square']*100:.2f} cm\n")
    print("[spawn 명령]")
    print(f"ros2 run ros_gz_sim create -file {(out/'chessboard.sdf').resolve()} "
          f"-name chessboard -x {cfg['center_x']:.4f} -y 0 -z 0\n")
    print(f"[간이 추정] 위에서 집을 때 최대 수평 거리 ≈ {reach*100:.1f} cm (여유 두면 {safe*100:.1f} cm)")
    ok_full = ok_safe = 0
    for f in 'abcdefgh'[:a.n]:
        for r in range(1, a.n + 1):
            x, y, _ = square_center(cfg, f'{f}{r}')
            d = math.hypot(x - JOINT1_X, y)
            ok_full += d <= reach
            ok_safe += d <= safe
    last = 'abcdefgh'[a.n - 1]
    for sq in ['a1', f'{last}1', f'{last}{a.n}']:
        x, y, _ = square_center(cfg, sq)
        print(f"  {sq}: 허리축에서 {math.hypot(x - JOINT1_X, y)*100:.1f} cm")
    print(f"  {a.n*a.n}칸 중 닿는 칸: {ok_full}개 (여유 기준 {ok_safe}개)  ※ 정확한 지도는 move_arm.py map")


if __name__ == '__main__':
    main()
