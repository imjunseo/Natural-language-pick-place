#!/usr/bin/env python3
"""Gazebo에 폰(원기둥)을 놓거나 치운다. 흰 폰 1개, 검은 폰 1개.

사용 예 (컨테이너 안, Gazebo와 판이 떠 있는 상태)
  python3 make_pieces.py put b1 white      # b1 칸에 흰 폰
  python3 make_pieces.py put d4 black      # d4 칸에 검은 폰
  python3 make_pieces.py show              # 지금 기록된 위치 보기
  python3 make_pieces.py clear             # 폰 모두 치우기
  python3 make_pieces.py put b1 white --dry-run   # 보낼 명령만 출력
  python3 make_pieces.py put c3 white --dx 8 --dy -5   # 칸 중심에서 x +8mm, y -5mm 비켜 놓기
                                                       # (사람이 대충 놓은 상황 흉내. 카메라 시험용)

폰 위치는 game_state.json 에 기록되고, chess_cmd.py 가 이 파일을 읽고 고친다.
"""
import argparse
import json
import os
import subprocess
from pathlib import Path

from board import load_config, parse_square, square_center  # noqa: F401 (다른 스크립트가 여기서 가져다 씀)

HERE = Path(__file__).resolve().parent
STATE = HERE / 'game_state.json'
SDF_DIR = HERE / 'pieces'
WORLD = 'empty'                                  # empty_world.sdf 안의 세계 이름
COLORS = {'white': '0.95 0.95 0.92 1', 'black': '0.12 0.12 0.12 1'}

PAWN_DIAMETER_RATIO = 0.6                        # 폰 지름 = 칸 한 변 x 0.6
PAWN_HEIGHT = 0.03                               # 폰 높이 3cm
PAWN_MASS = 0.02                                 # 20g


def pawn_size(cfg):
    return cfg['square'] * PAWN_DIAMETER_RATIO, PAWN_HEIGHT


def load_state():
    return json.loads(STATE.read_text()) if STATE.exists() else {}


def save_state(state):
    STATE.write_text(json.dumps(state, indent=2))


def pawn_sdf(color, diameter, height, mass):
    r = diameter / 2
    ixx = mass * (3 * r ** 2 + height ** 2) / 12
    izz = mass * r ** 2 / 2
    rgba = COLORS[color]
    return f"""<?xml version="1.0"?>
<sdf version="1.10">
  <model name="{color}_pawn">
    <link name="body">
      <pose>0 0 {height / 2:.5f} 0 0 0</pose>
      <inertial>
        <mass>{mass}</mass>
        <inertia><ixx>{ixx:.3e}</ixx><iyy>{ixx:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>
      <collision name="collision">
        <geometry><cylinder><radius>{r:.5f}</radius><length>{height:.5f}</length></cylinder></geometry>
        <surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface>
      </collision>
      <visual name="visual">
        <geometry><cylinder><radius>{r:.5f}</radius><length>{height:.5f}</length></cylinder></geometry>
        <material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>
"""


def gz_service(service, reqtype, req, dry=False):
    cmd = ['gz', 'service', '-s', f'/world/{WORLD}/{service}', '--reqtype', reqtype,
           '--reptype', 'gz.msgs.Boolean', '--timeout', '3000', '--req', req]
    if dry:
        print(' '.join(cmd[:-1]) + f" '{req}'")
        return True
    env = dict(os.environ)
    env.setdefault('GZ_IP', '127.0.0.1')          # Gazebo 와 같은 주소를 써야 서로 찾음
    res = subprocess.run(cmd, env=env, capture_output=True, text=True)
    ok = 'true' in res.stdout
    if not ok:
        print('  gz 실패:', (res.stdout + res.stderr).strip() or '응답 없음 (Gazebo가 켜져 있나요? GZ_IP 확인)')
    return ok


def remove_pawn(color, dry=False):
    return gz_service('remove', 'gz.msgs.Entity', f'name: "{color}_pawn" type: MODEL', dry)


def teleport_pawn(cfg, color, square, dry=False):
    """시뮬레이션 보조: 폰을 칸 위로 순간이동 (그리퍼로 못 집었을 때 쓰는 대체 수단)."""
    x, y, z = square_center(cfg, square)
    req = f'name: "{color}_pawn" position: {{x: {x:.5f} y: {y:.5f} z: {z + 0.001:.5f}}}'
    return gz_service('set_pose', 'gz.msgs.Pose', req, dry)


def put_pawn(cfg, color, square, dry=False, dx_mm=0.0, dy_mm=0.0):
    d, h = pawn_size(cfg)
    SDF_DIR.mkdir(exist_ok=True)
    path = SDF_DIR / f'{color}_pawn.sdf'
    path.write_text(pawn_sdf(color, d, h, PAWN_MASS))
    state = load_state()
    other = 'black' if color == 'white' else 'white'
    if state.get(other) == square.lower():
        raise SystemExit(f'{square} 에는 이미 다른 색 폰이 있어요')
    if color in state:                            # 이미 있으면 치우고 다시 놓기
        remove_pawn(color, dry)
    x, y, z = square_center(cfg, square)
    x, y = x + dx_mm / 1000, y + dy_mm / 1000
    req = (f'sdf_filename: "{path}" name: "{color}_pawn" '
           f'pose: {{position: {{x: {x:.5f} y: {y:.5f} z: {z + 0.001:.5f}}}}}')
    ok = gz_service('create', 'gz.msgs.EntityFactory', req, dry)
    if ok and not dry:
        state[color] = square.lower()
        save_state(state)
    nudge = f' (중심에서 x {dx_mm:+.0f}mm, y {dy_mm:+.0f}mm)' if dx_mm or dy_mm else ''
    print(f'{"(dry-run) " if dry else ""}{"놓음" if ok else "실패"}: {color} 폰 → {square}{nudge} '
          f'(지름 {d*1000:.0f}mm, 높이 {h*1000:.0f}mm)')


def main():
    p = argparse.ArgumentParser()
    sub = p.add_subparsers(dest='cmd', required=True)
    pu = sub.add_parser('put'); pu.add_argument('square'); pu.add_argument('color', choices=list(COLORS))
    pu.add_argument('--dx', type=float, default=0.0, help='x(로봇에서 먼 쪽) 방향으로 비켜 놓기, mm')
    pu.add_argument('--dy', type=float, default=0.0, help='y(a파일 쪽) 방향으로 비켜 놓기, mm')
    sub.add_parser('clear')
    sub.add_parser('show')
    for sp in sub.choices.values():
        sp.add_argument('--dry-run', action='store_true')
    a = p.parse_args()
    cfg = load_config()

    if a.cmd == 'put':
        try:
            put_pawn(cfg, a.color, a.square, a.dry_run, a.dx, a.dy)
        except ValueError as e:
            raise SystemExit(str(e))
    elif a.cmd == 'clear':
        for color in COLORS:
            remove_pawn(color, a.dry_run)
        if not a.dry_run:
            save_state({})
        print('폰을 모두 치웠어요')
    elif a.cmd == 'show':
        print(load_state() or '기록된 폰이 없어요')


if __name__ == '__main__':
    main()
