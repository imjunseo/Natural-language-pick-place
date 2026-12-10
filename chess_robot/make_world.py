#!/usr/bin/env python3
"""우리 전용 Gazebo world(chess_world.sdf)를 만든다.

  공식 empty_world.sdf 내용
  + Sensors 시스템 플러그인 (카메라 사진을 실제로 그려 주는 부품)
  + 판을 내려다보는 카메라 (static, 판 중심 위에서 바로 아래를 봄)
  + (기본) 체스판 모델 → Gazebo 켜면 판이 이미 놓여 있음

카메라 방향 약속 (사진을 보는 사람 기준)
  - 사진 위쪽 = 로봇에서 먼 쪽(+x, 5랭크), 사진 아래쪽 = 로봇 쪽(1랭크)
  - 사진 왼쪽 = a파일(+y), 오른쪽 = e파일
  → 로봇을 아래에 두고 내려다본 보통 체스판 모습 (board.py 약속과 같음)

사용 예 (컨테이너 안, /workspace/chess_robot 에서, make_chessboard.py 를 먼저 실행한 뒤)
  python3 make_world.py                       # 높이 50cm, 1280x720, 5장/초
  python3 make_world.py --cam-height 0.4      # 카메라를 40cm로
  python3 make_world.py --no-board            # 판은 넣지 않음 (예전처럼 따로 spawn)
  python3 make_world.py --render-engine ogre  # ogre2 가 안 될 때 시험

만든 뒤 Gazebo 실행
  ros2 launch open_manipulator_bringup omx_f_gazebo.launch.py world:=/workspace/chess_robot/chess_world
"""
import argparse
import json
import math
import re
from pathlib import Path

from board import load_config

HERE = Path(__file__).resolve().parent
OUT_WORLD = HERE / 'chess_world.sdf'
CAM_CONFIG = HERE / 'camera_config.json'
BOARD_SDF = HERE / 'chessboard.sdf'


def find_base_world(path_arg):
    if path_arg:
        return Path(path_arg)
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory('open_manipulator_bringup')) / 'worlds' / 'empty_world.sdf'
    except Exception as e:  # ROS 환경이 아닐 때
        raise SystemExit(f'empty_world.sdf 를 못 찾았어요 ({e}). --base 로 경로를 알려 주세요.')


def sensors_plugin(engine):
    return (f"    <plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'>\n"
            f"      <render_engine>{engine}</render_engine>\n"
            f"    </plugin>\n")


def camera_model(cam):
    # 카메라는 자기 +x 방향을 본다. pitch +90도(1.5708) → +x 가 아래(-z)를 향함.
    # 이때 카메라 위쪽(+z)은 world +x(로봇에서 먼 쪽), 카메라 왼쪽(+y)은 world +y(a파일).
    return f"""
    <model name='chess_camera'>
      <static>true</static>
      <pose>{cam['x']:.4f} {cam['y']:.4f} {cam['z']:.4f} 0 1.5708 0</pose>
      <link name='link'>
        <visual name='visual'>
          <geometry><box><size>0.02 0.05 0.02</size></box></geometry>
          <material><ambient>0.1 0.1 0.1 1</ambient><diffuse>0.1 0.1 0.1 1</diffuse></material>
        </visual>
        <sensor name='chess_camera' type='camera'>
          <always_on>true</always_on>
          <update_rate>{cam['rate']}</update_rate>
          <visualize>true</visualize>
          <topic>{cam['topic']}</topic>
          <camera>
            <camera_info_topic>{cam['info_topic']}</camera_info_topic>
            <horizontal_fov>{cam['hfov']}</horizontal_fov>
            <image><width>{cam['width']}</width><height>{cam['height']}</height><format>R8G8B8</format></image>
            <clip><near>0.05</near><far>3</far></clip>
          </camera>
        </sensor>
      </link>
    </model>
"""


def board_model(cfg):
    if not BOARD_SDF.exists():
        raise SystemExit(f'{BOARD_SDF} 가 없어요. 먼저 make_chessboard.py 를 실행하세요 (또는 --no-board).')
    text = BOARD_SDF.read_text()
    m = re.search(r'<model name="chessboard">.*?</model>', text, re.S)
    if not m:
        raise SystemExit('chessboard.sdf 안에서 <model name="chessboard"> 를 못 찾았어요')
    model = m.group(0).replace(
        '<model name="chessboard">',
        f'<model name="chessboard">\n    <pose>{cfg["center_x"]:.4f} {cfg["center_y"]:.4f} 0 0 0 0</pose>', 1)
    return '\n    ' + model.replace('\n', '\n  ') + '\n'


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--cam-height', type=float, default=0.50, help='카메라 높이(바닥 기준, m)')
    p.add_argument('--hfov', type=float, default=1.2, help='가로 시야각(라디안). 1.2 ≈ 69도')
    p.add_argument('--width', type=int, default=1280)
    p.add_argument('--height', type=int, default=720)
    p.add_argument('--rate', type=float, default=5, help='초당 사진 수 (CPU 그리기라 낮게)')
    p.add_argument('--render-engine', default='ogre2', choices=['ogre2', 'ogre'])
    p.add_argument('--no-board', action='store_true', help='판을 world에 넣지 않음')
    p.add_argument('--base', help='empty_world.sdf 경로 (보통 자동으로 찾음)')
    a = p.parse_args()

    cfg = load_config()
    cam = {
        'x': cfg['center_x'], 'y': cfg['center_y'], 'z': a.cam_height,
        'hfov': a.hfov, 'width': a.width, 'height': a.height, 'rate': a.rate,
        'topic': '/chess_camera/image', 'info_topic': '/chess_camera/camera_info',
        'looking': 'straight down; image up = +x (far from robot), image left = +y (a-file)',
    }

    base = find_base_world(a.base).read_text()
    if "<world name='empty'>" not in base and '<world name="empty">' not in base:
        print('⚠️ 원본 world 이름이 empty 가 아니에요. make_pieces.py 의 WORLD 값과 맞는지 확인하세요.')
    contact = re.search(r"<plugin[^>]*gz-sim-contact-system[^>]*/>\n", base)
    if not contact:
        raise SystemExit('원본 world 에서 Contact 플러그인 줄을 못 찾았어요 (넣을 자리 기준)')
    if 'gz-sim-sensors-system' in base:
        world = base
    else:
        world = base[:contact.end()] + sensors_plugin(a.render_engine) + base[contact.end():]

    extra = camera_model(cam) + ('' if a.no_board else board_model(cfg))
    i = world.rfind('</world>')
    world = world[:i] + extra + '\n  ' + world[i:]
    OUT_WORLD.write_text(world)
    CAM_CONFIG.write_text(json.dumps(cam, indent=2))

    half_w = (a.cam_height - cfg['top_z']) * math.tan(a.hfov / 2)       # 판 윗면에서 보이는 가로 절반
    half_h = half_w * a.height / a.width
    px_per_cm = a.width / (2 * half_w * 100)
    print(f'저장: {OUT_WORLD}, {CAM_CONFIG}')
    print(f'카메라: x={cam["x"]:.3f} y={cam["y"]:.3f} 높이 {a.cam_height:.2f} m, 바로 아래를 봄, '
          f'{a.width}x{a.height}, {a.rate}장/초, 렌더 {a.render_engine}')
    print(f'판 윗면에서 보이는 넓이: 가로 {2*half_w*100:.0f} cm x 세로 {2*half_h*100:.0f} cm '
          f'(1cm ≈ {px_per_cm:.1f}픽셀, 칸 한 변 ≈ {cfg["square"]*100*px_per_cm:.0f}픽셀)')
    print(f'판 {"포함" if not a.no_board else "미포함"}'
          f'{" → 예전 판 spawn 명령은 하지 마세요 (이름이 겹쳐요)" if not a.no_board else ""}\n')
    print('[Gazebo 실행]')
    print(f'ros2 launch open_manipulator_bringup omx_f_gazebo.launch.py world:={OUT_WORLD.with_suffix("")}')


if __name__ == '__main__':
    main()
