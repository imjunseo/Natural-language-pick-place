#!/usr/bin/env python3
"""위쪽 카메라에서 사진 1장을 받아 PNG로 저장한다. (카메라 1단계 확인용)

저장하는 사진 2장
  snaps/snap_<시각>.png        : 받은 그대로
  snaps/snap_<시각>_marks.png  : 계산으로 예상한 위치에 점을 찍은 것
      - 빨간 +  : 25칸의 중심
      - 초록 □  : 판 네 귀퉁이 (a1 쪽 = 왼쪽 아래)
      - 파란 ○  : game_state.json 에 기록된 폰 자리
  → 점이 사진 속 칸·폰과 겹치면 카메라 위치·방향 계산이 맞다는 뜻

미리 할 것 (컨테이너 안)
  1) python3 make_world.py 후 chess_world 로 Gazebo 실행
  2) 다른 터미널에서 영상 다리 켜기:
       export GZ_IP=127.0.0.1
       ros2 run ros_gz_image image_bridge /chess_camera/image

사용 예
  python3 camera_snap.py              # 한 장 저장
  python3 camera_snap.py --hz 5       # 저장 후 5초 동안 초당 몇 장 오는지도 잼
"""
import argparse
import json
import math
import struct
import time
import zlib
from pathlib import Path

from board import load_config, square_center, FILES

HERE = Path(__file__).resolve().parent
CAM_CONFIG = HERE / 'camera_config.json'
STATE = HERE / 'game_state.json'
SNAP_DIR = HERE / 'snaps'


# ---------- 계산: world 좌표 → 사진 속 픽셀 (핀홀 카메라, 바로 아래를 볼 때) ----------
def project(cam, x, y, z):
    """world (x, y, z) → 사진 (u = 오른쪽으로 몇 픽셀, v = 아래로 몇 픽셀)."""
    f = (cam['width'] / 2) / math.tan(cam['hfov'] / 2)     # 초점 거리(픽셀 단위)
    depth = cam['z'] - z                                     # 카메라에서 그 점까지 높이 차
    u = cam['width'] / 2 - f * (y - cam['y']) / depth       # +y(a파일) → 사진 왼쪽
    v = cam['height'] / 2 - f * (x - cam['x']) / depth      # +x(먼 쪽) → 사진 위쪽
    return u, v


# ---------- PNG 쓰기 (추가 설치 없이 파이썬 기본 기능만 씀) ----------
def write_png(path, width, height, rgb):
    raw = b''.join(b'\x00' + bytes(rgb[r * width * 3:(r + 1) * width * 3]) for r in range(height))

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)
    png = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 2, 0, 0, 0))
           + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))
    Path(path).write_bytes(png)


def put(img, w, h, u, v, color):
    u, v = int(round(u)), int(round(v))
    if 0 <= u < w and 0 <= v < h:
        i = (v * w + u) * 3
        img[i:i + 3] = bytes(color)


def draw_cross(img, w, h, u, v, color, r=6):
    for d in range(-r, r + 1):
        for t in (-1, 0, 1):                       # 3픽셀 두께
            put(img, w, h, u + d, v + t, color)
            put(img, w, h, u + t, v + d, color)


def draw_square(img, w, h, u, v, color, r=7):
    for d in range(-r, r + 1):
        for t in (0, 1):
            put(img, w, h, u + d, v - r + t, color); put(img, w, h, u + d, v + r - t, color)
            put(img, w, h, u - r + t, v + d, color); put(img, w, h, u + r - t, v + d, color)


def draw_circle(img, w, h, u, v, color, r):
    for k in range(int(2 * math.pi * r) * 2):
        a = k / (r * 2)
        for t in (0, 1, 2):
            put(img, w, h, u + (r + t) * math.cos(a), v + (r + t) * math.sin(a), color)


def to_rgb(msg):
    """sensor_msgs/Image → (가로, 세로, RGB bytearray)."""
    w, h, step = msg.width, msg.height, msg.step
    data = bytes(msg.data)
    enc = msg.encoding.lower()
    if enc not in ('rgb8', 'bgr8', 'rgba8', 'bgra8'):
        raise SystemExit(f'처음 보는 영상 형식: {msg.encoding}')
    ch = 4 if 'a' in enc[3:] else 3
    out = bytearray(w * h * 3)
    for r in range(h):
        row = data[r * step: r * step + w * ch]
        px = bytearray(w * 3)
        px[0::3] = row[0::ch]; px[1::3] = row[1::ch]; px[2::3] = row[2::ch]
        if enc.startswith('bgr'):
            px[0::3], px[2::3] = px[2::3], px[0::3]
        out[r * w * 3:(r + 1) * w * 3] = px
    return w, h, out


def add_marks(img, w, h, cam, cfg):
    n, s, L = cfg['n'], cfg['square'], cfg['size']
    z = cfg['top_z']
    for f in FILES[:n]:
        for r in range(1, n + 1):
            x, y, _ = square_center(cfg, f'{f}{r}')
            draw_cross(img, w, h, *project(cam, x, y, z), (230, 30, 30))
    x0, y0 = cfg['play_x0'], cfg['size'] / 2              # a1 쪽 귀퉁이
    for dx in (0, L):
        for dy in (0, -L):
            draw_square(img, w, h, *project(cam, x0 + dx, y0 + dy, z), (30, 200, 30))
    state = json.loads(STATE.read_text()) if STATE.exists() else {}
    pawn_top = z + 0.03                                    # 폰 윗면(높이 3cm)이 사진에 보이는 면
    for color, sq in state.items():
        x, y, _ = square_center(cfg, sq)
        u, v = project(cam, x, y, pawn_top)
        rad = (s * 0.6 / 2) * ((cam['width'] / 2) / math.tan(cam['hfov'] / 2)) / (cam['z'] - pawn_top)
        draw_circle(img, w, h, u, v, (40, 90, 255), rad)
        print(f'  기록된 {color} 폰 {sq}: 사진 속 예상 중심 ({u:.0f}, {v:.0f}) 픽셀')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--topic', default=None, help='기본: camera_config.json 의 토픽')
    p.add_argument('--timeout', type=float, default=15.0)
    p.add_argument('--hz', type=float, default=0, help='저장 후 이 초 동안 받는 속도 재기')
    a = p.parse_args()

    if not CAM_CONFIG.exists():
        raise SystemExit(f'{CAM_CONFIG} 가 없어요. 먼저 make_world.py 를 실행하세요.')
    cam = json.loads(CAM_CONFIG.read_text())
    cfg = load_config()
    topic = a.topic or cam['topic']

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('chess_camera_snap')
    got = []
    node.create_subscription(Image, topic, lambda m: got.append((time.time(), m)), qos_profile_sensor_data)
    print(f'{topic} 에서 사진 기다리는 중 (최대 {a.timeout:.0f}초)...')
    t0 = time.time()
    while not got and time.time() - t0 < a.timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
    if not got:
        node.destroy_node(); rclpy.shutdown()
        raise SystemExit('사진이 안 왔어요. ① Gazebo가 chess_world 로 켜졌나 ② image_bridge 가 켜졌나 '
                         '③ 두 터미널 모두 GZ_IP=127.0.0.1 인가 ④ ros2 topic list 에 토픽이 있나 확인하세요.')
    msg = got[0][1]
    w, h, img = to_rgb(msg)
    print(f'받음: {w}x{h}, 형식 {msg.encoding}, {time.time() - t0:.1f}초 걸림')
    if (w, h) != (cam['width'], cam['height']):
        print(f'⚠️ 크기가 camera_config.json ({cam["width"]}x{cam["height"]}) 과 달라요')

    SNAP_DIR.mkdir(exist_ok=True)
    stamp = time.strftime('%m%d_%H%M%S')
    plain = SNAP_DIR / f'snap_{stamp}.png'
    write_png(plain, w, h, img)
    marked = bytearray(img)
    add_marks(marked, w, h, cam, cfg)
    write_png(SNAP_DIR / f'snap_{stamp}_marks.png', w, h, marked)
    print(f'저장: {plain}\n      {SNAP_DIR / f"snap_{stamp}_marks.png"}')

    if a.hz > 0:
        got.clear()
        t1 = time.time()
        while time.time() - t1 < a.hz:
            rclpy.spin_once(node, timeout_sec=0.1)
        print(f'{a.hz:.0f}초 동안 {len(got)}장 → 초당 약 {len(got) / a.hz:.1f}장 (목표 {cam["rate"]}장)')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
