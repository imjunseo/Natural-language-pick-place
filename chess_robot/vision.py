#!/usr/bin/env python3
"""위쪽 카메라 사진에서 흰 폰·검은 폰을 찾아 칸 이름과 실제 좌표(x, y)를 알려 준다.

어떻게 찾나 (12살 버전)
  1. 판이 사진의 어디에 있는지는 카메라 위치로 계산해서 안다 (camera_config.json).
     → 판 바깥(바닥, 로봇 몸)은 아예 안 본다.
  2. 판 칸은 갈색/베이지라 "색이 있는" 픽셀이고, 폰은 흰색·검은색이라 "색이 거의 없는" 픽셀이다.
     - 흰 폰 : 색이 거의 없고(채도 낮음) 밝은 픽셀
     - 검은 폰: 색이 거의 없고 어두운 픽셀
  3. 그 픽셀들의 가운데(무게중심)를 구하고, 카메라 계산을 거꾸로 해서 판 위의 실제 x, y로 바꾼다.
  4. x, y가 들어가는 칸 이름과, 칸 중심에서 얼마나 비켜 있는지(mm)를 돌려준다.

  ※ 실물 웹캠에서는 1번을 ArUco 마커로 바꿀 예정 (카메라 2단계). 2~4번은 그대로 씀.

혼자 시험하기 (ROS 필요 없음, 저장된 사진으로)
  python3 vision.py snaps/snap_1201_153111.png          # 결과 출력 + 같은 폴더에 _vision.png 저장
  python3 vision.py 사진.png --white-min 160            # 문턱값 바꿔 보기
"""
import argparse
import json
import math
import struct
import zlib
from pathlib import Path

import numpy as np

from board import load_config, FILES

HERE = Path(__file__).resolve().parent
CAM_CONFIG = HERE / 'camera_config.json'

# ---- 조정할 수 있는 값 (사진 보며 바꾸기) ----
# 12/2 첫 사진에서 잰 색: 밝은 칸 (209,201,184) 채도 0.12 / 어두운 칸 (136,109,81) 0.40
#   그늘진 어두운 칸 (66,51,37) 0.45 / 바닥 (196,196,196) 0.00 / 팔 (145,142,135) 0.06
#   판 안 칸 픽셀은 그늘까지 포함해 채도가 모두 0.08 이상이었음
# 폰 색 추정(미확인): 화면 밝기가 sRGB(감마 2.2)라고 보면 칸·바닥 값이 잘 맞음 →
#   흰 폰 윗면 ≈ 211, 검은 폰 윗면 ≈ 82 (둘 다 채도 0). 실제 폰 사진으로 다시 맞출 것
CHROMA_MAX = 0.06         # 흰 폰 후보: 이보다 채도가 낮아야 함 (칸은 0.08 이상)
WHITE_MIN = 170           # 흰 폰: 가장 밝은 채널이 이 값 이상 (팔 회색 ≈145는 빠짐)
BLACK_MAX = 120           # 검은 폰: 가장 밝은 채널이 이 값 이하 (윗면 추정 82 + 여유)
BLACK_CHROMA_MAX = 0.07   # 검은 폰 후보 채도 상한 (칸은 0.08 이상)
MIN_PIXELS = 250          # 이보다 적으면 "안 보임" (폰 하나 ≈ 1000~1400픽셀, 높이 50cm 기준)
HEIGHT_RATIO = 0.75       # 무게중심을 폰 높이의 몇 % 지점으로 볼지 (계산상 오차 ≤ 1.4mm)
PAWN_H = 0.03

COLORS_KO = {'white': '흰색', 'black': '검은색'}


# ---------- 카메라 계산 (바로 아래를 보는 핀홀 카메라) ----------
def focal(cam):
    return (cam['width'] / 2) / math.tan(cam['hfov'] / 2)


def project(cam, x, y, z):
    """world (x, y, z) → 사진 (u 오른쪽, v 아래) 픽셀."""
    f, depth = focal(cam), cam['z'] - z
    return cam['width'] / 2 - f * (y - cam['y']) / depth, cam['height'] / 2 - f * (x - cam['x']) / depth


def unproject(cam, u, v, z):
    """사진 픽셀 (u, v) + 그 점의 높이 z → world (x, y). project 의 반대."""
    f, depth = focal(cam), cam['z'] - z
    return cam['x'] - (v - cam['height'] / 2) * depth / f, cam['y'] - (u - cam['width'] / 2) * depth / f


def xy_to_square(cfg, x, y):
    """판 위 (x, y) → (칸 이름 또는 None, 칸 중심에서 비켜난 거리 dx, dy [m])."""
    s, n = cfg['square'], cfg['n']
    r = math.floor((x - cfg['play_x0']) / s)
    f = math.floor((cfg['size'] / 2 - y) / s)
    if not (0 <= r < n and 0 <= f < n):
        return None, 0.0, 0.0
    cx = cfg['play_x0'] + (r + 0.5) * s
    cy = cfg['size'] / 2 - (f + 0.5) * s
    return f'{FILES[f]}{r + 1}', x - cx, y - cy


# ---------- 찾기 ----------
def board_mask(cam, cfg, shape):
    """사진에서 판 위(판 윗면 높이 기준)에 해당하는 픽셀만 True."""
    h, w = shape[:2]
    z = cfg['top_z']
    x_of_v, _ = unproject(cam, 0, np.arange(h) + 0.5, z)
    _, y_of_u = unproject(cam, np.arange(w) + 0.5, 0, z)
    x0, x1 = cfg['play_x0'], cfg['play_x0'] + cfg['size']
    rows = (x_of_v >= x0) & (x_of_v <= x1)
    cols = (y_of_u >= -cfg['size'] / 2) & (y_of_u <= cfg['size'] / 2)
    return rows[:, None] & cols[None, :]


def clean(mask, need=5):
    """주변 3x3 중 need 개 이상이 같이 켜진 픽셀만 남김 → 점 같은 잡티 제거."""
    m = np.pad(mask, 1).astype(np.uint8)
    h, w = mask.shape
    count = sum(m[1 + dy:1 + dy + h, 1 + dx:1 + dx + w] for dy in (-1, 0, 1) for dx in (-1, 0, 1))
    return mask & (count >= need)


def color_masks(img, region, th):
    rgb = img.astype(np.int16)
    mx, mn = rgb.max(axis=2), rgb.min(axis=2)
    chroma = (mx - mn) / np.maximum(mx, 1)
    white = region & (chroma <= th['chroma_max']) & (mx >= th['white_min'])
    black = region & (chroma <= th['black_chroma_max']) & (mx <= th['black_max'])
    return {'white': clean(white), 'black': clean(black)}


def centroid(mask, expect_r_px):
    """픽셀 무리의 가운데. 멀리 떨어진 잡티는 빼고 다시 계산."""
    v, u = np.nonzero(mask)
    if len(u) == 0:
        return None
    mu, mv = np.median(u), np.median(v)
    keep = (u - mu) ** 2 + (v - mv) ** 2 <= (2.0 * expect_r_px) ** 2
    u, v = u[keep], v[keep]
    return float(u.mean()) + 0.5, float(v.mean()) + 0.5, int(keep.sum()), int(len(keep))


def detect(img, cam=None, cfg=None, th=None):
    """img: 세로 x 가로 x 3 (RGB) 배열 → {'white': {...} 또는 None, 'black': ..., '_masks': ...}"""
    cam = cam or json.loads(CAM_CONFIG.read_text())
    cfg = cfg or load_config()
    th = {**default_thresholds(), **(th or {})}
    region = board_mask(cam, cfg, img.shape)
    masks = color_masks(img, region, th)
    z_eff = cfg['top_z'] + PAWN_H * HEIGHT_RATIO
    pawn_r_px = (cfg['square'] * 0.6 / 2) * focal(cam) / (cam['z'] - z_eff)
    expect_px = math.pi * pawn_r_px ** 2 * 1.3          # 윗면 + 보이는 옆면
    out = {'_masks': masks, '_region': region, '_warnings': []}
    for color, m in masks.items():
        if m.sum() > 3 * expect_px:                      # 폰 하나보다 훨씬 큼 → 팔이나 다른 물체
            out[color] = None
            out['_warnings'].append(f'{COLORS_KO[color]} 폰으로 보이는 픽셀이 너무 많아요 ({int(m.sum())}개, '
                                    f'폰 하나 ≈ {int(expect_px)}개). 팔이 판을 가리고 있나요?')
            continue
        c = centroid(m, pawn_r_px)
        if c is None or c[2] < th['min_pixels']:
            out[color] = None
            continue
        u, v, n_px, n_all = c
        x, y = unproject(cam, u, v, z_eff)
        sq, dx, dy = xy_to_square(cfg, x, y)
        out[color] = {'square': sq, 'x': x, 'y': y, 'dx_mm': dx * 1000, 'dy_mm': dy * 1000,
                      'off_mm': math.hypot(dx, dy) * 1000, 'u': u, 'v': v,
                      'pixels': n_px, 'noise_pixels': n_all - n_px}
    return out


def default_thresholds():
    return {'chroma_max': CHROMA_MAX, 'white_min': WHITE_MIN, 'black_max': BLACK_MAX,
            'black_chroma_max': BLACK_CHROMA_MAX, 'min_pixels': MIN_PIXELS}


def describe(det):
    lines = [f'  ⚠️ {w}' for w in det.get('_warnings', [])]
    for color in ('white', 'black'):
        d = det.get(color)
        if d is None:
            lines.append(f'  {COLORS_KO[color]} 폰: 안 보임')
        elif d['square'] is None:
            lines.append(f'  {COLORS_KO[color]} 폰: 판 밖 ({d["x"]*100:.1f}, {d["y"]*100:.1f}) cm')
        else:
            lines.append(f'  {COLORS_KO[color]} 폰: {d["square"]}  (칸 중심에서 {d["off_mm"]:.0f}mm 비켜남, '
                         f'x {d["x"]*100:.1f} y {d["y"]*100:.1f} cm, 픽셀 {d["pixels"]}개'
                         f'{", 잡티 " + str(d["noise_pixels"]) if d["noise_pixels"] else ""})')
    return '\n'.join(lines)


# ---------- 결과 그림 (흰 폰 픽셀 = 빨강, 검은 폰 픽셀 = 파랑, 판 밖 = 어둡게) ----------
def debug_image(img, det):
    out = img.copy()
    out[~det['_region']] = (out[~det['_region']] * 0.4).astype(np.uint8)
    out[det['_masks']['white']] = (255, 40, 40)
    out[det['_masks']['black']] = (40, 120, 255)
    for color in ('white', 'black'):
        d = det.get(color)
        if d:
            u, v = int(d['u']), int(d['v'])
            out[max(v - 12, 0):v + 13, max(u - 1, 0):u + 2] = (255, 230, 0)
            out[max(v - 1, 0):v + 2, max(u - 12, 0):u + 13] = (255, 230, 0)
    return out


# ---------- PNG 읽기/쓰기 (추가 설치 없이) ----------
def write_png(path, img):
    h, w = img.shape[:2]
    raw = b''.join(b'\x00' + img[r].astype(np.uint8).tobytes() for r in range(h))

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data) & 0xffffffff)
    Path(path).write_bytes(b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', w, h, 8, 2, 0, 0, 0))
                           + chunk(b'IDAT', zlib.compress(raw, 6)) + chunk(b'IEND', b''))


def read_png(path):
    """camera_snap.py / write_png 가 만든 PNG(RGB 8비트) 읽기. 다른 PNG도 대부분 읽음."""
    data = Path(path).read_bytes()
    pos, idat, w = 8, b'', None
    while pos < len(data):
        n = struct.unpack('>I', data[pos:pos + 4])[0]
        tag, body = data[pos + 4:pos + 8], data[pos + 8:pos + 8 + n]
        if tag == b'IHDR':
            w, h, depth, ctype = struct.unpack('>IIBB', body[:10])
            if depth != 8 or ctype not in (2, 6):
                raise SystemExit('RGB/RGBA 8비트 PNG만 읽을 수 있어요')
            ch = 3 if ctype == 2 else 4
        elif tag == b'IDAT':
            idat += body
        pos += 12 + n
    raw = zlib.decompress(idat)
    stride = w * ch
    out = np.zeros((h, stride), np.uint8)
    prev = np.zeros(stride, np.int32)
    for r in range(h):
        ft = raw[r * (stride + 1)]
        line = np.frombuffer(raw, np.uint8, stride, r * (stride + 1) + 1).astype(np.int32)
        cur = np.zeros(stride, np.int32)
        if ft == 0:
            cur = line
        elif ft == 2:
            cur = (line + prev) & 255
        else:                                  # 1 Sub, 3 Average, 4 Paeth: 한 바이트씩
            for i in range(stride):
                a = cur[i - ch] if i >= ch else 0
                b, c = prev[i], (prev[i - ch] if i >= ch else 0)
                if ft == 1:
                    p = a
                elif ft == 3:
                    p = (a + b) // 2
                else:
                    pa, pb, pc = abs(b - c), abs(a - c), abs(a + b - 2 * c)
                    p = a if pa <= pb and pa <= pc else (b if pb <= pc else c)
                cur[i] = (line[i] + p) & 255
        out[r] = cur
        prev = cur
    return out.reshape(h, w, ch)[:, :, :3]


def main():
    p = argparse.ArgumentParser()
    p.add_argument('png')
    p.add_argument('--white-min', type=int)
    p.add_argument('--black-max', type=int)
    p.add_argument('--chroma-max', type=float)
    a = p.parse_args()
    th = {k: v for k, v in {'white_min': a.white_min, 'black_max': a.black_max,
                            'chroma_max': a.chroma_max}.items() if v is not None}
    img = read_png(a.png)
    det = detect(img, th=th)
    print(describe(det))
    out = Path(a.png).with_name(Path(a.png).stem + '_vision.png')
    write_png(out, debug_image(img, det))
    print(f'저장: {out}  (빨강 = 흰 폰으로 본 픽셀, 파랑 = 검은 폰으로 본 픽셀, 노란 + = 찾은 가운데)')


if __name__ == '__main__':
    main()
