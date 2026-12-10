#!/usr/bin/env python3
"""
실물 나무 체스판용 설정 파일 만들기 (칸 3 cm, 로봇은 판의 h열 쪽 옆에 놓음).

  python3 make_wood.py                 -> wood30/square_centers.json
  python3 make_wood.py --square 0.03 --height 0.052

여기 들어가는 판 위치·높이는 '대략값'이다. 정확한 값은 로봇을 켜고
  python3 teach_board.py
로 팔을 칸 위에 직접 맞춰서 잰다 (wood30/board_pose.json 에 저장되고, 이후 자동으로 읽힘).

좌표계
  로봇 기준: +x = 로봇이 바라보는 쪽(판 쪽, h열 -> a열 방향), z = 로봇 바닥 기준 높이
  판 기준  : 판 중심 원점, +x = 8랭크 쪽, +y = a열 쪽
  로봇이 h열 쪽 옆에 있으면 판은 로봇 기준으로 -90도 회전 (8랭크 쪽 = 로봇 -y)
"""
import argparse
import json
import math
import os

FILES = "abcdefgh"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--square", type=float, default=0.03, help="칸 한 변 [m]")
    ap.add_argument("--height", type=float, default=0.052, help="가장 큰 기물 높이 [m] (모든 기물을 이 높이로 봄)")
    ap.add_argument("--top", type=float, default=0.035, help="판 윗면 높이 대략값 [m] (teach_board.py 가 고쳐 줌)")
    ap.add_argument("--grasp-h", type=float, default=-0.006, help="teach 기준점 위 집는 높이 [m] (실험값 -6 mm)")
    ap.add_argument("--out", default="wood30")
    a = ap.parse_args()

    s = a.square
    # 대략 위치: 로봇 중심 ~ h열 칸 중심 10 cm, 로봇은 3랭크 근처 옆
    bx, by, th = 0.10 + 3.5 * s, -1.5 * s, -math.pi / 2
    squares = {}
    for f in range(8):
        for r in range(1, 9):
            # 판 기준 좌표 (회전 전) — Layout 이 board_pose 로 로봇 좌표로 바꿈
            squares[f"{FILES[f]}{r}"] = {"x": round((r - 4.5) * s, 5), "y": round((3.5 - f) * s, 5), "z": a.top}
    kinds = ["pawn", "rook", "knight", "bishop", "queen", "king"]
    d = {
        "board": 8, "square_m": s, "board_top_z_m": a.top,
        "board_center_m": [0.0, 0.0],
        "board_pose": [round(bx, 4), round(by, 4), th],
        "piece_height_m": {k: a.height for k in kinds},
        "piece_radius_m": 0.012,
        "grasp_h_m": a.grasp_h,
        "grip_open": 0.45, "grip_close": 0.0, "speed": 0.04,
        "markers": {"dictionary": "DICT_4X4_50", "board": {}, "robot": {}},
        "frame": "robot base: +x = robot front (toward a-file), board local: +x = rank 8, +y = a-file",
        "note": "실물 나무판. 위치는 대략값 — teach_board.py 로 잰 board_pose.json 이 있으면 그 값을 씀",
        "squares": squares,
    }
    os.makedirs(a.out, exist_ok=True)
    path = os.path.join(a.out, "square_centers.json")
    json.dump(d, open(path, "w"), ensure_ascii=False, indent=1)
    print("저장:", path)


if __name__ == "__main__":
    main()
