#!/usr/bin/env python3
"""
비전 점검 (ROS/Gazebo 없이). 시뮬 카메라와 같은 조건으로 장면을 직접 그려서 시험한다.
실행: python3 test_vision.py b8_22/square_centers.json      (--save 를 붙이면 그린 사진·디버그 사진 저장)
"""
import sys
import math
import numpy as np
import cv2
import chess

import make_chess
from chess_rules import Layout
from chess_vision import ChessVision, Camera, _part_points, detect_markers
from motion import MotionPlanner
from omx_ik import fk

LP = next((a for a in sys.argv[1:] if a.endswith(".json")), "b8_22/square_centers.json")
SAVE = "--save" in sys.argv
rng = np.random.default_rng(0)
n_ok = 0


def ok(msg):
    global n_ok
    n_ok += 1
    print("[PASS] " + msg)


def rgba(s):
    r, g, b, _ = [float(v) for v in s.split()]
    return (int(b * 255), int(g * 255), int(r * 255))


def sim_camera(L):
    c = L.meta["camera_sim"]
    cam = Camera.from_hfov(c["width"], c["height"], c["hfov_deg"])
    p = c["rpy"][1]
    R_wl = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    R_lc = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])        # 광학 좌표(x오른쪽, y아래, z앞) in 카메라 링크
    R = (R_wl @ R_lc).T
    C = np.array([c["x"], c["y"], c["z"]])
    cam.rvec = cv2.Rodrigues(R)[0]; cam.tvec = (-R @ C).reshape(3, 1)
    return cam


def render(L, cam, board, board_pose, offsets=None, light=1.0):
    """board_pose = (bx,by,th) 실제 판 위치. offsets = {칸: (dx,dy) m} 기물을 일부러 어긋나게"""
    W, H = cam.size
    img = np.full((H, W, 3), rgba("0.72 0.70 0.66 1"), np.uint8)
    bx, by, th = board_pose
    c_, s_ = math.cos(th), math.sin(th)
    tr = lambda lx, ly: (bx + lx * c_ - ly * s_, by + lx * s_ + ly * c_)
    s, n, top = L.s, L.n, L.top

    def poly(pts3, col):
        uv = cam.project(pts3)
        cv2.fillPoly(img, [np.round(uv * 16).astype(np.int32)], col, lineType=cv2.LINE_AA, shift=4)

    def marker(cx, cy, size, mid, z, to_robot):
        cell = size / 6
        q = lambda lx, ly: [*to_robot(lx, ly), z]
        poly([q(cx + dx * (size / 2 + cell), cy + dy * (size / 2 + cell)) for dx, dy in ((1, 1), (1, -1), (-1, -1), (-1, 1))], (255, 255, 255))
        for i, row in enumerate(make_chess.ARUCO_BITS[mid]):
            for j, b in enumerate(row):
                if b == "1":
                    x0 = cx + size / 2 - i * cell; y0 = cy + size / 2 - j * cell
                    poly([q(x0, y0), q(x0, y0 - cell), q(x0 - cell, y0 - cell), q(x0 - cell, y0)], (5, 5, 5))

    for mid, v in L.meta["markers"]["robot"].items():
        marker(*v["center"], v["size"], int(mid), 0.0, lambda x, y: (x, y))
    for f in range(n):
        for r in range(1, n + 1):
            lx = (r - (n + 1) / 2) * s; ly = ((n - 1) / 2 - f) * s
            col = rgba(make_chess.SQ_COLOR["light" if (f + r) % 2 == 0 else "dark"])
            poly([[*tr(lx + dx * s / 2, ly + dy * s / 2), top] for dx, dy in ((1, 1), (1, -1), (-1, -1), (-1, 1))], col)
    for mid, v in L.meta["markers"]["board"].items():
        marker(*v["center"], v["size"], int(mid), top, tr)
    img = (img.astype(np.float32) * light).clip(0, 255).astype(np.uint8)
    # 기물: 카메라에서 먼 것부터, 부품은 아래에서 위로
    items = []
    for sq, p in board.piece_map().items():
        name = chess.square_name(sq)
        lx, ly = L.local[name]
        x, y = tr(lx, ly)
        if offsets and name in offsets:
            x += offsets[name][0]; y += offsets[name][1]
        items.append((-math.hypot(x - cam.center[0], y - cam.center[1]), x, y, p))
    for _, x, y, p in sorted(items, key=lambda t: t[0]):
        kind = chess.piece_name(p.piece_type)
        base = np.array(rgba(make_chess.COLOR["white" if p.color else "black"]), float) * light
        for k, pts in enumerate(_part_points(kind, s, x, y, top)):
            shade = 0.85 + 0.15 * (k / 8)
            uv = cam.project(pts).astype(np.float32)
            hull = cv2.convexHull(uv)
            cv2.fillPoly(img, [np.round(hull * 16).astype(np.int32)], tuple(int(v) for v in np.clip(base * shade, 0, 255)),
                         lineType=cv2.LINE_AA, shift=4)
    img = cv2.GaussianBlur(img, (3, 3), 0)
    img = np.clip(img.astype(np.float32) + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)
    return img


L = Layout(LP)
truth_cam = sim_camera(L)
true_pose = (L.center0[0] + 0.004, L.center0[1] - 0.003, math.radians(1.5))   # 판을 4 mm, -3 mm, 1.5도 밀어 둠

# ---------------------------------------------------------------- 1) 보정
b0 = chess.Board()
img0 = render(L, truth_cam, b0, true_pose)
det = detect_markers(img0)
assert set(det) == {0, 1, 2, 3, 10, 11, 12, 13}, sorted(det)
ok("마커 8개 검출 (판 0~3, 기준 10~13)")
cam = Camera.from_hfov(*truth_cam.size, L.meta["camera_sim"]["hfov_deg"])
V = ChessVision(L, cam)
r = V.calibrate(img0)
assert r["ok"] and r["mode"] == "robot+board", r
bx, by, th = r["board_pose"]
e_xy = math.hypot(bx - true_pose[0], by - true_pose[1]) * 1000
e_th = abs(math.degrees(th - true_pose[2]))
assert e_xy < 0.5 and e_th < 0.1, (e_xy, e_th)
cerr = np.linalg.norm(cam.center - truth_cam.center) * 1000
ok(f"판 위치 보정: {r['text']} -> 실제와 차이 {e_xy:.2f} mm, {e_th:.3f}도 (카메라 위치 오차 {cerr:.1f} mm)")
worst = 0
for nme in L.sq:
    lx, ly = L.local[nme]
    tx = true_pose[0] + lx * math.cos(true_pose[2]) - ly * math.sin(true_pose[2])
    ty = true_pose[1] + lx * math.sin(true_pose[2]) + ly * math.cos(true_pose[2])
    worst = max(worst, math.hypot(L.sq[nme]["x"] - tx, L.sq[nme]["y"] - ty) * 1000)
assert worst < 0.7
ok(f"보정 후 64칸 좌표 최대 오차 {worst:.2f} mm")

# ---------------------------------------------------------------- 2) 학습 + 읽기
warn = V.learn(img0)
assert not warn, warn
st = V.read_state(img0)
assert all(st[n][0] == e for n, e in V.expected(b0).items())
ok(f"시작 배치 학습 후 64칸 읽기 정확 (최소 확신도 {min(v[1] for v in st.values()):.1f})")
for lt in (0.75, 1.05):
    st = V.read_state(render(L, truth_cam, b0, true_pose, light=lt))
    miss = [n for n, e in V.expected(b0).items() if st[n][0] != e]
    assert not miss, (lt, miss)
ok("조명을 75%~105%로 바꿔도 64칸 읽기 정확 (마커 흰/검 기준으로 밝기 보정)")

# ---------------------------------------------------------------- 3) 사람 수 인식
seq = ["e4", "e5", "Nf3", "Nc6", "Bc4", "Bc5", "O-O", "d6", "d4", "exd4", "e5", "f5", "exf6"]
b = chess.Board()
for san in seq:
    mv = b.parse_san(san)
    after = b.copy(); after.push(mv)
    img = render(L, truth_cam, after, true_pose)
    r = V.detect_move(img, b)
    assert r["status"] == "ok" and r["moves"][0] == mv, (san, r)
    b.push(mv)
ok(f"사람이 둔 수 인식 {len(seq)}수 (캐슬링·잡기·앙파상 포함)")

# ---------------------------------------------------------------- 4) 확인 (불일치·중심 오차)
img = render(L, truth_cam, b, true_pose)
r = V.verify(img, b, check_squares=["f6", "g1"])
assert r["ok"], r
ok("옮긴 뒤 확인: " + r["text"])
img = render(L, truth_cam, b, true_pose, offsets={"f6": (0.004, 0.002), "g1": (-0.003, 0.0)})
r = V.verify(img, b, check_squares=["f6", "g1"])
f6 = r["offsets"]["f6"]; g1 = r["offsets"]["g1"]
assert abs(f6[0] - 4) < 1.2 and abs(f6[1] - 2) < 1.2 and abs(g1[0] + 3) < 1.2 and abs(g1[1]) < 1.2, r["offsets"]
assert not r["ok"]
ok(f"중심 오차 측정: f6 실제 (4.0, 2.0) -> ({f6[0]:.1f}, {f6[1]:.1f}) mm, g1 실제 (-3.0, 0.0) -> ({g1[0]:.1f}, {g1[1]:.1f}) mm")
gone = b.copy(); gone.remove_piece_at(chess.D6)
img = render(L, truth_cam, gone, true_pose)
r = V.verify(img, b)
assert [m[0] for m in r["mismatch"]] == ["d6"], r
ok("기물이 쓰러지거나 없어진 칸 찾기: " + r["text"])

# 키 큰 기물 이웃이 있어도 각 기물 모양별 중심 측정
for sq, kind in [("a8", "king"), ("h8", "knight"), ("a1", "rook"), ("d5", "queen")]:
    bb = chess.Board(None)
    bb.set_piece_at(chess.parse_square(sq), chess.Piece(chess.PIECE_NAMES.index(kind), chess.BLACK))
    for nb in chess.SquareSet(chess.BB_KING_ATTACKS[chess.parse_square(sq)]):
        bb.set_piece_at(nb, chess.Piece(chess.KING, chess.BLACK))
    img = render(L, truth_cam, bb, true_pose, offsets={sq: (-0.003, 0.003)})
    o = V.piece_offset(img, sq, bb.piece_at(chess.parse_square(sq)), bb)
    assert o and abs(o[0] + 3) < 1.5 and abs(o[1] - 3) < 1.5, (sq, kind, o)
ok("구석·모양별(킹/나이트/룩/퀸) + 이웃 킹으로 둘러싸여도 중심 오차 ±1.5 mm 안")

# ---------------------------------------------------------------- 5) 촬영 자세에서 팔이 안 가림
P = MotionPlanner(L)
_, frames = fk(P.photo_q, all_frames=True)
mk = L.meta["markers"]
d = max(abs(v["center"][0]) + v["size"] for v in mk["board"].values())     # 판 + 판 마커 영역
areas = [cv2.convexHull(truth_cam.project([[*L.board_to_robot(sx * d, sy * d), L.top]
                                           for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]).astype(np.float32))]
for v in mk["robot"].values():
    h_ = v["size"]
    areas.append(cv2.convexHull(truth_cam.project([[v["center"][0] + sx * h_, v["center"][1] + sy * h_, 0]
                                                   for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]).astype(np.float32)))
for f in frames:
    for dx in (-0.03, 0.03):
        for dy in (-0.03, 0.03):
            uv = truth_cam.project([[f[0, 3] + dx, f[1, 3] + dy, f[2, 3]]])[0]
            for a in areas:
                assert cv2.pointPolygonTest(a, (float(uv[0]), float(uv[1])), False) < 0, (f[:3, 3], uv)
ok("촬영 자세(팔을 뒤로 돌림)에서 팔이 판·마커를 안 가림")

# ---------------------------------------------------------------- 6) 마커 없이 4점 클릭 보정 (비상용)
L2 = Layout(LP)
nominal = L2.pose
img_n = render(L2, truth_cam, chess.Board(), nominal)
V2 = ChessVision(L2, Camera.from_hfov(*truth_cam.size, L2.meta["camera_sim"]["hfov_deg"]))
clicks = truth_cam.project(V2.board_corners_robot()) + rng.normal(0, 2.0, (4, 2))   # 사람 클릭 오차 ±2 px
r = V2.calibrate_points(img_n, clicks)
assert r["ok"] and r["reproj_px"] < 5, r
V2.learn(img_n)
st = V2.read_state(img_n)
assert all(st[n][0] == e for n, e in V2.expected(chess.Board()).items())
ok("마커 없이 판 귀퉁이 4점 클릭(±2 px 오차)으로 보정 -> 64칸 읽기 정확")

if SAVE:
    cv2.imwrite("vision_sim.jpg", img0)
    V.read_state(img0); V.last["state"] = V.read_state(img0)
    V.draw_debug(img0, "vision_debug.jpg")
    print("   저장: vision_sim.jpg, vision_debug.jpg")
print(f"\n{n_ok} checks passed")
