#!/usr/bin/env python3
"""
Gazebo(Harmonic) 체스 월드 생성기: 체스판 + 기물(종류별 모양) + ArUco 마커 + 위에서 내려다보는 1080p 카메라.

좌표: 로봇 베이스 = 원점. 판은 로봇 앞(+x). 1행(백)이 로봇 쪽, a열이 로봇 왼쪽(+y).

마커 (ArUco DICT_4X4_50)
  id 0~3   판 마커: 판 네 귀퉁이 바깥 대각선 (0=a1쪽, 1=h1쪽, 2=h8쪽, 3=a8쪽). 판 종이에 같이 인쇄.
           -> 카메라 사진에서 칸 위치를 찾는 데 씀
  id 10~13 기준 마커: 로봇 기준 고정 위치 (책상에 붙임). 10=로봇 왼쪽, 11=로봇 오른쪽, 12=먼 오른쪽, 13=먼 왼쪽.
           -> 카메라가 로봇 기준으로 어디 있는지 계산 -> 판이 밀리거나 돌아간 만큼 칸 좌표를 자동 보정
  마커 그림의 위쪽이 +x(판 먼 쪽), 왼쪽이 +y(a열 쪽)를 향하게 놓는다.

출력 (--out 폴더)
  chess_world.sdf        판·기물·마커·카메라가 들어 있는 월드 (로봇은 launch가 추가)
  models/...             기물·판 모델 (spawn_pieces.sh 용)
  spawn_pieces.sh        다른 월드에 판·기물만 스폰할 때
  square_centers.json    칸 좌표, 기물 치수, 마커 위치, 카메라 정보 (chess_robot.py 가 읽음)

사용: python3 make_chess.py --board 8 --square 0.022 --gap 0.065 --out b8_22
"""
import argparse, json, math, os, textwrap

# ---- 기물 높이[m]. 반지름(바닥) = 칸 x RADIUS_RATIO. 실제 기물을 사면 재서 바꾸기
PIECE_HEIGHT = {"pawn": 0.025, "rook": 0.030, "knight": 0.032,
                "bishop": 0.035, "queen": 0.040, "king": 0.045}
# 집는 높이(기물 높이 대비). 머리·십자가가 아니라 몸통/목을 집도록
GRASP_RATIO = {"pawn": 0.50, "rook": 0.55, "knight": 0.45, "bishop": 0.50, "queen": 0.50, "king": 0.50}
PIECE_MASS = 0.010
RADIUS_RATIO = 0.33
BACK_RANK = ["rook", "knight", "bishop", "queen", "king", "bishop", "knight", "rook"]
FILES = "abcdefgh"
N = 8
COLOR = {"white": "0.95 0.93 0.86 1", "black": "0.10 0.10 0.10 1"}
# 판 색: 흰 기물·검은 기물이 둘 다 잘 보이도록 중간 밝기 두 색 (회청색 / 녹색). 흰 칸이 너무 밝으면 흰 기물과 헷갈림
SQ_COLOR = {"light": "0.68 0.74 0.80 1", "dark": "0.42 0.58 0.45 1"}

# ArUco DICT_4X4_50 (테두리 포함 6x6, '1' = 검정). OpenCV generateImageMarker 로 뽑은 값
ARUCO_BITS = {
    0: ["111111", "101001", "110101", "111001", "111011", "111111"],
    1: ["111111", "111111", "100001", "101101", "101011", "111111"],
    2: ["111111", "111001", "111001", "111011", "100101", "111111"],
    3: ["111111", "101101", "101101", "110111", "110011", "111111"],
    10: ["111111", "100001", "101101", "101101", "111101", "111111"],
    11: ["111111", "111101", "111101", "101011", "110001", "111111"],
    12: ["111111", "111111", "100011", "101001", "110001", "111111"],
    13: ["111111", "111011", "101011", "111111", "100001", "111111"],
}
BOARD_MARKER = 0.025      # 판 마커 한 변 [m]
BOARD_MARKER_GAP = 0.004  # 판 귀퉁이 ~ 마커 사이
REF_MARKER = 0.030        # 기준 마커 한 변


def square_center(file_idx, rank, s, gap):
    x = gap + (rank - 0.5) * s
    y = ((N - 1) / 2 - file_idx) * s
    return round(x, 5), round(y, 5)


def material(rgba, emissive=None):
    e = f"<emissive>{emissive}</emissive>" if emissive else ""
    return f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse><specular>0.05 0.05 0.05 1</specular>{e}</material>"


def _box_vis(name, pose, size, rgba):
    return f"""
      <visual name="{name}"><pose>{pose}</pose>
        <geometry><box><size>{size}</size></box></geometry>{material(rgba)}</visual>"""


def marker_visuals(prefix, mid, cx, cy, size, z0):
    """흰 바탕(조용한 여백 1칸) + 검은 칸들. 같은 줄의 연속 검은 칸은 상자 하나로 합침"""
    c = size / 6
    out = [_box_vis(f"{prefix}_bg", f"{cx:.5f} {cy:.5f} {z0 + 0.0002:.5f} 0 0 0",
                    f"{size + 2 * c:.5f} {size + 2 * c:.5f} 0.0004", "1 1 1 1")]
    for i, row in enumerate(ARUCO_BITS[mid]):
        j = 0
        while j < 6:
            if row[j] == "1":
                k = j
                while k < 6 and row[k] == "1":
                    k += 1
                x = cx + size / 2 - (i + 0.5) * c                 # 그림 위쪽 = +x
                y = cy + size / 2 - ((j + k) / 2) * c             # 그림 왼쪽 = +y
                out.append(_box_vis(f"{prefix}_r{i}_{j}", f"{x:.5f} {y:.5f} {z0 + 0.0005:.5f} 0 0 0",
                                    f"{c:.5f} {(k - j) * c:.5f} 0.0002", "0.02 0.02 0.02 1"))
                j = k
            else:
                j += 1
    return "".join(out)


def board_marker_centers(s):
    """판 중심 기준 판 마커 중심 (id -> (x,y))"""
    d = N / 2 * s + BOARD_MARKER_GAP + BOARD_MARKER / 2
    return {0: (-d, d), 1: (-d, -d), 2: (d, -d), 3: (d, d)}


def ref_marker_centers(s, gap):
    """로봇 기준 기준 마커 중심"""
    far = gap + N * s + 0.10
    y = N / 2 * s + 0.12
    return {10: (-0.03, y), 11: (-0.03, -y), 12: (far, -y), 13: (far, y)}


def board_model(s, thick, with_markers=True, name="chessboard"):
    links = []
    for f in range(N):
        for r in range(1, N + 1):
            light = (f + r) % 2 == 0          # a1(f=0,r=1) = 어두운 칸 (실제 체스판과 같게)
            cx = (r - (N + 1) / 2) * s
            cy = ((N - 1) / 2 - f) * s
            links.append(_box_vis(f"sq_{FILES[f]}{r}", f"{cx:.5f} {cy:.5f} {thick / 2:.5f} 0 0 0",
                                  f"{s:.5f} {s:.5f} {thick:.5f}", SQ_COLOR['light' if light else 'dark']))
    if with_markers:
        for mid, (mx, my) in board_marker_centers(s).items():
            links.append(f"""
      <visual name="paper_{mid}"><pose>{mx:.5f} {my:.5f} {thick / 2:.5f} 0 0 0</pose>
        <geometry><box><size>{BOARD_MARKER * 1.4:.5f} {BOARD_MARKER * 1.4:.5f} {thick:.5f}</size></box></geometry>{material('1 1 1 1')}</visual>""")
            links.append(marker_visuals(f"m{mid}", mid, mx, my, BOARD_MARKER, thick))
    W = N * s
    return f"""
  <model name="{name}">
    <static>true</static>
    <link name="board">
      <collision name="board_col">
        <pose>0 0 {thick / 2:.5f} 0 0 0</pose>
        <geometry><box><size>{W:.5f} {W:.5f} {thick:.5f}</size></box></geometry>
        <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction></surface>
      </collision>{''.join(links)}
    </link>
  </model>"""


# ------------------------------------------------------------------ 기물 모양
def _cyl(z0, z1, rad):
    return ("cyl", {"z0": z0, "z1": z1, "r": rad})


def _sph(zc, rad):
    return ("sph", {"z": zc, "r": rad})


def _box(x, y, z, sx, sy, sz, pitch=0.0):
    return ("box", {"x": x, "y": y, "z": z, "sx": sx, "sy": sy, "sz": sz, "pitch": pitch})


def _ell(zc, rx, rz):
    return ("ell", {"z": zc, "rx": rx, "rz": rz})


def part_sdf(part):
    """기물 부품 -> (SDF geometry, pose)"""
    k, p = part
    if k == "cyl":
        return (f"<cylinder><radius>{p['r']:.5f}</radius><length>{p['z1'] - p['z0']:.5f}</length></cylinder>",
                f"0 0 {(p['z0'] + p['z1']) / 2:.5f} 0 0 0")
    if k == "sph":
        return f"<sphere><radius>{p['r']:.5f}</radius></sphere>", f"0 0 {p['z']:.5f} 0 0 0"
    if k == "ell":
        return (f"<ellipsoid><radii>{p['rx']:.5f} {p['rx']:.5f} {p['rz']:.5f}</radii></ellipsoid>",
                f"0 0 {p['z']:.5f} 0 0 0")
    return (f"<box><size>{p['sx']:.5f} {p['sy']:.5f} {p['sz']:.5f}</size></box>",
            f"{p['x']:.5f} {p['y']:.5f} {p['z']:.5f} 0 {p['pitch']:.4f} 0")


def piece_parts(kind, s):
    """(모양 이름, geometry, pose) 목록. 모든 기물은 같은 바닥 받침 + 종류별 몸통/머리"""
    h = PIECE_HEIGHT[kind]; r = RADIUS_RATIO * s
    base = [_cyl(0, 0.18 * h, r), _cyl(0.18 * h, 0.26 * h, 0.85 * r)]
    if kind == "pawn":
        body = [_cyl(0.26 * h, 0.62 * h, 0.55 * r), _cyl(0.55 * h, 0.62 * h, 0.75 * r), _sph(h - 0.6 * r, 0.6 * r)]
    elif kind == "rook":
        body = [_cyl(0.26 * h, 0.78 * h, 0.72 * r), _cyl(0.78 * h, h - 0.0015, 0.9 * r)]
        for k in range(4):                                       # 성벽 톱니 4개
            a = k * math.pi / 2 + math.pi / 4
            body.append(_box(0.62 * r * math.cos(a), 0.62 * r * math.sin(a), h - 0.00075,
                             0.4 * r, 0.4 * r, 0.0015))
    elif kind == "knight":
        body = [_cyl(0.26 * h, 0.55 * h, 0.7 * r),
                _box(0.15 * r, 0, 0.66 * h, 0.9 * r, 0.75 * r, 0.25 * h, pitch=-0.25),   # 목
                _box(0.45 * r, 0, 0.86 * h, 1.3 * r, 0.65 * r, 0.26 * h, pitch=0.35),    # 머리(앞으로 숙임)
                _box(-0.1 * r, 0, h - 0.06 * h, 0.35 * r, 0.4 * r, 0.12 * h)]            # 귀
    elif kind == "bishop":
        body = [_cyl(0.26 * h, 0.62 * h, 0.55 * r), _cyl(0.55 * h, 0.62 * h, 0.75 * r),
                _ell(0.76 * h, 0.55 * r, 0.16 * h), _sph(h - 0.22 * r, 0.22 * r)]
    elif kind == "queen":
        body = [_cyl(0.26 * h, 0.72 * h, 0.58 * r), _cyl(0.66 * h, 0.72 * h, 0.8 * r),
                _cyl(0.72 * h, 0.88 * h, 0.7 * r), _cyl(0.88 * h, 0.92 * h, 0.85 * r), _sph(h - 0.25 * r, 0.25 * r)]
    else:  # king
        body = [_cyl(0.26 * h, 0.72 * h, 0.6 * r), _cyl(0.66 * h, 0.72 * h, 0.82 * r),
                _cyl(0.72 * h, 0.84 * h, 0.72 * r),
                _box(0, 0, (0.84 * h + h) / 2, 0.22 * r, 0.22 * r, 0.16 * h),             # 십자가 세로
                _box(0, 0, 0.93 * h, 0.22 * r, 0.75 * r, 0.05 * h)]                       # 십자가 가로
    return base + body


def piece_model(name, kind, color, s, pose=None, static=False):
    h = PIECE_HEIGHT[kind]; r = RADIUS_RATIO * s; m = PIECE_MASS
    ixx = m * (3 * r * r + h * h) / 12; izz = m * r * r / 2
    vis, col = [], []
    for i, part in enumerate(piece_parts(kind, s)):
        geo, p = part_sdf(part)
        cgeo, cp = geo, p
        if part[0] == "ell":          # 충돌 모양은 물리엔진이 확실히 지원하는 원기둥으로
            q = part[1]
            cgeo, cp = part_sdf(("cyl", {"z0": q["z"] - q["rz"], "z1": q["z"] + q["rz"], "r": q["rx"]}))
        vis.append(f"""
        <visual name="v{i}"><pose>{p}</pose><geometry>{geo}</geometry>{material(COLOR[color])}</visual>""")
        col.append(f"""
        <collision name="c{i}"><pose>{cp}</pose><geometry>{cgeo}</geometry>
          <surface><friction><ode><mu>1.2</mu><mu2>1.2</mu2></ode></friction></surface></collision>""")
    pz = f"<pose>{pose}</pose>" if pose else ""
    return f"""
  <model name="{name}">{pz}
    <static>{'true' if static else 'false'}</static>
    <link name="body">
      <inertial><pose>0 0 {h * 0.4:.5f} 0 0 0</pose><mass>{m}</mass>
        <inertia><ixx>{ixx:.3e}</ixx><iyy>{ixx:.3e}</iyy><izz>{izz:.3e}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
      </inertial>{''.join(vis)}{''.join(col)}
    </link>
  </model>"""


def ref_markers_model(s, gap):
    vis = [marker_visuals(f"ref{mid}", mid, x, y, REF_MARKER, 0.0) for mid, (x, y) in ref_marker_centers(s, gap).items()]
    return f"""
  <model name="ref_markers"><static>true</static><link name="l">{''.join(vis)}
  </link></model>"""


def camera_model(cam):
    return f"""
  <model name="chess_cam">
    <static>true</static>
    <pose>{cam['x']:.4f} {cam['y']:.4f} {cam['z']:.4f} 0 1.5707963 0</pose>
    <link name="link">
      <visual name="body"><pose>-0.02 0 0 0 0 0</pose><geometry><box><size>0.03 0.09 0.03</size></box></geometry>{material('0.15 0.15 0.15 1')}</visual>
      <sensor name="chess_cam" type="camera">
        <topic>{cam['topic']}</topic>
        <update_rate>{cam['rate']}</update_rate>
        <always_on>1</always_on>
        <camera>
          <horizontal_fov>{math.radians(cam['hfov_deg']):.6f}</horizontal_fov>
          <image><width>{cam['width']}</width><height>{cam['height']}</height><format>R8G8B8</format></image>
          <clip><near>0.05</near><far>3.0</far></clip>
        </camera>
      </sensor>
    </link>
  </model>"""


def start_position():
    out = []
    if N == 5:
        for f, kind in enumerate(["rook", "knight", "bishop", "queen", "king"]):
            out.append((kind, "white", f, 1)); out.append((kind, "black", f, 5))
        for f in range(5):
            out.append(("pawn", "white", f, 2)); out.append(("pawn", "black", f, 4))
        return out
    for f, kind in enumerate(BACK_RANK):
        out.append((kind, "white", f, 1)); out.append((kind, "black", f, 8))
    for f in range(8):
        out.append(("pawn", "white", f, 2)); out.append(("pawn", "black", f, 7))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--board", type=int, default=8, choices=[5, 8])
    ap.add_argument("--square", type=float, default=0.022, help="칸 한 변 [m]")
    ap.add_argument("--gap", type=float, default=0.065, help="로봇 베이스 중심 ~ 판 가까운 변 [m]")
    ap.add_argument("--thick", type=float, default=0.005, help="판 두께 [m]")
    ap.add_argument("--world", default="empty", help="월드 이름 (omx launch 기본과 같게 empty)")
    ap.add_argument("--board-shift", default="0,0,0", help="시뮬 판을 일부러 밀기 'dx_mm,dy_mm,deg' (비전 보정 시험용)")
    ap.add_argument("--cam-height", type=float, default=0.55, help="카메라 높이 [m]")
    ap.add_argument("--cam-hfov", type=float, default=78.0, help="카메라 가로 화각 [deg] (일반 1080p 웹캠 약 70~80)")
    ap.add_argument("--cam-res", default="1920x1080")
    ap.add_argument("--cam-rate", type=float, default=2.0, help="카메라 프레임/초 (VM이 느리면 1)")
    ap.add_argument("--out", default="b8_22")
    a = ap.parse_args()
    global N
    N = a.board
    s, gap, thick = a.square, a.gap, a.thick
    half = N / 2 * s
    md = os.path.join(a.out, "models"); os.makedirs(md, exist_ok=True)

    def write_model(name, body):
        d = os.path.join(md, name); os.makedirs(d, exist_ok=True)
        open(os.path.join(d, "model.sdf"), "w").write(f'<?xml version="1.0"?>\n<sdf version="1.9">{body}\n</sdf>\n')
        open(os.path.join(d, "model.config"), "w").write(
            f'<?xml version="1.0"?>\n<model><name>{name}</name><version>1.0</version><sdf version="1.9">model.sdf</sdf></model>\n')

    write_model("chessboard", board_model(s, thick))
    for color in ("white", "black"):
        for kind in PIECE_HEIGHT:
            write_model(f"{color}_{kind}", piece_model(f"{color}_{kind}", kind, color, s))

    centers = {f"{FILES[f]}{r}": {"x": square_center(f, r, s, gap)[0], "y": square_center(f, r, s, gap)[1], "z": thick}
               for f in range(N) for r in range(1, N + 1)}
    W, H = map(int, a.cam_res.lower().split("x"))
    cam = {"x": round(gap + half, 4), "y": 0.0, "z": a.cam_height, "rpy": [0, math.pi / 2, 0],
           "hfov_deg": a.cam_hfov, "width": W, "height": H, "rate": a.cam_rate, "topic": "/chess_cam/image",
           "note": "시뮬 카메라. 아래를 봄. 사진 위쪽 = +x(판 먼 쪽), 사진 왼쪽 = +y(a열 쪽)"}
    meta = {
        "board": N, "square_m": s, "gap_m": gap, "board_top_z_m": thick,
        "board_center_m": [round(gap + half, 5), 0.0],
        "piece_height_m": PIECE_HEIGHT,
        "piece_grasp_z_m": {k: round(thick + PIECE_HEIGHT[k] * GRASP_RATIO[k], 5) for k in PIECE_HEIGHT},
        "piece_radius_m": round(RADIUS_RATIO * s, 5),
        "grave_y0_m": round(half + BOARD_MARKER_GAP + BOARD_MARKER * 1.4 + 0.0085 + RADIUS_RATIO * s, 4),
        "markers": {
            "dictionary": "DICT_4X4_50",
            "board": {str(k): {"center": [round(v[0], 5), round(v[1], 5)], "size": BOARD_MARKER, "z": thick}
                      for k, v in board_marker_centers(s).items()},
            "robot": {str(k): {"center": [round(v[0], 5), round(v[1], 5)], "size": REF_MARKER, "z": 0.0}
                      for k, v in ref_marker_centers(s, gap).items()},
            "note": "board = 판 중심 기준 좌표, robot = 로봇 베이스 기준 좌표. 마커 그림 위쪽이 +x, 왼쪽이 +y",
        },
        "camera_sim": cam,
        "frame": "robot base: +x = toward board (rank 1 -> 8), +y = a-file side",
        "squares": centers,
    }
    json.dump(meta, open(os.path.join(a.out, "square_centers.json"), "w"), indent=1, ensure_ascii=False)

    # ---------------- 월드
    dx, dy, dth = [float(v) for v in a.board_shift.split(",")]
    bx, by = gap + half + dx / 1000, dy / 1000
    th = math.radians(dth)
    board_world = board_model(s, thick).replace(
        '<model name="chessboard">', f'<model name="chessboard">\n    <pose>{bx:.5f} {by:.5f} 0 0 0 {th:.5f}</pose>', 1)
    pieces = []
    for kind, color, f, r in start_position():
        x, y = square_center(f, r, s, gap)
        lx, ly = x - (gap + half), y                      # 판이 밀린 만큼 기물도 같이
        wx = bx + lx * math.cos(th) - ly * math.sin(th); wy = by + lx * math.sin(th) + ly * math.cos(th)
        pieces.append(piece_model(f"{color}_{kind}_{FILES[f]}{r}", kind, color, s,
                                  pose=f"{wx:.5f} {wy:.5f} {thick + 0.0005:.5f} 0 0 0"))
    world = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{a.world}">
    <physics name="1ms" type="ignored">
      <max_step_size>0.005</max_step_size><real_time_factor>1</real_time_factor><real_time_update_rate>500</real_time_update_rate>
    </physics>
    <plugin name="gz::sim::systems::Physics" filename="gz-sim-physics-system"/>
    <plugin name="gz::sim::systems::UserCommands" filename="gz-sim-user-commands-system"/>
    <plugin name="gz::sim::systems::SceneBroadcaster" filename="gz-sim-scene-broadcaster-system"/>
    <plugin name="gz::sim::systems::Contact" filename="gz-sim-contact-system"/>
    <plugin name="gz::sim::systems::Sensors" filename="gz-sim-sensors-system"><render_engine>ogre2</render_engine></plugin>
    <gravity>0 0 -9.8</gravity>
    <scene><ambient>0.5 0.5 0.5 1</ambient><background>0.7 0.7 0.7 1</background><shadows>true</shadows></scene>
    <gui fullscreen="0">
      <camera name="user_camera"><pose>{gap + half:.3f} -0.55 0.36 0 0.55 1.5708</pose></camera>
    </gui>
    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose><cast_shadows>true</cast_shadows>
      <diffuse>0.85 0.85 0.85 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.3 0.1 -0.95</direction>
    </light>
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry></collision>
      <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>10 10</size></plane></geometry>{material('0.72 0.70 0.66 1')}</visual>
    </link></model>
{board_world}
{ref_markers_model(s, gap)}
{camera_model(cam)}
{''.join(pieces)}
  </world>
</sdf>
"""
    open(os.path.join(a.out, "chess_world.sdf"), "w").write(world)

    spawns = [f'ros2 run ros_gz_sim create -world "$WORLD" -file "$M/chessboard/model.sdf" -name chessboard -x {gap + half:.5f} -y 0 -z 0']
    for kind, color, f, r in start_position():
        x, y = square_center(f, r, s, gap)
        spawns.append(f'ros2 run ros_gz_sim create -world "$WORLD" -file "$M/{color}_{kind}/model.sdf" '
                      f'-name {color}_{kind}_{FILES[f]}{r} -x {x:.5f} -y {y:.5f} -z {thick + 0.001:.5f}')
    sh = textwrap.dedent(f"""\
        #!/usr/bin/env bash
        # 이미 켜진 Gazebo world 에 판·기물만 스폰 (chess_world.sdf 로 켰으면 필요 없음)
        set -e
        WORLD="${{1:-{a.world}}}"
        M="$(cd "$(dirname "$0")" && pwd)/models"
        """) + "\n".join(spawns) + "\n"
    p = os.path.join(a.out, "spawn_pieces.sh"); open(p, "w").write(sh); os.chmod(p, 0o755)

    far = max((v["x"] ** 2 + v["y"] ** 2) ** 0.5 for v in centers.values())
    print(f"square={s * 100:.1f}cm board={N}x{N} ({N * s * 100:.1f}cm) gap={gap * 100:.1f}cm | farthest square {far * 100:.1f}cm"
          f" | camera {W}x{H} @ {a.cam_height * 100:.0f}cm | world -> {os.path.join(a.out, 'chess_world.sdf')}")


if __name__ == "__main__":
    main()
