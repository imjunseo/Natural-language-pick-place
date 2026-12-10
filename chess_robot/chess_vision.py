#!/usr/bin/env python3
"""
체스 로봇 비전 (OpenCV). 판 위에서 내려다보는 카메라 1대.

하는 일
  1) calibrate()   ArUco 마커로 카메라 위치를 구하고, 판이 로봇 기준으로 어디 있는지 계산 (칸 좌표 자동 보정)
                   - 기준 마커(id 10~13, 로봇 기준 고정)가 2개 이상 보이면: 판 위치·회전까지 측정
                   - 판 마커(id 0~3)만 보이면: 판은 설정값 위치라고 보고 카메라 위치만 계산
  2) learn()       시작 배치 사진으로 '빈칸(밝은/어두운) / 흰 기물 / 검은 기물' 색을 학습 (조명이 바뀌어도 그 자리에서 맞춤)
  3) read_state()  64칸을 '.', 'W', 'B' 로 읽기. 기물 종류는 안 봄 (처음 배치 + 수 기록으로 이미 앎)
  4) verify()      예상 판 상태와 비교 + 옮긴 기물이 칸 중심에서 몇 mm 벗어났는지
  5) detect_move() 사람이 손으로 둔 수를 이전 판과 비교해서 찾기

카메라 입력: RosImageSource(Gazebo/ROS 토픽), UsbSource(실제 웹캠), FileSource(사진 파일)
OpenCV 4.6(Ubuntu 24.04 apt)과 4.7 이상(ArucoDetector) 둘 다 동작.
"""
import math
import time
import subprocess
import numpy as np
import cv2
import chess

import make_chess

PIECE_KINDS = {chess.PAWN: "pawn", chess.KNIGHT: "knight", chess.BISHOP: "bishop",
               chess.ROOK: "rook", chess.QUEEN: "queen", chess.KING: "king"}
SAMPLE_Z = 0.015          # 칸 색을 볼 높이 (판 위 1.5 cm: 모든 기물 몸통 안)


# ====================================================================== 카메라
class Camera:
    def __init__(self, K, dist=None, size=(1920, 1080)):
        self.K = np.asarray(K, dtype=np.float64)
        self.dist = np.zeros(5) if dist is None else np.asarray(dist, dtype=np.float64).ravel()
        self.size = tuple(size)
        self.rvec = self.tvec = None

    @classmethod
    def from_hfov(cls, width, height, hfov_deg):
        f = (width / 2) / math.tan(math.radians(hfov_deg) / 2)
        return cls([[f, 0, (width - 1) / 2], [0, f, (height - 1) / 2], [0, 0, 1]], None, (width, height))

    @classmethod
    def from_file(cls, path):
        """OpenCV 캘리브레이션 결과 JSON: {"K": 3x3, "dist": [...], "size": [w, h]}"""
        import json
        d = json.load(open(path))
        return cls(d["K"], d.get("dist"), d.get("size", (1920, 1080)))

    def fit_to(self, w, h):
        """실제 사진 크기가 다르면 내부 파라미터를 비율대로 맞춤"""
        if (w, h) != self.size:
            sx, sy = w / self.size[0], h / self.size[1]
            self.K = self.K @ np.diag([sx, sy, 1.0]); self.size = (w, h)

    @property
    def R(self):
        return cv2.Rodrigues(self.rvec)[0]

    @property
    def center(self):
        return (-self.R.T @ self.tvec).ravel()

    def project(self, pts):
        pts = np.asarray(pts, dtype=np.float64).reshape(-1, 3)
        uv, _ = cv2.projectPoints(pts, self.rvec, self.tvec, self.K, self.dist)
        return uv.reshape(-1, 2)

    def backproject(self, uv, z):
        """사진 좌표 -> 로봇 기준 높이 z 평면 위의 (x, y)"""
        uv = np.asarray(uv, dtype=np.float64).reshape(-1, 1, 2)
        n = cv2.undistortPoints(uv, self.K, self.dist).reshape(-1, 2)
        rays = (self.R.T @ np.column_stack([n, np.ones(len(n))]).T).T
        c = self.center
        t = (z - c[2]) / rays[:, 2]
        return c[:2] + rays[:, :2] * t[:, None]


# ====================================================================== ArUco
def _make_detector():
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    if hasattr(cv2.aruco, "ArucoDetector"):                       # OpenCV 4.7+
        p = cv2.aruco.DetectorParameters()
        p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        det = cv2.aruco.ArucoDetector(d, p)
        return lambda g: det.detectMarkers(g)
    p = cv2.aruco.DetectorParameters_create()                      # OpenCV 4.6
    p.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    return lambda g: cv2.aruco.detectMarkers(g, d, parameters=p)


_DETECT = None


def detect_markers(img):
    """{id: 4x2 코너 (위왼쪽, 위오른쪽, 아래오른쪽, 아래왼쪽)}"""
    global _DETECT
    if _DETECT is None:
        _DETECT = _make_detector()
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    corners, ids, _ = _DETECT(g)
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)}


def marker_corners(cx, cy, size):
    """마커 그림 위쪽 = +x, 왼쪽 = +y 로 놓았을 때 네 코너 (검출 순서와 같음)"""
    h = size / 2
    return np.array([[cx + h, cy + h], [cx + h, cy - h], [cx - h, cy - h], [cx - h, cy + h]])


def fit_rigid2d(src, dst):
    """src(판 기준) -> dst(로봇 기준) 2D 회전+이동. (tx, ty, theta) 반환"""
    src, dst = np.asarray(src), np.asarray(dst)
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    c, s = math.cos(th), math.sin(th)
    t = md - np.array([[c, -s], [s, c]]) @ ms
    return float(t[0]), float(t[1]), th


# ====================================================================== 기물 모양 투영
def _part_points(kind, s, x0, y0, z0):
    """기물 부품별 표면 점들 (로봇 기준). 실루엣(볼록 껍질)을 만들 때 사용"""
    out = []
    ang = np.linspace(0, 2 * np.pi, 20, endpoint=False)
    ca, sa = np.cos(ang), np.sin(ang)
    for k, p in make_chess.piece_parts(kind, s):
        if k == "cyl":
            pts = [np.column_stack([x0 + p["r"] * ca, y0 + p["r"] * sa, np.full(20, z0 + z)]) for z in (p["z0"], p["z1"])]
        elif k in ("sph", "ell"):
            rx = p["r"] if k == "sph" else p["rx"]; rz = p["r"] if k == "sph" else p["rz"]
            pts = []
            for e in np.linspace(-1, 1, 7):
                rr = rx * math.sqrt(max(0.0, 1 - e * e))
                pts.append(np.column_stack([x0 + rr * ca, y0 + rr * sa, np.full(20, z0 + p["z"] + rz * e)]))
        else:
            c, s_ = math.cos(p["pitch"]), math.sin(p["pitch"])
            pts = []
            for dx in (-1, 1):
                for dy in (-1, 1):
                    for dz in (-1, 1):
                        lx, ly, lz = dx * p["sx"] / 2, dy * p["sy"] / 2, dz * p["sz"] / 2
                        pts.append([[x0 + p["x"] + lx * c + lz * s_, y0 + p["y"] + ly, z0 + p["z"] - lx * s_ + lz * c]])
        out.append(np.vstack(pts))
    return out


def silhouette(cam, kind, s, x, y, z0, shape, dilate_px=0):
    """기물이 (x,y)에 정확히 서 있을 때 사진에서 보일 모양 (uint8 마스크)"""
    m = np.zeros(shape[:2], np.uint8)
    for pts in _part_points(kind, s, x, y, z0):
        uv = cam.project(pts).astype(np.float32)
        hull = cv2.convexHull(uv).astype(np.int32)
        cv2.fillConvexPoly(m, hull, 255)
    if dilate_px > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * dilate_px + 1, 2 * dilate_px + 1))
        m = cv2.dilate(m, k)
    return m


# ====================================================================== 비전 본체
class ChessVision:
    def __init__(self, layout, camera):
        self.L = layout
        self.cam = camera
        self.model = None           # 색 모델 {class: (mean, std)}
        self.last = {}

    # ---------------------------------------------------------------- 1) 보정
    def calibrate(self, img, apply=True):
        """
        반환: {"ok", "mode", "found", "board_pose", "shift_mm", "rot_deg", "reproj_px", "text"}
        apply=True 면 layout 의 64칸 좌표를 측정값으로 바꿈
        """
        h, w = img.shape[:2]
        self.cam.fit_to(w, h)
        det = detect_markers(img)
        mk = self.L.meta["markers"]
        ref = {int(k): v for k, v in mk["robot"].items() if int(k) in det}
        brd = {int(k): v for k, v in mk["board"].items() if int(k) in det}
        res = {"ok": False, "found": sorted(det), "mode": None}
        if len(ref) >= 2:
            obj = np.vstack([np.column_stack([marker_corners(*v["center"], v["size"]), np.full(4, v["z"])]) for v in ref.values()])
            im = np.vstack([det[k] for k in ref]).astype(np.float64)
            ok, rv, tv = cv2.solvePnP(obj, im, self.cam.K, self.cam.dist, flags=cv2.SOLVEPNP_IPPE)
            ok, rv, tv = cv2.solvePnP(obj, im, self.cam.K, self.cam.dist, rv, tv, True, cv2.SOLVEPNP_ITERATIVE)
            self.cam.rvec, self.cam.tvec = rv, tv
            if len(brd) >= 2:
                for _ in range(2):   # 판 위치 추정 -> 모든 점으로 카메라 다시 맞춤 -> 판 위치 다시
                    src = np.vstack([marker_corners(*v["center"], v["size"]) for v in brd.values()])
                    dst = np.vstack([self.cam.backproject(det[k], v["z"]) for k, v in brd.items()])
                    bx, by, th = fit_rigid2d(src, dst)
                    c, s_ = math.cos(th), math.sin(th)
                    bobj = np.column_stack([bx + src[:, 0] * c - src[:, 1] * s_, by + src[:, 0] * s_ + src[:, 1] * c,
                                            np.full(len(src), self.L.top)])
                    allobj = np.vstack([obj, bobj])
                    allim = np.vstack([im, np.vstack([det[k] for k in brd])])
                    _, rv, tv = cv2.solvePnP(allobj, allim, self.cam.K, self.cam.dist, rv, tv, True, cv2.SOLVEPNP_ITERATIVE)
                    self.cam.rvec, self.cam.tvec = rv, tv
                res["mode"] = "robot+board"
                res["board_pose"] = (bx, by, th)
                err = np.linalg.norm(self.cam.project(allobj) - allim, axis=1).mean()
            else:
                res["mode"] = "robot_only"
                res["board_pose"] = self.L.pose
                err = np.linalg.norm(self.cam.project(obj) - im, axis=1).mean()
        elif len(brd) >= 2:
            src = np.vstack([marker_corners(*v["center"], v["size"]) for v in brd.values()])
            bx, by, th = self.L.pose
            c, s_ = math.cos(th), math.sin(th)
            obj = np.column_stack([bx + src[:, 0] * c - src[:, 1] * s_, by + src[:, 0] * s_ + src[:, 1] * c,
                                   np.full(len(src), self.L.top)])
            im = np.vstack([det[k] for k in brd]).astype(np.float64)
            ok, rv, tv = cv2.solvePnP(obj, im, self.cam.K, self.cam.dist, flags=cv2.SOLVEPNP_IPPE)
            self.cam.rvec, self.cam.tvec = rv, tv
            res["mode"] = "board_only"
            res["board_pose"] = self.L.pose
            err = np.linalg.norm(self.cam.project(obj) - im, axis=1).mean()
        else:
            res["text"] = f"마커를 충분히 찾지 못했습니다 (찾은 id: {sorted(det) or '없음'}). 판 마커 0~3 중 2개 이상 필요."
            return res
        res["ok"] = True
        res["reproj_px"] = float(err)
        bx, by, th = res["board_pose"]
        res["shift_mm"] = ((bx - self.L.center0[0]) * 1000, (by - self.L.center0[1]) * 1000)
        res["rot_deg"] = math.degrees(th)
        if apply and res["mode"] == "robot+board":
            self.L.set_board_pose(bx, by, th)
        if res["mode"] == "robot+board":
            res["text"] = (f"판 위치 측정: 설정값보다 x {res['shift_mm'][0]:+.1f} mm, y {res['shift_mm'][1]:+.1f} mm, "
                           f"회전 {res['rot_deg']:+.2f}도 (마커 오차 {err:.2f} px)")
        elif res["mode"] == "robot_only":
            res["text"] = "판 마커가 안 보여서 판 위치는 설정값을 씁니다."
        else:
            res["text"] = f"기준 마커(10~13)가 안 보여서 판 위치는 설정값으로 보고 카메라만 맞췄습니다 (마커 오차 {err:.2f} px)."
        self.last["calib"] = res
        return res

    def board_corners_robot(self):
        """판 바깥 귀퉁이 4개 (a1, h1, h8, a8 순서) 로봇 기준 좌표"""
        h = self.L.n / 2 * self.L.s
        return np.array([[*self.L.board_to_robot(lx, ly), self.L.top]
                         for lx, ly in ((-h, h), (-h, -h), (h, -h), (h, h))])

    def calibrate_points(self, img, corners_uv):
        """
        마커 없이 사람이 클릭한 판 귀퉁이 4개로 보정 (비상용).
        corners_uv: 사진 좌표 4개, 순서 a1 귀퉁이 -> h1 -> h8 -> a8 (판 바깥 모서리)
        판은 설정값 위치에 있다고 보고 카메라 위치만 계산
        """
        h, w = img.shape[:2]
        self.cam.fit_to(w, h)
        obj = self.board_corners_robot()
        im = np.asarray(corners_uv, dtype=np.float64).reshape(4, 2)
        ok, rv, tv = cv2.solvePnP(obj, im, self.cam.K, self.cam.dist, flags=cv2.SOLVEPNP_IPPE)
        if not ok:
            return {"ok": False, "text": "클릭한 점으로 카메라 위치를 계산하지 못했습니다."}
        try:   # 위에서 거의 수직으로 볼 때 IPPE 해가 흔들릴 수 있어서 한 번 더 다듬기
            ok2, rv2, tv2 = cv2.solvePnP(obj, im, self.cam.K, self.cam.dist, rv, tv, True, cv2.SOLVEPNP_ITERATIVE)
            if ok2:
                e1 = np.linalg.norm(cv2.projectPoints(obj, rv, tv, self.cam.K, self.cam.dist)[0].reshape(-1, 2) - im, axis=1).mean()
                e2 = np.linalg.norm(cv2.projectPoints(obj, rv2, tv2, self.cam.K, self.cam.dist)[0].reshape(-1, 2) - im, axis=1).mean()
                if e2 < e1:
                    rv, tv = rv2, tv2
        except cv2.error:
            pass
        self.cam.rvec, self.cam.tvec = rv, tv
        err = float(np.linalg.norm(self.cam.project(obj) - im, axis=1).mean())
        res = {"ok": True, "mode": "click", "board_pose": self.L.pose, "reproj_px": err, "shift_mm": (0.0, 0.0),
               "rot_deg": 0.0, "found": [],
               "text": f"4점 클릭으로 보정했습니다 (판은 설정값 위치로 봄, 클릭 오차 {err:.1f} px)"}
        if err > 8:
            res["text"] += " — 오차가 큽니다. 순서(a1→h1→h8→a8)가 맞는지 확인해 주세요."
        self.last["calib"] = res
        return res

    # ---------------------------------------------------------------- 색 샘플
    def _lab(self, img):
        return cv2.cvtColor(cv2.GaussianBlur(img, (3, 3), 0), cv2.COLOR_BGR2LAB).astype(np.float32)

    def _square_pts(self, sq):
        c = self.L.sq[sq]
        a = np.linspace(0, 2 * np.pi, 8, endpoint=False)
        rr = 0.0025
        xs = np.r_[c["x"], c["x"] + rr * np.cos(a)]; ys = np.r_[c["y"], c["y"] + rr * np.sin(a)]
        return np.column_stack([xs, ys, np.full(len(xs), self.L.top + SAMPLE_Z)])

    def _ref_levels(self, lab):
        """판 마커의 흰 여백과 검은 테두리 밝기 -> 조명이 바뀌어도 밝기(L)를 같은 기준으로 맞춤"""
        h, w = lab.shape[:2]
        if not self.L.meta.get("markers", {}).get("board"):      # 마커 없는 실물 판: 밝기 보정 안 함
            return 255.0, 0.0
        whites, blacks = [], []
        for v in self.L.meta["markers"]["board"].values():
            cx, cy = self.L.board_to_robot(*v["center"])
            m = v["size"]; cell = m / 6
            for rad, bucket in ((m / 2 + cell / 2, whites), (m / 2 - cell / 2, blacks)):
                for a in np.linspace(0, 2 * np.pi, 16, endpoint=False):
                    # 정사각형 테두리 위의 점 (판 회전 반영)
                    ux, uy = math.cos(a), math.sin(a)
                    k = rad / max(abs(ux), abs(uy))
                    lx, ly = ux * k, uy * k
                    th = self.L.pose[2]
                    bucket.append([cx + lx * math.cos(th) - ly * math.sin(th), cy + lx * math.sin(th) + ly * math.cos(th), self.L.top])
        uv = self.cam.project(np.vstack([whites, blacks]))
        u = np.clip(np.round(uv[:, 0]).astype(int), 0, w - 1); vv = np.clip(np.round(uv[:, 1]).astype(int), 0, h - 1)
        Ls = lab[vv, u, 0]
        lw, lb = np.median(Ls[:len(whites)]), np.median(Ls[len(whites):])
        return (lw, lb) if lw - lb > 40 else (255.0, 0.0)

    def features(self, img):
        lab = self._lab(img)
        lw, lb = self._ref_levels(lab)
        h, w = lab.shape[:2]
        names = list(self.L.sq)
        uv = self.cam.project(np.vstack([self._square_pts(n) for n in names])).reshape(len(names), -1, 2)
        out = {}
        for n, pts in zip(names, uv):
            u = np.clip(np.round(pts[:, 0]).astype(int), 0, w - 1); v = np.clip(np.round(pts[:, 1]).astype(int), 0, h - 1)
            f = np.median(lab[v, u], axis=0)
            f[0] = (f[0] - lb) / (lw - lb) * 255.0
            out[n] = f
        self._levels = (lw, lb)
        return out

    # ---------------------------------------------------------------- 2) 학습
    def learn(self, img, board=None):
        """board(기본: 시작 배치)를 정답으로 4가지 색 학습"""
        board = board or chess.Board()
        f = self.features(img)
        groups = {"W": [], "B": [], "e_light": [], "e_dark": []}
        for n, v in f.items():
            p = board.piece_at(chess.parse_square(n))
            if p:
                groups["W" if p.color else "B"].append(v)
            else:
                sq = chess.parse_square(n)
                light = (chess.square_file(sq) + chess.square_rank(sq)) % 2 == 1
                groups["e_light" if light else "e_dark"].append(v)
        self.model = {k: (np.mean(v, 0), np.maximum(np.std(v, 0), 4.0)) for k, v in groups.items() if v}
        # 학습한 색끼리 너무 비슷하면 경고 (예: 검은 기물과 어두운 칸)
        warn = []
        keys = list(self.model)
        for i in range(len(keys)):
            for j in range(i + 1, len(keys)):
                a, b = self.model[keys[i]], self.model[keys[j]]
                d = np.linalg.norm((a[0] - b[0]) / np.maximum(a[1], b[1]))
                if d < 4:
                    warn.append(f"{keys[i]}와 {keys[j]} 색이 비슷함 (구분도 {d:.1f})")
        return warn

    def adapt(self, img, board, rate=0.3):
        """확인이 끝난(맞는) 판 상태로 색 모델을 조금씩 갱신 -> 조명이 천천히 바뀌어도 따라감"""
        if self.model is None:
            return
        f = self.features(img)
        groups = {"W": [], "B": [], "e_light": [], "e_dark": []}
        for n, v in f.items():
            sq = chess.parse_square(n); p = board.piece_at(sq)
            if p:
                groups["W" if p.color else "B"].append(v)
            else:
                light = (chess.square_file(sq) + chess.square_rank(sq)) % 2 == 1
                groups["e_light" if light else "e_dark"].append(v)
        for k, v in groups.items():
            if v and k in self.model:
                m, s = self.model[k]
                self.model[k] = ((1 - rate) * m + rate * np.mean(v, 0), s)

    def _classify(self, v):
        d = {k: float(np.sum(((v - m) / s) ** 2)) for k, (m, s) in self.model.items()}
        best = min(d, key=d.get)
        second = min(x for k, x in d.items() if k != best and not (k.startswith("e_") and best.startswith("e_"))) \
            if len(d) > 1 else 1e9
        label = "." if best.startswith("e_") else best
        return label, math.sqrt(second) - math.sqrt(d[best])

    # ---------------------------------------------------------------- 3) 판 읽기
    def read_state(self, img):
        """{칸: ('.'|'W'|'B', 확신도)}"""
        if self.model is None:
            raise RuntimeError("색 학습(learn)을 먼저 해야 합니다.")
        return {n: self._classify(v) for n, v in self.features(img).items()}

    @staticmethod
    def expected(board):
        return {chess.square_name(sq): ("." if board.piece_at(sq) is None else ("W" if board.piece_at(sq).color else "B"))
                for sq in chess.SQUARES}

    # ---------------------------------------------------------------- 3-2) 기물 실제 위치 찾기 (실물용)
    def locate(self, img, sq, color, z_rel=0.03, search=0.75):
        """
        sq 근처에서 color(True=흰) 기물의 실제 위치를 찾음 (칸 중심 기준 어긋난 정도).
        학습한 색 모델로 그 색 픽셀만 골라, 칸 중심에 가장 가까운 덩어리의 무게중심을
        판 위 z_rel 높이 평면으로 되돌려 계산. 반환 {"dx","dy" [m], "area" [px], "uv"} 또는 None
        """
        if self.model is None:
            return None
        cls = "W" if color else "B"
        other = "B" if color else "W"
        s = self.L.s
        c = self.L.sq[sq]
        z = self.L.top + z_rel
        ring = [[c["x"] + dx * search * s, c["y"] + dy * search * s, z] for dx in (-1, 0, 1) for dy in (-1, 0, 1)]
        uv = self.cam.project(ring)
        h, w = img.shape[:2]
        x0, y0 = np.clip(np.floor(uv.min(0)).astype(int) - 4, 0, [w - 1, h - 1])
        x1, y1 = np.clip(np.ceil(uv.max(0)).astype(int) + 4, 1, [w, h])
        if x1 - x0 < 8 or y1 - y0 < 8:
            return None
        crop = img[y0:y1, x0:x1]
        lab = cv2.cvtColor(cv2.GaussianBlur(crop, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)
        lw, lb = getattr(self, "_levels", (255.0, 0.0))
        lab[..., 0] = (lab[..., 0] - lb) / (lw - lb) * 255.0
        d = {k: np.sum(((lab - m) / sd) ** 2, axis=2) for k, (m, sd) in self.model.items()}
        empty = np.minimum(d.get("e_light", np.inf), d.get("e_dark", np.inf))
        mask = (d[cls] < empty) & (d[cls] < d.get(other, np.inf))
        # 찾는 범위: 칸 중심에서 search*칸 이내 (그 높이 평면 기준)
        yy, xx = np.mgrid[y0:y1, x0:x1]
        pts = self.cam.backproject(np.column_stack([xx.ravel(), yy.ravel()]).astype(np.float64), z)
        near = (np.hypot(pts[:, 0] - c["x"], pts[:, 1] - c["y"]) < search * s).reshape(mask.shape)
        mask = (mask & near).astype(np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)).astype(bool)
        P = pts.reshape(mask.shape[0], mask.shape[1], 2)[mask]          # 그 색 픽셀들의 평면 좌표
        cu, cv_ = self.cam.project([[c["x"], c["y"], z]])[0]
        px_per_m = np.linalg.norm(self.cam.project([[c["x"] + 0.01, c["y"], z]])[0] - [cu, cv_]) / 0.01
        min_n = 0.15 * math.pi * (0.010 * px_per_m) ** 2               # 기물 윗부분 반지름 1 cm 의 15%
        if len(P) < min_n:
            return None
        # mean-shift: 칸 중심에서 시작해 '반지름 r 안의 그 색 픽셀 평균'으로 몇 번 이동 -> 옆 칸 기물에 덜 끌려감
        est = np.array([c["x"], c["y"]])
        r = 0.42 * s
        for _ in range(8):
            sel = np.hypot(P[:, 0] - est[0], P[:, 1] - est[1]) < r
            if sel.sum() < min_n:
                return None
            new = P[sel].mean(0)
            if np.hypot(*(new - est)) < 2e-4:
                est = new; break
            est = new
        area = int((np.hypot(P[:, 0] - est[0], P[:, 1] - est[1]) < r).sum())
        u, v = self.cam.project([[est[0], est[1], z]])[0]
        return {"dx": float(est[0] - c["x"]), "dy": float(est[1] - c["y"]), "area": area, "uv": (float(u), float(v))}

    # ---------------------------------------------------------------- 4) 확인
    def piece_offset(self, img, sq_name, piece, board):
        """sq 의 기물이 칸 중심에서 벗어난 정도 (dx, dy) mm. 못 찾으면 None"""
        kind = PIECE_KINDS[piece.piece_type]
        cls = "W" if piece.color else "B"
        c = self.L.sq[sq_name]
        s = self.L.s
        exp = silhouette(self.cam, kind, s, c["x"], c["y"], self.L.top, img.shape)
        px_per_m = np.linalg.norm(self.cam.project([[c["x"], c["y"], self.L.top], [c["x"] + 0.01, c["y"], self.L.top]])[1]
                                  - self.cam.project([[c["x"], c["y"], self.L.top]])[0]) / 0.01
        roi = silhouette(self.cam, kind, s, c["x"], c["y"], self.L.top, img.shape, dilate_px=int(0.006 * px_per_m))
        for sq, p in board.piece_map().items():                    # 옆 칸 기물 영역은 빼기
            n = chess.square_name(sq)
            if n == sq_name:
                continue
            cc = self.L.sq[n]
            if abs(cc["x"] - c["x"]) < 1.6 * s and abs(cc["y"] - c["y"]) < 1.6 * s:
                roi &= ~silhouette(self.cam, PIECE_KINDS[p.piece_type], s, cc["x"], cc["y"], self.L.top, img.shape, 2)
        ys, xs = np.nonzero(roi)
        if len(xs) == 0:
            return None
        full = self._lab(img)
        lw, lb = self._ref_levels(full)
        lab = full[ys, xs].copy()
        lab[:, 0] = (lab[:, 0] - lb) / (lw - lb) * 255.0
        d = {k: np.sum(((lab - m) / sd) ** 2, axis=1) for k, (m, sd) in self.model.items()}
        empty = np.minimum(d.get("e_light", np.inf), d.get("e_dark", np.inf))
        other = d["B" if cls == "W" else "W"]
        sel = (d[cls] < empty) & (d[cls] < other)
        if sel.sum() < 0.3 * np.count_nonzero(exp):
            return None
        obs_uv = np.array([xs[sel].mean(), ys[sel].mean()])
        eys, exs = np.nonzero(exp)
        exp_uv = np.array([exs.mean(), eys.mean()])
        zmid = self.L.top + self.L.h[kind] * 0.4
        p_obs, p_exp = self.cam.backproject(np.vstack([obs_uv, exp_uv]), zmid)
        return tuple(((p_obs - p_exp) * 1000).tolist())

    def verify(self, img, board, check_squares=(), tol_mm=3.0):
        """
        예상(board)과 사진 비교.
        반환 {"ok", "mismatch": [(칸, 예상, 보임)], "offsets": {칸: (dx,dy,거리)}, "text"}
        check_squares: 중심 오차를 잴 칸 (방금 놓은 칸)
        """
        st = self.read_state(img)
        exp = self.expected(board)
        mism = [(n, exp[n], st[n][0]) for n in exp if st[n][0] != exp[n]]
        offs = {}
        for n in check_squares:
            p = board.piece_at(chess.parse_square(n))
            if p is None or any(m[0] == n for m in mism):
                continue
            o = self.piece_offset(img, n, p, board)
            if o is not None:
                offs[n] = (o[0], o[1], math.hypot(*o))
        bad_off = {n: v for n, v in offs.items() if v[2] > tol_mm}
        ok = not mism and not bad_off
        lab = {".": "빈칸", "W": "흰 기물", "B": "검은 기물"}
        parts = []
        if mism:
            parts.append("판 상태 불일치: " + ", ".join(f"{n}(예상 {lab[e]}, 보임 {lab[s]})" for n, e, s in mism))
        if bad_off:
            parts.append("칸 중심에서 벗어남: " + ", ".join(f"{n} {v[2]:.1f} mm" for n, v in bad_off.items()))
        if ok:
            parts.append("카메라 확인: 판 상태 일치" + (
                f" (놓은 기물 중심 오차 " + ", ".join(f"{n} {v[2]:.1f} mm" for n, v in offs.items()) + ")" if offs else ""))
        self.last["state"] = st; self.last["offsets"] = offs
        return {"ok": ok, "mismatch": mism, "offsets": offs, "text": " / ".join(parts)}

    # ---------------------------------------------------------------- 5) 사람 수 인식
    def detect_move(self, img, board):
        """
        사진과 board(수 두기 전)를 비교해 합법 수 찾기.
        반환 {"status": "ok"|"ask"|"none"|"same", "moves": [...], "changed": [...], "text"}
        """
        st = {n: v[0] for n, v in self.read_state(img).items()}
        before = self.expected(board)
        changed = sorted(n for n in st if st[n] != before[n])
        if not changed:
            return {"status": "same", "moves": [], "changed": [], "text": "판에 바뀐 곳이 없습니다."}
        hits = []
        for mv in board.legal_moves:
            b = board.copy(stack=False); b.push(mv)
            if self.expected(b) == st:
                hits.append(mv)
        if len(hits) == 1:
            return {"status": "ok", "moves": hits, "changed": changed, "text": ""}
        if len(hits) > 1:
            return {"status": "ask", "moves": hits, "changed": changed, "text": "가능한 수가 여러 개입니다(승격 종류 등)."}
        return {"status": "none", "moves": [], "changed": changed,
                "text": f"바뀐 칸 {', '.join(changed)} 에 맞는 합법 수가 없습니다. 기물을 다시 확인해 주세요."}

    # ---------------------------------------------------------------- 디버그 그림
    def draw_debug(self, img, path="vision_debug.jpg"):
        out = img.copy()
        for k, c in detect_markers(img).items():
            cv2.polylines(out, [c.astype(np.int32)], True, (0, 0, 255), 2)
            cv2.putText(out, str(k), tuple(c[0].astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        s = self.L.s
        for n, c in self.L.sq.items():
            corners = [[c["x"] + dx * s / 2, c["y"] + dy * s / 2, self.L.top] for dx, dy in ((1, 1), (1, -1), (-1, -1), (-1, 1))]
            cv2.polylines(out, [self.cam.project(corners).astype(np.int32)], True, (255, 200, 0), 1)
            if "state" in self.last:
                lab_, conf = self.last["state"][n]
                u, v = self.cam.project([[c["x"], c["y"], self.L.top + SAMPLE_Z]])[0].astype(int)
                col = {".": (0, 200, 0), "W": (255, 0, 255), "B": (0, 128, 255)}[lab_]
                cv2.putText(out, lab_, (u - 6, v + 6), cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
        cv2.imwrite(path, out)
        return path


# ====================================================================== 4점 클릭 창
def click_corners(img, max_w=1400):
    """
    사진을 띄우고 판 바깥 귀퉁이 4개를 a1 -> h1 -> h8 -> a8 순서로 클릭받음.
    되돌리기: 오른쪽 클릭 또는 Backspace, 완료: 4번째 클릭 후 Enter, 취소: Esc. 반환: 4x2 또는 None
    """
    s = min(1.0, max_w / img.shape[1])
    view = cv2.resize(img, None, fx=s, fy=s) if s < 1 else img.copy()
    pts = []
    names = ["a1 귀퉁이", "h1 귀퉁이", "h8 귀퉁이", "a8 귀퉁이"]
    names_en = ["a1 corner", "h1 corner", "h8 corner", "a8 corner"]
    win = "click board corners"

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((x / s, y / s))
        elif ev == cv2.EVENT_RBUTTONDOWN and pts:
            pts.pop()

    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, on_mouse)
    print("   사진 창에서 판 바깥 귀퉁이를 a1 -> h1 -> h8 -> a8 순서로 클릭 (되돌리기: 오른쪽 클릭, 완료: Enter, 취소: Esc)")
    while True:
        v = view.copy()
        for i, (x, y) in enumerate(pts):
            cv2.circle(v, (int(x * s), int(y * s)), 6, (0, 0, 255), 2)
            cv2.putText(v, names_en[i][:2], (int(x * s) + 8, int(y * s) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        msg = f"click {names_en[len(pts)]}" if len(pts) < 4 else "Enter = done, right-click = undo"
        cv2.putText(v, msg, (15, 35), cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 0, 255), 2)
        cv2.imshow(win, v)
        k = cv2.waitKey(30) & 0xFF
        if k == 27:
            pts = None
            break
        if k in (8, 127) and pts:
            pts.pop()
        if k in (13, 10) and len(pts) == 4:
            break
    cv2.destroyWindow(win)
    return None if pts is None else np.array(pts)


# ====================================================================== 카메라 입력
class FileSource:
    def __init__(self, path):
        self.path = path

    def grab(self, **_):
        img = cv2.imread(self.path)
        if img is None:
            raise RuntimeError(f"사진을 못 읽었습니다: {self.path}")
        return img

    def close(self):
        pass


class UsbSource:
    """실제 USB 웹캠 (FHD 1080p). index: /dev/videoN 의 N"""

    def __init__(self, index=0, width=1920, height=1080):
        import sys
        backend = (cv2.CAP_V4L2 if sys.platform.startswith("linux") else
                   cv2.CAP_AVFOUNDATION if sys.platform == "darwin" else cv2.CAP_ANY)   # 리눅스 / 맥 / 그 외
        self.cap = cv2.VideoCapture(index, backend)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # 1080p 30fps 는 보통 MJPG 필요
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        if not self.cap.isOpened():
            raise RuntimeError(f"카메라 {index}번을 열 수 없습니다. (맥은 0번이 내장 카메라일 수 있어 1번도 시도, 카메라 권한 확인)")

    def grab(self, fresh=5, **_):
        for _ in range(fresh):           # 버퍼에 쌓인 옛날 프레임 버리기
            self.cap.grab()
        ok, img = self.cap.read()
        if not ok:
            raise RuntimeError("카메라에서 사진을 못 받았습니다.")
        return img

    def close(self):
        self.cap.release()


class RosImageSource:
    """Gazebo 카메라 (gz 토픽 -> ros_gz_bridge -> sensor_msgs/Image). 브리지는 필요하면 직접 실행"""

    def __init__(self, node, rclpy, topic="/chess_cam/image", start_bridge=True, timeout=15.0):
        from sensor_msgs.msg import Image
        from rclpy.qos import qos_profile_sensor_data
        self.node, self.rclpy, self.topic = node, rclpy, topic
        self.msg, self.count, self.bridge = None, 0, None
        node.create_subscription(Image, topic, self._cb, qos_profile_sensor_data)
        end = time.time() + 2.0
        while time.time() < end and node.count_publishers(topic) == 0:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.count_publishers(topic) == 0 and start_bridge:
            self.bridge = subprocess.Popen(
                ["ros2", "run", "ros_gz_bridge", "parameter_bridge", f"{topic}@sensor_msgs/msg/Image[gz.msgs.Image"],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        end = time.time() + timeout
        while self.msg is None and time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if self.msg is None:
            self.close()
            raise RuntimeError(f"{topic} 에서 사진이 안 옵니다. chess_world.sdf(카메라 포함)로 Gazebo를 켰는지 확인해 주세요.")

    def _cb(self, msg):
        self.msg = msg; self.count += 1

    def grab(self, fresh=2, timeout=10.0, **_):
        """지금부터 새로 들어온 프레임 fresh 장을 기다린 뒤 최신 사진"""
        start = self.count
        end = time.time() + timeout
        while self.count < start + fresh and time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        m = self.msg
        a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
        return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding.lower().startswith("rgb") else a.copy()

    def close(self):
        if self.bridge:
            self.bridge.terminate()
            self.bridge = None
