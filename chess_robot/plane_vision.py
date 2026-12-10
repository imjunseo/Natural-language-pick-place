#!/usr/bin/env python3
"""
실물 나무판용 비전 (마커 없음, 판이 두 쪽으로 접히는 판, 카메라가 낮아서 원근이 큼).

ChessVision(시뮬/마커용)과 같은 인터페이스(read_state / verify / detect_move / locate / learn / draw_debug)를
쓰지만, 칸 위치와 판정 방법이 다르다.

1) 칸 위치: 빈 판 사진에서 사람이 귀퉁이 8개를 클릭 -> 판 반쪽마다 호모그래피(사진 <-> 판 평면)
     위쪽 반(1~4랭크): a1, h1, h4, a4 귀퉁이 / 아래쪽 반(5~8랭크): a5, h5, h8, a8 귀퉁이
     (접힌 판은 두 반쪽이 조금 어긋나 있어서 4점 하나로는 안 맞음)
2) 칸에 기물이 있는지: 빈 판 사진(기준)과 지금 사진의 차이. 나무결/칸 색과 상관없이 동작
3) 흰/검: 바뀐 픽셀의 밝기 (시작 배치에서 기준값을 배움)
4) 기물 실제 위치(locate): 바뀐 픽셀 덩어리의 중심 - (시작 배치에서 배운) 원근 때문에 생기는 치우침
"""
import json
import math
import os
import cv2
import numpy as np
import chess

from chess_vision import ChessVision

FILES = "abcdefgh"
CLICK_NAMES = ["a1", "h1", "h4", "a4", "a5", "h5", "h8", "a8"]


class PlaneVision(ChessVision):
    def __init__(self, layout, camera=None):
        super().__init__(layout, camera)
        self.H = None             # [위쪽 반, 아래쪽 반] 판 평면(판 기준 m) -> 사진
        self.Hi = None
        self.empty = None         # 빈 판 사진 (Lab, float32, 흐리게)
        self.th_occ = 18.0        # 칸 차이 문턱값 (learn 에서 다시 정함)
        self.th_pix = 25.0        # 픽셀 차이 문턱값
        self.th_L = 120.0         # 흰/검 나누는 밝기
        self.bias = None          # 원근 치우침 모델 (k, cx, cy): bias = k * (p - c)

    # ---------------------------------------------------------------- 보정
    def board_click_pts(self):
        """클릭할 8점의 판 기준 좌표 (판 중심 원점, +x = 8랭크 쪽, +y = a열 쪽)"""
        h = self.L.n / 2 * self.L.s
        return np.array([[-h, h], [-h, -h], [0, -h], [0, h],          # a1 h1 h4 a4 (위쪽 반)
                         [0, h], [0, -h], [h, -h], [h, h]])            # a5 h5 h8 a8 (아래쪽 반)

    def set_clicks(self, uv8):
        self._bmask = None
        uv8 = np.asarray(uv8, np.float64).reshape(8, 2)
        bp = self.board_click_pts()
        self.H, self.Hi = [], []
        for k in (0, 1):
            H, _ = cv2.findHomography(bp[4 * k:4 * k + 4], uv8[4 * k:4 * k + 4])
            self.H.append(H); self.Hi.append(np.linalg.inv(H))
        self.clicks = uv8
        return {"ok": True, "text": "귀퉁이 8점으로 칸 위치를 맞췄습니다."}

    def set_empty(self, img):
        self._empty_bgr = img.copy()
        self.empty = self._labf(img)

    def save(self, folder):
        json.dump({"clicks": self.clicks.tolist(), "th_occ": self.th_occ, "th_pix": self.th_pix, "th_L": self.th_L,
                   "bias": self.bias}, open(os.path.join(folder, "vision_calib.json"), "w"))
        if self.empty is not None:
            cv2.imwrite(os.path.join(folder, "empty_board.png"), self._empty_bgr)

    def load(self, folder):
        p = os.path.join(folder, "vision_calib.json")
        if not os.path.exists(p):
            return False
        d = json.load(open(p))
        self.set_clicks(d["clicks"])
        self.th_occ, self.th_pix, self.th_L = d.get("th_occ", 18.0), d.get("th_pix", 25.0), d.get("th_L", 120.0)
        self.bias = d.get("bias")
        e = os.path.join(folder, "empty_board.png")
        if os.path.exists(e):
            img = cv2.imread(e)
            self._empty_bgr = img
            self.empty = self._labf(img)
        return True

    # ---------------------------------------------------------------- 좌표 변환
    def _half(self, lx):
        return 0 if lx < 0 else 1

    def to_img(self, pts_local):
        pts = np.asarray(pts_local, np.float64).reshape(-1, 2)
        out = np.zeros_like(pts)
        for k in (0, 1):
            m = (pts[:, 0] < 0) if k == 0 else (pts[:, 0] >= 0)
            if m.any():
                out[m] = cv2.perspectiveTransform(pts[m].reshape(-1, 1, 2), self.H[k]).reshape(-1, 2)
        return out

    def to_board(self, uv, half):
        return cv2.perspectiveTransform(np.asarray(uv, np.float64).reshape(-1, 1, 2), self.Hi[half]).reshape(-1, 2)

    def sq_local(self, name):
        f, r = FILES.index(name[0]), int(name[1])
        s = self.L.s
        return np.array([(r - 4.5) * s, (3.5 - f) * s])

    def sq_poly(self, name, shrink=0.0):
        c = self.sq_local(name); a = self.L.s / 2 * (1 - shrink)
        return self.to_img([[c[0] + dx * a, c[1] + dy * a] for dx, dy in ((1, 1), (1, -1), (-1, -1), (-1, 1))])

    def local_to_robot_delta(self, dlx, dly):
        th = self.L.pose[2]
        return dlx * math.cos(th) - dly * math.sin(th), dlx * math.sin(th) + dly * math.cos(th)

    # ---------------------------------------------------------------- 픽셀
    @staticmethod
    def _labf(img):
        return cv2.cvtColor(cv2.GaussianBlur(img, (5, 5), 0), cv2.COLOR_BGR2LAB).astype(np.float32)

    def _board_mask(self):
        if getattr(self, "_bmask", None) is None or self._bmask.shape != self.empty.shape[:2]:
            m = np.zeros(self.empty.shape[:2], np.uint8)
            h = self.L.n / 2 * self.L.s
            for poly in (self.to_img([[-h, h], [-h, -h], [0, -h], [0, h]]), self.to_img([[0, h], [0, -h], [h, -h], [h, h]])):
                cv2.fillConvexPoly(m, np.round(poly).astype(np.int32), 1)
            self._bmask = m.astype(bool)
        return self._bmask

    def _match_light(self, lab):
        """조명이 바뀌어도: 판 위 픽셀 중 빈 판과 비슷한(=빈칸일 가능성 큰) 픽셀로 밝기/색을 빈 판 사진에 맞춤"""
        m = self._board_mask()
        cur, ref = lab[m], self.empty[m]
        out = lab.copy()
        # 1차: 판 전체 중앙값으로 맞추기 -> 2차: 차이가 작은 픽셀(빈칸)만으로 다시 맞추기
        g = np.median(ref[:, 0]) / max(np.median(cur[:, 0]), 1.0)
        off = np.median(ref[:, 1:] - cur[:, 1:], axis=0)
        adj = cur.copy(); adj[:, 0] *= g; adj[:, 1:] += off
        dd = np.abs(adj - ref).sum(1)
        sel = dd < np.percentile(dd, 50)
        if sel.sum() > 100:
            g = np.median(ref[sel, 0]) / max(np.median(cur[sel, 0]), 1.0)
            off = np.median(ref[sel, 1:] - cur[sel, 1:], axis=0)
        out[..., 0] *= g; out[..., 1:] += off
        return out

    def _diff(self, lab):
        lab = self._match_light(lab)
        d = lab - self.empty
        d[..., 0] *= 0.5                     # 밝기 차이는 조명/그림자에 민감 -> 절반만
        return np.sqrt((d ** 2).sum(axis=2))

    def _mask_poly(self, shape, poly):
        m = np.zeros(shape[:2], np.uint8)
        cv2.fillConvexPoly(m, np.round(poly).astype(np.int32), 1)
        return m.astype(bool)

    def features(self, img):
        """칸마다 (차이 크기, 바뀐 픽셀 밝기). 기물 '받침'이 있는 칸 안쪽 60%만 봄"""
        lab = self._labf(img)
        D = self._diff(lab)
        out = {}
        for n in self.L.sq:
            m = self._mask_poly(D.shape, self.sq_poly(n, shrink=0.4))
            dv = D[m]
            occ = float(np.percentile(dv, 60)) if dv.size else 0.0
            ch = m & (D > self.th_pix)
            Lm = float(np.median(lab[..., 0][ch])) if ch.sum() > 10 else float(np.median(lab[..., 0][m]))
            out[n] = (occ, Lm)
        return out

    # ---------------------------------------------------------------- 학습 / 판정
    def learn(self, img, board=None):
        """시작 배치(board) 사진으로 문턱값 + 원근 치우침을 배움"""
        if self.empty is None:
            raise RuntimeError("빈 판 사진이 없습니다 (보정을 다시 해 주세요).")
        board = board or chess.Board()
        f = self.features(img)
        occ_v = [f[n][0] for n in f if board.piece_at(chess.parse_square(n))]
        emp_v = [f[n][0] for n in f if not board.piece_at(chess.parse_square(n))]
        warn = []
        lo, hi = np.percentile(emp_v, 90), np.percentile(occ_v, 10)
        self.th_occ = float((lo + hi) / 2) if hi > lo else float(hi)
        if hi <= lo:
            warn.append(f"빈칸/기물 차이가 겹침 (빈칸 {lo:.0f} vs 기물 {hi:.0f}) — 조명이나 카메라가 바뀌었는지 확인")
        Lw = [f[n][1] for n in f if (p := board.piece_at(chess.parse_square(n))) and p.color]
        Lb = [f[n][1] for n in f if (p := board.piece_at(chess.parse_square(n))) and not p.color]
        self.th_L = float((np.median(Lw) + np.median(Lb)) / 2)
        if np.percentile(Lw, 10) <= np.percentile(Lb, 90):
            warn.append(f"흰/검 밝기가 겹침 (흰 {np.median(Lw):.0f}, 검 {np.median(Lb):.0f})")
        self.model = {"plane": True}
        # 원근 치우침: 시작 배치 기물은 칸 가운데 있다고 보고, 보이는 덩어리 중심 - 칸 중심 을 직선 모델로
        P, B = [], []
        for sq, p in board.piece_map().items():
            n = chess.square_name(sq)
            r = self._blob(img, n, p.color, use_bias=False)
            if r is not None:
                P.append(self.sq_local(n)); B.append(r)
        if len(P) >= 6:
            P, B = np.array(P), np.array(B)
            # bias = k*(p - c) = k*p - k*c  -> 최소제곱 [px 1 0; py 0 1] [k, -kcx, -kcy]
            A = np.zeros((2 * len(P), 3)); y = np.zeros(2 * len(P))
            A[0::2, 0] = P[:, 0]; A[0::2, 1] = 1; y[0::2] = B[:, 0]
            A[1::2, 0] = P[:, 1]; A[1::2, 2] = 1; y[1::2] = B[:, 1]
            sol, *_ = np.linalg.lstsq(A, y, rcond=None)
            k = float(sol[0])
            if abs(k) > 1e-4:
                self.bias = [k, float(-sol[1] / k), float(-sol[2] / k)]
            res = np.linalg.norm(A @ sol - y) / math.sqrt(len(P))
            self.bias_res = float(res)       # 기물 위치 찾기(--locate) 정확도 참고용
        return warn

    def adapt(self, img, board, rate=0.3):
        return

    def _classify_f(self, f):
        occ, Lm = f
        if occ < self.th_occ:
            return ".", (self.th_occ - occ)
        return ("W" if Lm >= self.th_L else "B"), (occ - self.th_occ)

    def read_state(self, img):
        if self.empty is None or self.H is None:
            raise RuntimeError("보정(빈 판 + 귀퉁이 8점)을 먼저 해야 합니다.")
        return {n: self._classify_f(v) for n, v in self.features(img).items()}

    def verify(self, img, board, check_squares=(), tol_mm=3.0):
        return super().verify(img, board, check_squares=(), tol_mm=tol_mm)

    # ---------------------------------------------------------------- 기물 위치
    def _blob(self, img, sq, color, use_bias=True, search=0.8):
        """sq 근처 '바뀐' 픽셀(그 색) 덩어리 중심 - 칸 중심 (판 기준 m). use_bias 면 원근 치우침을 뺌"""
        lab = self._labf(img)
        D = self._diff(lab)
        c = self.sq_local(sq)
        poly = self.sq_poly(sq, shrink=-(2 * search - 1))           # 칸보다 넓게
        x0, y0 = np.floor(poly.min(0)).astype(int); x1, y1 = np.ceil(poly.max(0)).astype(int)
        h, w = D.shape
        x0, y0 = max(x0, 0), max(y0, 0); x1, y1 = min(x1, w), min(y1, h)
        if x1 - x0 < 5 or y1 - y0 < 5:
            return None
        Dc = D[y0:y1, x0:x1]; Lc = lab[y0:y1, x0:x1, 0]
        m = Dc > self.th_pix
        m &= (Lc >= self.th_L) if color else (Lc < self.th_L)
        m = cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)).astype(bool)
        ys, xs = np.nonzero(m)
        if len(xs) < 30:
            return None
        P = self.to_board(np.column_stack([xs + x0, ys + y0]), self._half(c[0]))
        est = c.copy(); r = 0.4 * self.L.s
        exp_b = np.zeros(2)
        if use_bias and self.bias:
            k, cx, cy = self.bias
            exp_b = k * (c - np.array([cx, cy]))
        est = est + exp_b
        for _ in range(10):
            sel = np.hypot(P[:, 0] - est[0], P[:, 1] - est[1]) < r
            if sel.sum() < 30:
                return None
            new = P[sel].mean(0)
            if np.hypot(*(new - est)) < 2e-4:
                est = new; break
            est = new
        d = est - c
        if use_bias and self.bias:
            k, cx, cy = self.bias
            # 기물이 dp 만큼 밀리면 보이는 중심은 (1+k)*dp 만큼 움직임
            d = (d - exp_b) / (1 + k)
        return d

    def locate(self, img, sq, color, **_):
        d = self._blob(img, sq, color)
        if d is None:
            return None
        dx, dy = self.local_to_robot_delta(*d)
        return {"dx": float(dx), "dy": float(dy), "area": 0, "uv": None}

    # ---------------------------------------------------------------- 그림
    def draw_debug(self, img, path="vision_debug.jpg"):
        out = img.copy()
        for n in self.L.sq:
            cv2.polylines(out, [np.round(self.sq_poly(n)).astype(np.int32)], True, (255, 200, 0), 1)
            cv2.polylines(out, [np.round(self.sq_poly(n, 0.4)).astype(np.int32)], True, (120, 120, 120), 1)
            if "state" in self.last:
                lab_, _ = self.last["state"][n]
                u, v = self.to_img([self.sq_local(n)])[0].astype(int)
                col = {".": (0, 200, 0), "W": (255, 0, 255), "B": (0, 128, 255)}[lab_]
                cv2.putText(out, lab_, (u - 8, v + 8), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
        cv2.imwrite(path, out)
        return path


def click_points(img, names=CLICK_NAMES, max_w=1400, title="click corners"):
    """사진에 names 순서대로 점 클릭. 오른쪽 클릭 = 하나 취소, Enter = 완료, Esc = 취소. 반환 Nx2 또는 None"""
    s = min(1.0, max_w / img.shape[1])
    view = cv2.resize(img, None, fx=s, fy=s) if s < 1 else img.copy()
    pts = []

    def on_mouse(ev, x, y, *_):
        if ev == cv2.EVENT_LBUTTONDOWN and len(pts) < len(names):
            pts.append((x / s, y / s))
        elif ev == cv2.EVENT_RBUTTONDOWN and pts:
            pts.pop()

    cv2.namedWindow(title, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(title, on_mouse)
    print("   사진 창에서 클릭할 순서: " + " -> ".join(n + " 귀퉁이" for n in names))
    print("   (판 테두리 말고 체스 칸 영역의 귀퉁이 / 판이 접힌 곳은 위쪽 반, 아래쪽 반 각각의 귀퉁이)")
    print("   오른쪽 클릭 = 하나 취소, 다 찍고 사진 창에서 Enter, 취소는 Esc")
    while True:
        v = view.copy()
        for i, (x, y) in enumerate(pts):
            cv2.circle(v, (int(x * s), int(y * s)), 6, (0, 0, 255), -1)
            cv2.putText(v, names[i], (int(x * s) + 8, int(y * s) - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        msg = f"next: {names[len(pts)]} corner" if len(pts) < len(names) else "Enter = done"
        cv2.rectangle(v, (0, 0), (v.shape[1], 36), (0, 0, 0), -1)
        cv2.putText(v, msg, (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.imshow(title, v)
        k = cv2.waitKey(30) & 0xFF
        if k == 27:
            cv2.destroyWindow(title); return None
        if k in (13, 10) and len(pts) == len(names):
            cv2.destroyWindow(title); return np.array(pts)
        if k == 8 and pts:
            pts.pop()
