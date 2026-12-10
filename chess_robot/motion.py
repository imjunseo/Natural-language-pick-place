#!/usr/bin/env python3
"""
체스 동작 단계(plan_actions 결과) -> 로봇 실행 세그먼트 목록.

세그먼트 종류
  ("traj", [(q[5], t초), ...], 설명)      arm_controller 로 보낼 관절 궤적
  ("grip", 위치(rad), 설명)               gripper_controller (open 1.0 / close 0.0 기준)
  ("gz_park", 모델이름)                   (시뮬) 집은 기물을 화면 밖 보관 위치로 순간이동
  ("gz_place", 모델이름, (x,y,z))         (시뮬) 기물을 정확한 칸 중심에 놓기
  ("gz_promote", 폰모델, 폰위치, 새기물종류, 새모델이름, 칸위치)
  ("say", 문장)

경로: 칸 위에서는 수직으로 내리고 올리며, 칸 사이 이동은 '판 위 가장 큰 기물(킹) 꼭대기 + 1.2 cm'
높이로 한다(기물을 든 경우 든 기물 바닥이 그 높이를 넘도록). 판 먼 쪽처럼 팔이 그 높이까지
못 올라가는 곳은 갈 수 있는 최대 높이로 낮추고 경고를 남긴다.
"""
import math
import numpy as np
import chess
from omx_ik import ik_down, IKError, A, B, L3, SHOULDER_Z, REACH_MARGIN, J1, jaw_dir_deg, HOME



def max_z_at(x, y):
    """(x,y)에서 그리퍼를 수직으로 세운 채 올라갈 수 있는 최대 끝점 높이(1 mm 여유)"""
    r = math.hypot(x - J1[0], y - J1[1])
    R = A + B - REACH_MARGIN - 0.001
    if r >= R:
        return None
    return math.sqrt(R * R - r * r) + SHOULDER_Z - L3


class MotionPlanner:
    def __init__(self, layout, jaw="diagonal", grip_open=0.35, grip_close=0.12, speed=0.06):
        self.L = layout
        self.jaw = jaw
        self.grip_open, self.grip_close = grip_open, grip_close
        self.speed = speed                                     # 끝점 이동 속도 [m/s]
        self.tallest = max(layout.h.values())
        self.clear_z = layout.top + self.tallest + 0.012       # 이 높이 위로는 기물과 안 부딪힘
        self.half = layout.n / 2 * layout.s + 0.01
        if layout.meta.get("board_pose"):
            # 실물 판(로봇이 판 옆에 있음): 로봇에서 판 중심 쪽으로 12 cm, 기물 위 높이
            bx, by, _ = layout.pose
            d = math.hypot(bx - J1[0], by - J1[1])
            k = min(0.12, d) / d
            rx, ry = J1[0] + (bx - J1[0]) * k, J1[1] + (by - J1[1]) * k
            self.ready_xyz = (rx, ry, self._cap(rx, ry, self.clear_z + 0.03))
            self.ready_q = ik_down(self.ready_xyz, jaw="diagonal" if jaw == "auto" else self.jaw)
            # 촬영 자세: 팔을 접은 기본 자세 (판 옆, 카메라를 가리지 않음)
            self.photo_q = list(HOME)
        else:
            # 준비 자세: 판 가까운 쪽 가운데 위
            self.ready_xyz = (layout.gap + 1.5 * layout.s, 0.0, self.clear_z + 0.04)
            self.ready_q = ik_down(self.ready_xyz, jaw="diagonal" if jaw == "auto" else self.jaw)
            # 촬영 자세: 준비 자세에서 joint1 만 180도 돌려 팔을 로봇 뒤쪽으로 (판·마커를 가리지 않음)
            self.photo_q = [self.ready_q[0] + math.pi] + list(self.ready_q[1:])

    # ------------------------------------------------------------------ helpers
    def _over_board(self, x, y):
        lx, ly = self.L.robot_to_board(x, y)
        return abs(lx) <= self.half and abs(ly) <= self.half

    def _cap(self, x, y, z_want):
        zmax = max_z_at(x, y)
        if zmax is None:
            raise IKError(f"({x:.3f}, {y:.3f})는 팔이 닿지 않는 위치")
        return min(z_want, zmax - 0.003)

    def _ik_path(self, pts, q_start, label, jaw=None, jaw_from=None):
        """
        끝점 경로 -> 관절 궤적. jaw_from -> jaw 로 집게 방향을 경로 따라 천천히 돌림.
        손목(joint5)이 ±180도 한계에 걸리면 반대 방향으로 돌려 보고, 그래도 안 되면
        안전 높이에서 손목만 제자리 회전하는 점을 끼워 넣음.
        """
        if jaw is None:     # 지정 없으면: auto 모드는 지금 집게 방향 유지, 아니면 고정 방향
            jaw = jaw_dir_deg(q_start) if self.jaw == "auto" else self.jaw
        options = [None]
        if jaw_from is not None and not isinstance(jaw, str):
            d = (jaw - jaw_from + 90) % 180 - 90
            options = [d, d - 180 if d > 0 else d + 180]
        last = None
        for d in options:
            try:
                return self._ik_path_once(pts, q_start, label, jaw, jaw_from, d, spin_ok=False)
            except IKError as e:
                last = e
        return self._ik_path_once(pts, q_start, label, jaw, jaw_from, options[0], spin_ok=True)

    def _ik_path_once(self, pts, q_start, label, jaw, jaw_from, d, spin_ok):
        traj, q_prev, t, p_prev = [], q_start, 0.0, None
        n = len(pts)
        for i, p in enumerate(pts):
            j = jaw
            if d is not None:
                j = jaw_from + d * min(1.0, (i + 1) / max(1, n - 2))
            q = ik_down(p, jaw=j, q_hint=q_prev)
            if q_prev is not None and max(abs(a - b) for a, b in zip(q, q_prev)) > 0.6:
                others = max(abs(a - b) for a, b in zip(q[:4], q_prev[:4]))
                if not (spin_ok and others <= 0.6):
                    raise IKError(f"{label}: 관절이 한 번에 너무 크게 움직이는 구간이 있음")
                k = int(math.ceil(abs(q[4] - q_prev[4]) / 0.3))    # 손목만 제자리에서 천천히 돌리기
                for s in range(1, k):
                    qs = list(q_prev); qs[4] = q_prev[4] + (q[4] - q_prev[4]) * s / k
                    t += 0.1
                    traj.append((qs, round(t, 3)))
            dd = 0.0 if p_prev is None else float(np.linalg.norm(np.subtract(p, p_prev)))
            t += max(dd / self.speed, 0.08)
            traj.append((q, round(t, 3)))
            q_prev, p_prev = q, p
        if traj and traj[-1][1] < 0.6:                        # 너무 짧은 궤적은 최소 0.6초
            k = 0.6 / traj[-1][1]
            traj = [(q, round(tt * k, 3)) for q, tt in traj]
        return traj

    @staticmethod
    def _line(a, b, step=0.01):
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(1, int(math.ceil(np.linalg.norm(b - a) / step)))
        return [tuple(a + (b - a) * (i / n)) for i in range(1, n + 1)]

    def _travel(self, cur, goal_xy, z_want, warns, what):
        """cur(x,y,z) -> 수직 상승 -> 수평 이동 -> goal_xy 위 (z는 각 지점에서 갈 수 있는 만큼)"""
        x0, y0, _ = cur
        pts = self._line(cur, (x0, y0, self._cap(x0, y0, z_want)))
        top = pts[-1]
        for p in self._line(top[:2], goal_xy, step=0.012):
            x, y = p
            z = self._cap(x, y, z_want)
            if z < z_want - 0.002 and self._over_board(x, y):
                warns.add(f"{what}: 판 먼 쪽에서 팔 높이가 {z*100:.1f} cm로 낮아져(목표 {z_want*100:.1f} cm) "
                          f"키 큰 기물과 스칠 수 있음")
            pts.append((x, y, z))
        return pts

    # ------------------------------------------------------------------ 닿는 칸
    def reachable(self, sq_name):
        """그 칸에서 기물을 수직으로 집고, 최소한 기물 위(clear_z 근처)까지 들어 올릴 수 있는지"""
        c = self.L.sq[sq_name]
        try:
            ik_down((c["x"], c["y"], min(self.L.grasp.values())), jaw="radial")
        except IKError:
            return False
        zmax = max_z_at(c["x"], c["y"])
        grasp_h = min(self.L.grasp.values()) - self.L.top
        # 기물을 든 채로 다른 기물(가장 큰 높이) 위를 지날 수 있어야 함 (5 mm 여유)
        return zmax is not None and zmax - 0.003 >= self.L.top + self.tallest + grasp_h + 0.005

    def reach_map(self):
        """닿는 칸 지도 (문자열). o = 닿음, x = 안 닿음"""
        rows = []
        for r in range(8, 0, -1):
            rows.append(f" {r}  " + " ".join("o" if self.reachable(f"{f}{r}") else "x" for f in "abcdefgh"))
        rows.append("    a b c d e f g h")
        return "\n".join(rows)

    # ------------------------------------------------------------------ 집게 방향
    def choose_jaw(self, sq_name, occ):
        """
        집게가 벌어질 방향(위에서 본 각도, deg)을 칸 주변 기물을 보고 고름.
        후보 4방향(앞뒤 / 좌우 / 대각선 2개) 중, 벌어지는 양쪽 칸에 있는 기물이 낮고 먼 방향.
        occ: {칸이름: 기물높이[m]}
        """
        if sq_name not in self.L.sq:
            return 45.0 + math.degrees(self.L.pose[2])
        f, r = ord(sq_name[0]) - 97, int(sq_name[1])
        # (판 기준 각도, 양쪽 이웃 칸 (dfile, drank), 거리)
        cands = [(45.0, ((-1, 1), (1, -1)), 1.414), (135.0, ((-1, -1), (1, 1)), 1.414),
                 (0.0, ((0, 1), (0, -1)), 1.0), (90.0, ((-1, 0), (1, 0)), 1.0)]
        best = None
        for ang, nbs, dist in cands:
            score = 0.0
            for df, dr in nbs:
                n = f"{chr(97 + f + df)}{r + dr}" if 0 <= f + df < 8 and 1 <= r + dr <= 8 else None
                if n and n in occ:
                    score += (1.0 + occ[n] / 0.01) / dist          # 키 큰 기물일수록, 가까울수록 나쁨
            key = (score, 0 if dist > 1 else 1)                      # 같으면 대각선(더 멂) 우선
            if best is None or key < best[0]:
                best = (key, ang)
        return best[1] + math.degrees(self.L.pose[2])

    # ------------------------------------------------------------------ main
    def plan(self, steps, start_xyz=None, board=None):
        """
        steps: chess_rules.plan_actions() 결과 (각 move_piece 단계에 "model" 키가 붙어 있어야 시뮬 순간이동 가능)
        반환: (segments, warnings). 도달 불가면 IKError
        """
        segs, warns = [], set()
        cur = tuple(start_xyz or self.ready_xyz)
        q = ik_down(cur, jaw="diagonal" if self.jaw == "auto" else self.jaw, q_hint=self.ready_q)
        jaw_now = jaw_dir_deg(q)
        # 판 위 기물 높이 (집게 방향 고르기용). board 가 없으면 고정 방향(self.jaw)
        occ = None
        if board is not None and self.jaw == "auto":
            occ = {chess.square_name(s): self.L.h[chess.piece_name(p.piece_type)] for s, p in board.piece_map().items()}
        empty_z = self.clear_z + 0.003
        for st in steps:
            if st["do"] == "move_piece":
                kind = st["piece"].split("_", 1)[1]
                grasp = tuple(st["pick"]); place = list(st["place"])
                place[2] += 0.002                                   # 놓을 때 2 mm 위에서 놓음
                carry_z = self.clear_z + (self.L.grasp[kind] - self.L.top)   # 든 기물 바닥이 clear_z 위로
                name = f"{st['piece']} {st['from']}→{st['to']}"
                model = st.get("model")

                if occ is not None:
                    occ.pop(st["from"], None)                               # 집을 기물 자신은 빼고
                    jp = self.choose_jaw(st["from"], occ)
                else:
                    jp = None
                path = self._travel(cur, grasp[:2], empty_z, warns, name)
                segs.append(("traj", self._ik_path(path, q, name, jp, jaw_now if jp is not None else None),
                             f"{st['from']} 위로 이동"))
                q = segs[-1][1][-1][0]; cur = path[-1]
                if jp is not None:
                    jaw_now = jp
                segs.append(("grip", self.grip_open, "집게 벌리기"))
                path = self._line(cur, grasp, step=0.008)
                segs.append(("traj", self._ik_path(path, q, name, jp), f"{st['from']}로 내려가기"))
                q = segs[-1][1][-1][0]; cur = path[-1]
                segs.append(("grip", self.grip_close, "집기"))
                if model:
                    segs.append(("gz_park", model))
                jl = self.choose_jaw(st["to"], occ) if occ is not None else None
                path = self._travel(cur, place[:2], carry_z, warns, name)
                down = self._line(path[-1], place, step=0.008)
                segs.append(("traj", self._ik_path(path, q, name, jl, jaw_now if jl is not None else None) , f"{st['to']}(으)로 옮기기"))
                q = segs[-1][1][-1][0]
                segs[-1] = ("traj", segs[-1][1] + [(qq, tt + segs[-1][1][-1][1]) for qq, tt in
                                                    self._ik_path(down, q, name, jl)], segs[-1][2])
                if jl is not None:
                    jaw_now = jl
                if occ is not None and st["to"] in self.L.sq:
                    occ[st["to"]] = self.L.h[kind]
                q = segs[-1][1][-1][0]; cur = path[-1]
                segs.append(("grip", self.grip_open, "놓기"))
                if model:
                    segs.append(("gz_place", model, (st["place"][0], st["place"][1], self.L.top + 0.001)))
                up = (cur[0], cur[1], self._cap(cur[0], cur[1], empty_z))
                path = self._line(cur, up, step=0.008)
                segs.append(("traj", self._ik_path(path, q, name), "들어 올리기"))
                q = segs[-1][1][-1][0]; cur = path[-1]
            elif st["do"] == "manual":
                segs.append(("wait", st["text"]))
            elif st["do"] == "promote":
                segs.append(("say", "승격: " + st["text"] + " (실제 로봇에서는 사람이 교체)"))
                segs.append(("gz_promote", st.get("model"), tuple(st["pawn_to"]), st["new_piece"],
                             st.get("new_model"), tuple(st["place"])))
        # 끝나면 준비 자세로
        path = self._travel(cur, self.ready_xyz[:2], empty_z, warns, "복귀")
        path += self._line(path[-1], self.ready_xyz, step=0.01)
        jr = jaw_dir_deg(self.ready_q)
        segs.append(("traj", self._ik_path(path, q, "복귀", jr if occ is not None else None,
                                           jaw_now if occ is not None else None), "준비 자세로"))
        return segs, sorted(warns)
