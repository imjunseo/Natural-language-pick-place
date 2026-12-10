#!/usr/bin/env python3
"""
실물 판 위치 가르치기 (자로 잴 필요 없음).

로봇 팔을 칸 2개 위에 차례로 데려가서, 키보드로 조금씩 움직여 '그리퍼 끝이 칸 한가운데에
살짝 닿게' 맞추면 판 위치·회전·판 윗면 높이를 계산해 wood30/board_pose.json 에 저장한다.
(선택) 잡힌 기물을 놓을 책상 위 자리도 같은 방법으로 가르칠 수 있다.

실행 (로봇 launch 가 켜져 있어야 함)
  python3 teach_board.py                          # 기준 칸 자동 선택
  python3 teach_board.py --squares h2 f6          # 기준 칸 직접 지정

조작 (입력 후 엔터, 여러 글자를 한 번에 써도 됨: 예 'ww' = 두 번)
  w / s   8랭크 쪽 / 1랭크 쪽         a / d   a열 쪽 / h열 쪽(로봇 쪽)
  r / f   위 / 아래
  1 2 3 4 한 번에 움직이는 거리 1 mm / 5 mm / 10 mm / 30 mm
  ok      지금 위치 기록              q       취소
"""
import argparse
import json
import math
import os
import sys
import numpy as np

from chess_rules import Layout
from omx_ik import ik_down, IKError, HOME
from motion import MotionPlanner


def fit_rigid2d(src, dst):
    """src(판 기준) -> dst(로봇 기준) 2D 회전+이동 최소제곱. (tx, ty, theta)"""
    src, dst = np.asarray(src, float), np.asarray(dst, float)
    ms, md = src.mean(0), dst.mean(0)
    H = (src - ms).T @ (dst - md)
    th = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    c, s = math.cos(th), math.sin(th)
    t = md - np.array([[c, -s], [s, c]]) @ ms
    return float(t[0]), float(t[1]), th

STEPS = {"1": 0.001, "2": 0.005, "3": 0.010, "4": 0.030}


def board_dirs(th):
    """판 기준 방향 -> 로봇 좌표 단위벡터"""
    c, s = math.cos(th), math.sin(th)
    rank8 = np.array([c, s])            # 판 +x
    afile = np.array([-s, c])           # 판 +y
    return {"w": rank8, "s": -rank8, "a": afile, "d": -afile}


def jog(ex, start, th, title, q_hint):
    """start (x,y,z) 에서 시작해 사용자가 맞춘 위치를 돌려줌 (취소면 None)"""
    p = np.array(start, dtype=float)
    step = STEPS["2"]
    dirs = board_dirs(th)
    q = q_hint
    print(f"\n=== {title} ===")
    print("  w/s = 8랭크/1랭크 쪽, a/d = a열/h열 쪽, r/f = 위/아래, 1~4 = 거리(1/5/10/30 mm), ok = 기록, q = 취소")
    print("  [ / ] = 손목(14번) 기울기 1도씩 보정 — 옆에서 봐서 그리퍼가 수직이 되게 (먼저 맞추기)")
    while True:
        try:
            q = ik_down(tuple(p), jaw="diagonal", q_hint=q)
        except IKError as e:
            print(f"   !! 그 위치는 팔이 못 감 ({e}) — 반대로 움직여 주세요.")
        else:
            ex.go_joints(q, 0.8)
        cmd = input(f"   [{step*1000:.0f} mm 단위, 손목 {math.degrees(ex.q4_offset):+.0f}도] 끝점 x={p[0]*100:.1f} y={p[1]*100:.1f} z={p[2]*100:.1f} cm > ").strip().lower()
        if cmd in ("ok", "o", "ㅇㅋ"):
            return p.copy(), q
        if cmd in ("q", "quit", "취소"):
            return None, q
        for ch in cmd:
            if ch in STEPS:
                step = STEPS[ch]
            elif ch in dirs:
                p[:2] += dirs[ch] * step
            elif ch == "r":
                p[2] += step
            elif ch == "f":
                p[2] -= step
            elif ch == "[":
                ex.q4_offset -= math.radians(1)
            elif ch == "]":
                ex.q4_offset += math.radians(1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--layout", default="wood30/square_centers.json")
    ap.add_argument("--grave-only", action="store_true", help="판 위치는 그대로 두고 잡힌 기물 놓을 자리만 가르치기")
    ap.add_argument("--squares", nargs="+", default=None, help="기준 칸 2개 이상 (예: h3 e6 / 많을수록 정확: h1 h8 e8 e1 f4)")
    a = ap.parse_args()

    L = Layout(a.layout)
    out = os.path.join(os.path.dirname(os.path.abspath(a.layout)), "board_pose.json")
    if L.taught:
        print(f"(이미 저장된 값이 있어서 그 위치에서 시작합니다: {out})")
    P = MotionPlanner(L, jaw="diagonal")

    if a.grave_only:
        if not L.taught:
            sys.exit("판 위치를 먼저 가르쳐야 합니다: python3 teach_board.py --squares h3 e6 ...")
        res = json.load(open(out))
        from arm_executor import RosExecutor
        ex = RosExecutor()
        ex.q4_offset = L.wrist_offset
        ex._send_grip(0.25)
        # 시작점: h1 칸에서 판 밖으로 (h8 -> h1 방향) 6 cm, 판 위 5 cm
        h1 = np.array([L.sq["h1"]["x"], L.sq["h1"]["y"]]); h8 = np.array([L.sq["h8"]["x"], L.sq["h8"]["y"]])
        d = (h1 - h8) / np.linalg.norm(h1 - h8)
        q = ex.current_q()
        g0 = None
        for k in (0.06, 0.045, 0.03, 0.0):
            cand = (*(h1 + d * k), L.top + 0.05)
            try:
                q0 = ik_down(cand, jaw="diagonal", q_hint=q); g0 = cand; break
            except IKError:
                continue
        if g0 is None:
            sys.exit("시작 위치로 갈 수 없습니다.")
        ex.go_joints(q0, 3.0)
        print("팔을 판 밖 책상 위(로봇이 닿는 곳, 다른 물건 없는 곳)로 옮긴 뒤, 끝이 책상에 거의 닿게 내려서 ok.")
        print("잡힌 기물은 그 자리부터 4 cm 간격으로 판에서 멀어지는 쪽으로 한 줄로 놓입니다.")
        p, q = jog(ex, g0, L.pose[2], "잡힌 기물 자리 (책상 위)", q0)
        if p is None:
            print("취소했습니다."); ex.go_joints(HOME, 3.0); ex.close(); return
        away = np.array(p[:2]) - np.array([res["bx"], res["by"]])
        away = away / (np.linalg.norm(away) + 1e-9) * 0.04
        res["grave"] = {"x": round(float(p[0]), 5), "y": round(float(p[1]), 5), "z": round(float(p[2]), 5),
                        "step": [round(float(away[0]), 5), round(float(away[1]), 5)]}
        ex.go_joints(ik_down((p[0], p[1], p[2] + 0.05), jaw="diagonal", q_hint=q), 1.5)
        # 몇 번째 자리까지 팔이 닿는지 확인
        n_ok = 0
        for i in range(16):
            gx, gy = p[0] + away[0] * i, p[1] + away[1] * i
            try:
                ik_down((gx, gy, p[2] + 0.01), jaw="diagonal"); n_ok += 1
            except IKError:
                break
        # 실제로 판 위 기물을 그 자리로 옮기는 경로가 나오는지 시험 (로봇에 너무 가까우면 안 됨)
        import chess
        from chess_rules import plan_actions
        L.apply_teach(res)
        try:
            tb = chess.Board("4k3/8/8/8/8/8/8/4K2r w - - 0 1")            # h1 의 흑 룩을 잡는 상황으로 시험
            MotionPlanner(L, jaw="diagonal").plan(plan_actions(tb, chess.Move.from_uci("e1f1"), L)[:0] +
                [{"do": "move_piece", "piece": "black_rook", "from": "h1", "to": "graveyard",
                  "pick": [L.sq["h1"]["x"], L.sq["h1"]["y"], L.grasp["rook"]],
                  "place": [*L.grave_xy(chess.BLACK, 0), L.grave_z(chess.ROOK)], "safe_z": L.safe_z()}])
        except Exception as e:
            print(f"  !! 이 자리로 기물을 옮기는 경로가 안 나옵니다 ({e}). 로봇에서 조금 더 먼 곳으로 다시 가르쳐 주세요.")
        json.dump(res, open(out, "w"), ensure_ascii=False, indent=1)
        print(f"저장: {out}  (팔이 닿는 자리 {n_ok}개 — 그보다 많이 잡히면 그 뒤로는 손으로 치우라고 안내)")
        ex.go_joints(HOME, 3.0); ex.close()
        return

    if a.squares:
        squares = a.squares
    else:   # 지금 추정으로 닿는 칸 중 서로 가장 먼 두 칸
        ok = [n for n in L.sq if P.reachable(n)]
        if len(ok) < 2:
            sys.exit("닿는 칸이 없다고 나옵니다. --squares 로 직접 지정해 주세요.")
        best = max(((u, v) for i, u in enumerate(ok) for v in ok[i + 1:]),
                   key=lambda uv: math.dist((L.sq[uv[0]]["x"], L.sq[uv[0]]["y"]), (L.sq[uv[1]]["x"], L.sq[uv[1]]["y"])))
        squares = sorted(best)
    print(f"기준 칸: {', '.join(squares)}")
    print("방법: 팔이 칸 위로 가면, 키로 움직여서 '그리퍼 끝(닫힌 상태)이 칸 한가운데에 살짝 닿게' 맞추고 ok.")
    print("      내려갈 때는 1 (1 mm) 단위로 천천히. 판을 세게 누르면 안 됩니다. 못 가는 칸은 q 로 건너뛰기.")

    from arm_executor import RosExecutor
    ex = RosExecutor()
    ex.q4_offset = L.wrist_offset
    ex._send_grip(0.0)                      # 집게 닫기 (끝을 맞추기 쉽게)
    hover = 0.05
    rec, q = [], ex.current_q()

    def predict(sq):
        """지금까지 기록한 점으로 그 칸의 로봇 좌표 예측"""
        c = L.sq[sq]
        if len(rec) >= 2:
            bx, by, th = fit_rigid2d([L.local[n] for n, _ in rec], [p[:2] for _, p in rec])
            lx, ly = L.local[sq]
            return np.array([bx + lx * math.cos(th) - ly * math.sin(th), by + lx * math.sin(th) + ly * math.cos(th)])
        if len(rec) == 1:
            n0, p0 = rec[0]
            return np.array([c["x"], c["y"]]) + (p0[:2] - np.array([L.sq[n0]["x"], L.sq[n0]["y"]]))
        return np.array([c["x"], c["y"]])

    for sq in squares:
        if sq not in L.sq:
            print(f"   {sq} 는 칸 이름이 아니라서 건너뜀"); continue
        xy = predict(sq)
        ztop = float(np.mean([p[2] for _, p in rec])) if rec else L.top
        start = (xy[0], xy[1], ztop + hover)
        try:
            q0 = ik_down(start, jaw="diagonal", q_hint=q)
        except IKError:
            print(f"   {sq} 위로는 팔이 못 갑니다 — 건너뜀"); continue
        ex.go_joints(q0, 3.0)
        p, q = jog(ex, start, L.pose[2], f"{sq} 칸 한가운데에 맞추기 ({len(rec)+1}/{len(squares)})", q0)
        if p is not None:
            rec.append((sq, p))
        else:
            print(f"   {sq} 건너뜀")
        up = (p if p is not None else np.array(start))
        up = (up[0], up[1], max(up[2], ztop) + hover)
        try:
            q = ik_down(up, jaw="diagonal", q_hint=q); ex.go_joints(q, 1.5)
        except IKError:
            pass
    if len(rec) < 2:
        print("기록한 칸이 2개보다 적어서 저장하지 않았습니다."); ex.go_joints(HOME, 3.0); ex.close(); return

    # 판 위치 계산: 판 기준 좌표 -> 로봇 좌표 (회전 + 이동, 최소제곱)
    src = np.array([L.local[n] for n, _ in rec]); dst = np.array([p[:2] for _, p in rec])
    bx, by, th = fit_rigid2d(src, dst)
    c, s_ = math.cos(th), math.sin(th)
    top = float(np.median([p[2] for _, p in rec]))
    print(f"\n판 중심 (로봇 기준) x={bx*100:.1f} cm, y={by*100:.1f} cm, 회전 {math.degrees(th):.1f}도, 판 윗면 z={top*100:.1f} cm")
    corr = {}
    for (n, p), (lx, ly) in zip(rec, src):
        px, py = bx + lx * c - ly * s_, by + lx * s_ + ly * c
        d = [float(p[0] - px), float(p[1] - py), float(p[2] - top)]
        corr[n] = [round(v, 5) for v in d]
        print(f"   {n}: 맞춘 위치와 계산 위치 차이 {math.hypot(d[0], d[1])*1000:4.1f} mm, 높이 차이 {d[2]*1000:+4.1f} mm")
    worst = max(math.hypot(v[0], v[1]) for v in corr.values())
    if len(rec) == 2:
        err = (np.linalg.norm(dst[1] - dst[0]) - np.linalg.norm(src[1] - src[0])) * 1000
        print(f"두 칸 사이 거리 오차 {err:+.1f} mm (칸 크기 {L.s*1000:.0f} mm 기준)")
        if abs(err) > 6:
            print("  !! 오차가 큽니다. 칸 가운데를 정확히 맞췄는지 확인하고 다시 해 보세요.")
    elif worst > 3:
        print(f"  -> 칸마다 최대 {worst:.0f} mm 차이(팔 처짐 등). 가르친 칸 근처는 그 값으로 보정해서 씁니다.")
    if abs(ex.q4_offset) > 1e-6:
        print(f"손목(14번) 각도 보정 {math.degrees(ex.q4_offset):+.0f}도 저장")
    res = {"bx": round(bx, 5), "by": round(by, 5), "th": round(th, 5), "top_z": round(top, 5),
           "wrist_offset_deg": round(math.degrees(ex.q4_offset), 2),
           "squares": {n: [round(float(v), 5) for v in p] for n, p in rec}}
    if len(rec) >= 3:
        res["corr"] = corr
    p2 = rec[-1][1]

    # (선택) 잡힌 기물 자리
    L.apply_teach(res)
    yn = input("\n잡힌 기물을 놓을 책상 위 자리도 가르칠까요? (y = 예 / 엔터 = 아니오, 손으로 치움) > ").strip().lower()
    if yn in ("y", "ㅛ", "예", "네", "응"):
        g0 = (p2[0], p2[1], p2[2] + hover)
        print("  팔이 판 밖 책상 위로 가게 30 mm(4) 단위로 옮긴 뒤, 끝이 책상에 살짝 닿게 내려서 ok.")
        print("  잡힌 기물은 그 자리부터 4 cm 간격으로 판에서 멀어지는 쪽으로 한 줄로 놓입니다.")
        p, q = jog(ex, g0, L.pose[2], "잡힌 기물 자리 (책상 위)", q)
        if p is not None:
            away = np.array(p[:2]) - np.array([bx, by])
            away = away / (np.linalg.norm(away) + 1e-9) * 0.04
            res["grave"] = {"x": round(float(p[0]), 5), "y": round(float(p[1]), 5), "z": round(float(p[2]), 5),
                            "step": [round(float(away[0]), 5), round(float(away[1]), 5)]}
            ex.go_joints(ik_down((p[0], p[1], p[2] + hover), jaw="diagonal", q_hint=q), 1.5)

    json.dump(res, open(out, "w"), ensure_ascii=False, indent=1)
    print(f"\n저장: {out}")
    L.apply_teach(res)
    P = MotionPlanner(L, jaw="diagonal")
    print("\n로봇 팔이 닿는 칸 (o = 닿음):")
    print(P.reach_map())
    ex.go_joints(HOME, 3.0)
    ex.close()


if __name__ == "__main__":
    main()
