#!/usr/bin/env python3
"""
ROS 없이 돌리는 전체 점검.  실행: python3 test_all.py b8_22/square_centers.json
  1) 한국어 명령 해석   2) 규칙(거부·체크·되묻기)   3) 64칸 + 보관 자리 역기구학
  4) 실제 경기 진행 (잡기, 앙파상, 캐슬링, 승격, 체크, 체크메이트) 동작 계획
"""
import sys
import math
import chess
import numpy as np
from chess_parser import parse
from chess_rules import resolve_move, plan_actions, Layout, graveyard_count
from motion import MotionPlanner, max_z_at
from omx_ik import fk, ik_down, HOME, jaw_dir_deg
from gz_world import PieceTracker

L = Layout(sys.argv[1] if len(sys.argv) > 1 else "b8_22/square_centers.json")
P = MotionPlanner(L, jaw="auto")
n_ok = 0


def ok(name):
    global n_ok
    n_ok += 1
    print(f"[PASS] {name}")


# ---------------------------------------------------------------- 1) 해석
B0 = chess.Board()
cases = [
    ("e2 폰 e4로 옮겨", {"piece": "pawn", "from": "e2", "to": "e4"}),
    ("e2에서 e4", {"from": "e2", "to": "e4"}),
    ("E2E4", {"from": "e2", "to": "e4"}),
    ("나이트 f3으로", {"piece": "knight", "to": "f3"}),
    ("퀸을 d5로 옮겨줘", {"piece": "queen", "to": "d5"}),
    ("흑 퀸 d4로", {"color": "black", "piece": "queen", "to": "d4"}),
    ("여왕 h5", {"piece": "queen", "to": "h5"}),
    ("왕 e2로", {"piece": "king", "to": "e2"}),
    ("나이트로 d5 잡아", {"piece": "knight", "to": "d5"}),
    ("킹사이드 캐슬링", {"castle": "kingside"}),
    ("짧은 캐슬링 해줘", {"castle": "kingside"}),
    ("O-O-O", {"castle": "queenside"}),
    ("백 긴 캐슬링", {"color": "white", "castle": "queenside"}),
    ("캐슬링", {"castle": None}),
    ("e7 폰 e8 퀸으로 승격", {"piece": "pawn", "from": "e7", "to": "e8", "promotion": "queen"}),
]
for text, want in cases:
    r = parse(text, B0)
    assert r["ok"] and r["cmd"] == want, (text, r)
ok(f"명령 해석 {len(cases)}개")
pb = chess.Board("4k3/P7/8/8/8/8/8/4K3 w - - 0 1")
assert parse("a8 나이트로", pb)["cmd"] == {"to": "a8", "promotion": "knight"}
assert parse("a7 a8 룩으로", pb)["cmd"] == {"from": "a7", "to": "a8", "promotion": "rook"}
ok("폰 생략 승격 ('a8 나이트로')")
for bad in ["안녕", "e2 e4 e5", "백 흑 e4", "나이트 비숍 f3", "e4 e4"]:
    assert not parse(bad, B0)["ok"], bad
ok("이해 못 하는 명령 거부")

# ---------------------------------------------------------------- 2) 규칙
def res(board, text):
    return resolve_move(board, parse(text, board)["cmd"])

b = chess.Board()
assert res(b, "퀸 d5로")["status"] == "illegal"
assert res(b, "흑 폰 e5")["status"] == "illegal"
assert res(b, "나이트 f3")["uci"] == "g1f3"
ok("막힌 길 / 차례 아님 거부, 유일 후보 자동 선택")
chk = chess.Board("4k3/8/8/8/1b6/8/8/R3K3 w Q - 0 1")      # 비숍이 e1 킹 체크
assert chk.is_check()
r = res(chk, "룩 a5"); assert r["status"] == "illegal" and "체크" in r["text"], r
r = res(chk, "킹 e2"); assert r["status"] == "ok"
r = res(chk, "퀸사이드 캐슬링"); assert r["status"] == "illegal"
ok("체크 상태: 체크를 못 벗어나는 수 거부, 킹 피하기 허용, 체크 중 캐슬링 거부")
amb = chess.Board("4k3/8/8/8/8/8/8/1N3NK1 w - - 0 1")
assert res(amb, "나이트 d2")["status"] == "ask"
ok("후보 둘이면 되묻기")

# ---------------------------------------------------------------- 3) 도달성
worst = (9, None)
for name, c in L.sq.items():
    for kind, h in L.h.items():
        q = ik_down((c["x"], c["y"], L.top + 0.75 * h))
        e = np.linalg.norm(fk(q)[:3, 3] - (c["x"], c["y"], L.top + 0.75 * h))
        assert e < 5e-4
        d = jaw_dir_deg(q) % 90
        assert abs(d - 45) < 3, (name, d)
    z = max_z_at(c["x"], c["y"])
    if z < worst[0]:
        worst = (z, name)
ok(f"64칸 x 기물 6종 수직 집기 IK (집게 대각선 방향). 가장 낮은 최대 높이: {worst[1]} {worst[0]*100:.1f} cm")
for color in (chess.WHITE, chess.BLACK):
    for i in range(16):
        x, y = L.grave_xy(color, i)
        ik_down((x, y, L.top + 0.75 * L.h["king"]))
        assert abs(y) - L.n / 2 * L.s - L.r > 0.015            # 판과 1.5 cm 이상 떨어짐
        assert math.hypot(x, y) > 0.11                         # 로봇 베이스에서 떨어짐
ok("보관 자리 32칸 모두 도달 가능")

# 처음 자세(0 자세 / SRDF home)에서 준비 자세로 갈 때 팔이 판 높이 아래로 내려가지 않는지
for start in ([0, 0, 0, 0, 0], HOME):
    lowest = 9
    for k in range(51):
        q = [s + (t - s) * k / 50 for s, t in zip(start, P.ready_q)]
        T = fk(q)
        if P._over_board(T[0, 3], T[1, 3]):
            lowest = min(lowest, T[2, 3])
    assert lowest > P.clear_z - 0.005, (start, lowest)
ok("시작 자세 -> 준비 자세 이동 중 판 위 충돌 없음")

# ---------------------------------------------------------------- 4) 경기
game = [  # (명령, 기대 SAN)
    "e2 폰 e4로", "흑 d7 폰 d5", "e4 폰으로 d5 잡아", "흑 퀸 d5로", "나이트 c3", "퀸 d8",
    "d4", "c6", "나이트 f3", "비숍 f5", "비숍 d3", "비숍 d3 잡아", "퀸 d3 잡아", "e6",
    "킹사이드 캐슬링", "나이트 f6", "a4", "비숍 b4", "a5", "흑 b5",
]
game_alias = {"d4": "d2 d4", "c6": "c7 c6", "e6": "e7 e6", "a4": "a2 a4", "a5": "a4 a5", "흑 b5": "흑 b7 b5",
              "비숍 d3 잡아": "비숍 f5 d3 잡아", "퀸 d3 잡아": "퀸 d1 d3 잡아", "퀸 d8": "퀸 d5 d8"}
b, tr = chess.Board(), PieceTracker()
max_jump, total_t, warns_all = 0, 0, set()


def play(board, text):
    global max_jump, total_t
    r = resolve_move(board, parse(game_alias.get(text, text), board)["cmd"])
    assert r["status"] == "ok", (text, r)
    steps = plan_actions(board, r["move"], L)
    state = tr.annotate(steps)
    segs, warns = P.plan(steps, board=board)
    warns_all.update(warns)
    q_prev = P.ready_q
    for s in segs:
        if s[0] == "traj":
            for q, t in s[1]:
                max_jump = max(max_jump, max(abs(x - y) for x, y in zip(q, q_prev)))
                q_prev = q
            total_t += s[1][-1][1]
    tr.commit(state)
    board.push(r["move"])
    return steps


for t in game:
    play(b, t)
assert b.piece_at(chess.F1).piece_type == chess.ROOK and b.piece_at(chess.G1).piece_type == chess.KING
assert tr.at["g1"] == "white_king_e1" and tr.at["f1"] == "white_rook_h1"
st = play(b, "a5 폰 b6 잡아")                                     # 앙파상
assert st[0]["from"] == "b5" and st[0]["to"] == "graveyard"
assert graveyard_count(b, chess.BLACK) == 3 and graveyard_count(b, chess.WHITE) == 2
ok(f"경기 진행 (잡기·캐슬링·앙파상) 21수 계획, 관절 최대 점프 {max_jump:.3f} rad, 팔 동작 합계 {total_t:.0f}초")
print("   경고:", *warns_all, sep="\n   - ") if warns_all else None

pr = chess.Board("1n2k3/P7/8/8/8/8/8/4K3 w - - 0 1")
tr2 = PieceTracker(); tr2.at = {"a7": "white_pawn_a2", "b8": "black_knight_b1", "e1": "white_king_e1", "e8": "black_king_e8"}
r = resolve_move(pr, parse("a7 폰 b8 잡고 퀸으로 승격", pr)["cmd"])
steps = plan_actions(pr, r["move"], L)
state = tr2.annotate(steps)
assert [s["do"] for s in steps] == ["move_piece", "move_piece", "promote"]
assert state["at"]["b8"] == "white_queen_promo1"
P.plan(steps)
ok("잡으면서 승격: 상대 기물 치우기 -> 폰 이동 -> 퀸으로 교체")

mate = chess.Board()
for m in ["e4", "e5", "Qh5", "Nc6", "Bc4", "Nf6"]:
    mate.push_san(m)
r = resolve_move(mate, parse("퀸 f7 잡아", mate)["cmd"]); mate.push(r["move"])
assert mate.is_checkmate()
r = resolve_move(mate, parse("흑 킹 e7", mate)["cmd"]); assert r["status"] == "illegal"
ok("체크메이트 후 더 두면 거부")
# 집게 방향: 시작 배치에서 e7 을 집을 때 뒷줄(d8 퀸, e8 킹, f8 비숍) 쪽으로 벌어지지 않아야 함
sb = chess.Board(); sb.push_san("e4")
occ = {chess.square_name(s): L.h[chess.piece_name(p.piece_type)] for s, p in sb.piece_map().items()}
occ.pop("e7")
ang = P.choose_jaw("e7", occ) % 180
assert abs(ang - 0) > 1, ang                 # 앞뒤(e8 킹 방향)는 피함
nb = {45: ("d8", "f6"), 135: ("d6", "f8"), 90: ("d7", "f7")}
print(f"   e7 집게 방향 {ang:.0f}도 -> 양쪽 칸 {nb.get(round(ang), '?')}")
r = resolve_move(sb, parse("흑 e7 e5", sb)["cmd"])
segs, _ = P.plan(plan_actions(sb, r["move"], L), board=sb)
from omx_ik import jaw_dir_deg
down = [s for s in segs if s[0] == "traj" and "내려가기" in s[2]][0]
got = jaw_dir_deg(down[1][-1][0]) % 180
assert abs((got - ang + 90) % 180 - 90) < 3, (got, ang)
ok(f"주변 기물 보고 집게 방향 고르기 (e7: {got:.0f}도, 실제 팔 자세에서 확인)")
print(f"\n{n_ok} checks passed")
