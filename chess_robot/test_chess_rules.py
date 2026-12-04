#!/usr/bin/env python3
"""chess_rules.py 동작 확인용 테스트. 실행: python3 test_chess_rules.py chess_gz_out/square_centers.json"""
import sys
import chess
from chess_rules import resolve_move, plan_actions, handle_command, board_summary, Layout

L = Layout(sys.argv[1] if len(sys.argv) > 1 else "chess_gz_out/square_centers.json")
ok = 0


def check(name, board, cmd, status, uci=None, contains=None):
    global ok
    r = resolve_move(board, cmd)
    assert r["status"] == status, (name, r)
    if uci:
        assert r["uci"] == uci, (name, r)
    if contains:
        assert contains in r["text"], (name, r["text"])
    print(f"[PASS] {name:28s} -> {r['status']:7s} {r.get('uci', '')} | {r['text']}")
    ok += 1
    return r


B = chess.Board()
check("나이트 f3 (유일 후보)", B, {"piece": "knight", "to": "f3"}, "ok", "g1f3")
check("퀸 d5 (시작, 길 막힘)", B, {"piece": "queen", "to": "d5"}, "illegal", contains="막혀")
check("흑 퀸 (차례 아님)", B, {"color": "black", "piece": "queen", "to": "d5"}, "illegal", contains="백 차례")
check("룩 a2 (같은 편 있음)", B, {"piece": "rook", "to": "a2"}, "illegal", contains="같은 편")
check("e2 폰 e4", B, {"piece": "pawn", "from": "e2", "to": "e4"}, "ok", "e2e4")
check("나이트 e4 (규칙상 불가)", B, {"piece": "knight", "to": "e4"}, "illegal", contains="갈 수 없습니다")

amb = chess.Board("4k3/8/8/8/8/8/8/1N3NK1 w - - 0 1")
check("나이트 d2 (두 개 가능)", amb, {"piece": "knight", "to": "d2"}, "ask")
check("b1 나이트 d2 (출발칸 지정)", amb, {"piece": "knight", "from": "b1", "to": "d2"}, "ok", "b1d2")

pin = chess.Board("4k3/4r3/8/8/8/8/4B3/4K3 w - - 0 1")
check("핀 걸린 비숍 d3", pin, {"piece": "bishop", "to": "d3"}, "illegal", contains="핀")

cst = chess.Board("r3k2r/8/8/8/8/8/8/R3K2R w KQkq - 0 1")
r = check("캐슬링 킹 쪽", cst, {"castle": "kingside"}, "ok", "e1g1")
steps = plan_actions(cst, r["move"], L)
assert [s["from"] + ">" + s["to"] for s in steps] == ["e1>g1", "h1>f1"], steps
print("        캐슬링 동작:", [s["from"] + ">" + s["to"] for s in steps]); ok += 1

cap = chess.Board(); cap.push_san("e4"); cap.push_san("d5")
res = handle_command(cap, {"piece": "pawn", "from": "e4", "to": "d5"}, L)
assert res["status"] == "ok" and [s["to"] for s in res["steps"]] == ["graveyard", "d5"], res
print("[PASS] e4xd5 잡기 동작:", [(s["piece"], s["from"], s["to"]) for s in res["steps"]]); ok += 1

ep = chess.Board("4k3/8/8/3pP3/8/8/8/4K3 w - d6 0 1")
res = handle_command(ep, {"piece": "pawn", "to": "d6"}, L)
assert res["status"] == "ok" and res["steps"][0]["from"] == "d5", res
print("[PASS] 앙파상: 잡힌 폰 위치 d5에서 먼저 치움"); ok += 1

pr = chess.Board("4k3/P7/8/8/8/8/8/4K3 w - - 0 1")
check("프로모션 종류 미지정", pr, {"piece": "pawn", "to": "a8"}, "ask", contains="승격")
check("프로모션 퀸 지정", pr, {"piece": "pawn", "to": "a8", "promotion": "queen"}, "ok", "a7a8q")

chk = chess.Board("4k3/8/8/8/8/8/3q4/R3K3 w Q - 0 1")
check("체크 상태에서 룩 a5", chk, {"piece": "rook", "to": "a5"}, "illegal", contains="체크")

print("\n예시 동작 계획 (시작 위치에서 나이트 f3):")
for s in handle_command(chess.Board(), {"piece": "knight", "to": "f3"}, L)["steps"]:
    print("  ", s)
print("\nLLM 프롬프트용 판 요약(앞부분):", board_summary(chess.Board())[:80], "...")
print(f"\n{ok} checks passed")
