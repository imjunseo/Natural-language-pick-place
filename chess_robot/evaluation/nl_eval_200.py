"""
자연어 명령 해석 확장 시험 (200문장)
- 기대 결과는 문장을 쓰면서 먼저 정하고, 해석기 결과에 맞춰 고치지 않는다.
- 판정
  ok      : 상태 ok + 기대 수(UCI) 일치
  ask     : 상태 ask + 후보 집합 일치
  illegal : 실행하지 않음(규칙 위반·빈칸·게임 종료 등으로 거절)
  refuse  : 해석 불가 입력 — 수를 실행하지 않으면 정답(parse 실패·거절·되묻기)
사용: cd chess_robot && python3 evaluation/nl_eval_200.py --csv evaluation/nl_results_200.csv
"""
import chess, sys, json, csv, os
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from chess_parser import parse
from chess_rules import resolve_move


def san(*moves, fen=None):
    b = chess.Board(fen) if fen else chess.Board()
    for m in moves:
        b.push_san(m)
    return b


P = {
    "S": chess.Board(),                                                    # 시작 배치 (백)
    "S2": san("e4"),                                                       # 흑 첫 수
    "A": san("e4", "e5", "Nf3", "Nf6", "Be2"),                             # 흑: Nf6xe4 가능
    "IT": san("e4", "e5", "Nf3", "Nc6", "Bc4", "Bc5"),                     # 이탈리안, 백 차례
    "CS": san("e4", "e5", "Nf3", "Nc6", "Bc4", "Bc5", "d3", "d6", "Be3", "Be6",
              "Nc3", "Nf6", "Qd2", "Qd7"),                                 # 백 양쪽 캐슬링 가능
    "CH": san("e4", "f6", "Be2", "a6", "Bh5"),                             # 흑 체크, 유일 수 g6
    "CH2": san("e4", "e5", "Nf3", "Nc6", "Bc4", "Bc5", "c3", "Nf6", "d4", "exd4",
               "cxd4", "Bb4"),                                             # 백 체크(Bb4+)
    "EP": san("e4", "a6", "e5", "d5"),                                     # 백 e5xd6 앙파상
    "PR": chess.Board("8/P6k/8/8/8/8/8/K7 w - - 0 1"),                     # 백 a7 승격
    "AN": chess.Board("4k3/8/8/8/8/2N3N1/8/4K3 w - - 0 1"),                # 나이트 둘: e4/e2 둘 다
    "AR": chess.Board("4k3/8/8/8/8/8/8/R4RK1 w - - 0 1"),                  # 룩 둘: d1/c1 둘 다
    "AX": chess.Board("4k3/8/8/3p4/5N2/2N5/8/4K3 w - - 0 1"),              # 나이트 c3·f4 둘 다 d5 잡기 가능
    "MT": san("f3", "e5", "g4", "Qh4"),                                    # 백 체크메이트됨(게임 종료)
}

C = []   # (group, pos, text, expected, extra)
def ok(pos, text, uci): C.append(("정상", pos, text, "ok", uci))
def ask(pos, text, cands): C.append(("모호", pos, text, "ask", sorted(cands)))
def bad(sub, pos, text): C.append(("불가-" + sub, pos, text, "illegal", None))
def nope(pos, text): C.append(("해석불가", pos, text, "refuse", None))

# ---------------- 정상 (115) ----------------
# 시작 배치 폰 / 기물 (백)
for t in ["흰색 폰 e4로 옮겨줘", "e2 e4", "e2e4", "e2에서 e4로", "폰 e4",
          "하얀 폰을 e4로 이동", "e4로 폰 옮겨", "e2 폰 e4로 두 칸",
          "E2 E4", "e2-e4", "흰 폰 e2에서 e4", "e4", "폰을 e4에 놔줘"]:
    ok("S", t, "e2e4")
for t in ["d2 d4", "폰 d4", "백 폰 d4로"]:
    ok("S", t, "d2d4")
ok("S", "폰 d3", "d2d3"); ok("S", "c2 c4", "c2c4"); ok("S", "폰 c3로", "c2c3")
ok("S", "흰 폰 h3", "h2h3"); ok("S", "a2 a4", "a2a4"); ok("S", "폰 g3", "g2g3")
ok("S", "f2 f4", "f2f4"); ok("S", "b2 폰 b3", "b2b3")
for t in ["나이트 f3으로 가", "나이트 f3", "g1 나이트 f3", "백 나이트 f3로", "g1 f3",
          "하얀 나이트를 f3으로 옮겨줘", "기사 f3"]:
    ok("S", t, "g1f3")
for t in ["나이트 c3", "b1 나이트 c3로", "흰색 나이트 c3에 놔"]:
    ok("S", t, "b1c3")
ok("S", "나이트 h3", "g1h3"); ok("S", "나이트 a3로", "b1a3")
# 흑 첫 수
for t, u in [("검은색 폰 e5", "e7e5"), ("흑 폰 e5로", "e7e5"), ("e7 e5", "e7e5"),
             ("폰 c5", "c7c5"), ("까만 폰 d5", "d7d5"), ("흑 나이트 f6", "g8f6"),
             ("나이트 c6로", "b8c6"), ("검정 폰 d6", "d7d6"), ("g8 f6", "g8f6"),
             ("폰 e6", "e7e6")]:
    ok("S2", t, u)
# 잡기 (흑, A)
for t in ["나이트로 e4 잡아", "흑 나이트로 흰 폰 잡아", "폰을 나이트로 잡아", "흰 폰 잡아",
          "f6 e4", "f6에서 e4 잡기", "나이트 e4", "나이트로 폰 잡아", "검은 나이트가 흰 폰을 잡아",
          "e4 폰 잡아", "f6 나이트로 e4 폰 먹어", "흰 폰을 나이트로 잡아", "나이트 e4 잡아줘"]:
    ok("A", t, "f6e4")
for t, u in [("흑 비숍 c5로", "f8c5"), ("검은색 폰 d6", "d7d6"), ("비숍 d6", "f8d6"),
             ("나이트 c6", "b8c6"), ("폰 a6", "a7a6"), ("퀸 e7", "d8e7")]:
    ok("A", t, u)
# 이탈리안 백 차례
for t, u in [("폰 c3", "c2c3"), ("캐슬링", "e1g1"), ("킹사이드 캐슬링", "e1g1"),
             ("나이트 c3", "b1c3"), ("비숍 f7 잡아", "c4f7"), ("비숍으로 f7 폰 잡아", "c4f7"),
             ("d2 d3", "d2d3"), ("룩 f1", "h1f1"), ("킹 f1", "e1f1"), ("퀸 e2", "d1e2"),
             ("나이트 g5", "f3g5"), ("나이트로 e5 잡아", "f3e5"), ("흰 나이트로 검은 폰 잡아", "f3e5")]:
    ok("IT", t, u)
# 캐슬링 양쪽
for t, u in [("킹사이드 캐슬링 해줘", "e1g1"), ("짧은 캐슬링", "e1g1"), ("숏 캐슬링", "e1g1"),
             ("퀸사이드 캐슬링", "e1c1"), ("긴 캐슬링", "e1c1"), ("롱 캐슬링 해", "e1c1"),
             ("O-O", "e1g1"), ("O-O-O", "e1c1"), ("e1 g1", "e1g1"), ("킹 c1", "e1c1")]:
    ok("CS", t, u)
# 체크 상황
for t in ["g7 g6", "폰 g6", "흑 폰 g6로 막아", "g6"]:
    ok("CH", t, "g7g6")
for t, u in [("비숍 d2로 막아", "c1d2"), ("나이트 c3", "b1c3"), ("킹 f1", "e1f1"),
             ("킹 e2", "e1e2"), ("b1 나이트 d2로", "b1d2"), ("퀸 d2", "d1d2")]:
    ok("CH2", t, u)
# 앙파상 / 승격
for t in ["e5 d6", "앙파상", "폰으로 d5 폰 잡아 앙파상", "e5에서 d6로 앙파상", "폰 d6"]:
    ok("EP", t, "e5d6")
for t, u in [("a7 a8 퀸으로 승격", "a7a8q"), ("폰 a8 퀸", "a7a8q"), ("a8 퀸 승격", "a7a8q"),
             ("a7 a8 나이트로 승격", "a7a8n"), ("폰 a8 룩으로", "a7a8r"), ("a8에서 퀸 만들어", "a7a8q")]:
    ok("PR", t, u)
# 모호하지만 칸으로 특정
for t, u in [("c3 나이트 e4", "c3e4"), ("g3 나이트 e4로", "g3e4"), ("c3에서 e2", "c3e2"),
             ("a1 룩 d1", "a1d1"), ("f1 룩 c1로", "f1c1")]:
    ok("AN" if "나이트" in t or t.startswith("c3에서") else "AR", t, u)

# ---------------- 모호 → 되묻기 (20) ----------------
for t in ["나이트 e4", "나이트 e4로 가", "백 나이트 e4", "나이트 e2로", "나이트 e2", "e4로 나이트"]:
    ask("AN", t, ["c3e4", "g3e4"] if "e4" in t else ["c3e2", "g3e2"])
for t in ["룩 d1", "룩 d1로", "흰 룩 c1", "룩 c1", "룩 e1로 가", "d1로 룩"]:
    c = {"d1": ["a1d1", "f1d1"], "c1": ["a1c1", "f1c1"], "e1": ["a1e1", "f1e1"]}
    sq = [s for s in ("d1", "c1", "e1") if s in t][0]
    ask("AR", t, c[sq])
for t in ["나이트로 d5 잡아", "d5 폰 잡아", "나이트로 폰 잡아", "나이트 d5"]:
    ask("AX", t, ["c3d5", "f4d5"])
ask("CH2", "나이트 d2로 막아", ["b1d2", "f3d2"])
for t in ["승격", "a8", "폰 a8", "a7 a8"]:
    ask("PR", t, ["a7a8b", "a7a8n", "a7a8q", "a7a8r"])

# ---------------- 실행 불가 (45) ----------------
for t in ["e3 e4", "e4에서 e5로", "d5 폰 d6", "f3 나이트 e5", "c4 비숍 f7", "e5 e6"]:
    bad("빈칸", "S", t)
for t in ["킹 e3", "e2 e5", "비숍 c4", "룩 a3", "퀸 d3", "흑 폰 e5", "나이트 e4", "폰 e5",
          "킹 e2", "비숍 b5", "룩 h3", "퀸 h5", "a1 a5", "d2 d5", "나이트 d2", "폰 d2 잡아",
          "캐슬링", "퀸사이드 캐슬링", "킹사이드 캐슬링", "흰 나이트로 흑 폰 잡아"]:
    bad("규칙", "S", t)
for t in ["흑 나이트로 흰 비숍 잡아", "나이트로 비숍 잡아", "e5 e4", "퀸 h4", "킹 f7"]:
    bad("규칙", "A", t)
for t in ["h7 h6", "d7 d5", "킹 f7", "나이트 f6", "e7 e5", "킹 e7"]:
    bad("체크", "CH", t)
for t in ["d4 d5", "나이트 g5", "캐슬링", "비숍 f7 잡아"]:
    bad("체크", "CH2", t)
for t in ["e2 e4", "폰 e4", "킹 f2", "나이트 c3"]:
    bad("종료", "MT", t)

# ---------------- 해석 불가 (20) ----------------
for t in ["오른쪽 나이트 앞으로", "씨4로 비숍", "아무거나 둬", "제일 좋은 수 둬", "안녕",
          "왼쪽 폰 한 칸", "그거 저기로", "이기는 수", "다음", "말 하나 움직여",
          "킹 옆으로", "z9로 가", "e9 폰", "체크메이트 해줘", "상대 퀸 잡아",
          "ㅇㅇ", "빨리", "아까 그거 다시", "폰 앞으로 두 칸", "비숍 대각선"]:
    nope("S" if t != "상대 퀸 잡아" else "IT", t)


def run(board, text):
    p = parse(text, board)
    if not p["ok"]:
        return "parse_fail", None, p.get("text", "")
    r = resolve_move(board, p["cmd"])
    return r["status"], (r.get("uci") if r["status"] == "ok" else r.get("candidates")), r.get("text", "")


def main():
    # 판 유효성 + AX 후보 확정(규칙으로 계산)
    for k, b in P.items():
        assert b.is_valid() or b.is_game_over(), k
    ax = P["AX"]
    ax_cands = sorted(m.uci() for m in ax.legal_moves if m.to_square == chess.D5)
    fixed = []
    for g, pos, t, e, x in C:
        if pos == "AX" and e == "ask":
            x = ax_cands
        fixed.append((g, pos, t, e, x))
    rows, stat = [], {}
    for g, pos, t, e, x in fixed:
        st, out, msg = run(P[pos].copy(), t)
        if e == "ok":
            good = st == "ok" and out == x
        elif e == "ask":
            good = st == "ask" and sorted(out or []) == x
        elif e == "illegal":
            good = st in ("illegal", "parse_fail") and st != "ok"
        else:
            good = st != "ok"
        key = g.split("-")[0]
        stat.setdefault(key, [0, 0]); stat[key][0] += good; stat[key][1] += 1
        if g.startswith("불가"):
            stat.setdefault(g, [0, 0]); stat[g][0] += good; stat[g][1] += 1
        rows.append(dict(group=g, position=pos, text=t, expected=e, expected_move=json.dumps(x),
                         status=st, output=json.dumps(out), correct=int(good), message=msg))
    n = len(rows); tot = sum(r["correct"] for r in rows)
    print("AX 후보:", ax_cands)
    for k, (a, b) in stat.items():
        print(f"{k}: {a}/{b}")
    print(f"TOTAL: {tot}/{n} ({tot / n * 100:.1f}%)")
    print("\n틀린 사례")
    for r in rows:
        if not r["correct"]:
            print(f"  [{r['group']}] {r['position']} '{r['text']}' 기대={r['expected']} {r['expected_move']} → {r['status']} {r['output']} | {r['message'][:60]}")
    if "--csv" in sys.argv:
        with open(sys.argv[sys.argv.index("--csv") + 1], "w", newline="", encoding="utf-8-sig") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)


if __name__ == "__main__":
    main()
