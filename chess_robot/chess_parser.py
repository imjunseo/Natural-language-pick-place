#!/usr/bin/env python3
"""
한국어 자연어 명령 -> 체스 명령(dict). 키워드 규칙 기반 (LLM/인터넷 불필요).

이해하는 말 예시
  "e2 폰 e4로 옮겨"        -> {"piece": "pawn", "from": "e2", "to": "e4"}
  "e2에서 e4", "e2e4"       -> {"from": "e2", "to": "e4"}
  "나이트 f3으로"           -> {"piece": "knight", "to": "f3"}
  "흑 퀸 d4로 가"           -> {"color": "black", "piece": "queen", "to": "d4"}
  "나이트로 d5 잡아"        -> {"piece": "knight", "to": "d5"}
  "킹사이드 캐슬링", "짧은 캐슬링", "O-O"   -> {"castle": "kingside"}
  "퀸사이드 캐슬링", "긴 캐슬링", "O-O-O"   -> {"castle": "queenside"}
  "e7 폰 e8 퀸으로 승격"    -> {"piece": "pawn", "from": "e7", "to": "e8", "promotion": "queen"}
칸 이름은 체스 표기 a1~h8 (a~h = 열, 1~8 = 행).
"""
import re
import chess

PIECE_WORDS = {
    "여왕": chess.QUEEN, "퀸": chess.QUEEN, "queen": chess.QUEEN,
    "킹": chess.KING, "왕": chess.KING, "king": chess.KING,
    "나이트": chess.KNIGHT, "기사": chess.KNIGHT, "knight": chess.KNIGHT,
    "비숍": chess.BISHOP, "bishop": chess.BISHOP,
    "룩": chess.ROOK, "rook": chess.ROOK,
    "폰": chess.PAWN, "병사": chess.PAWN, "pawn": chess.PAWN,
}
EN = {chess.PAWN: "pawn", chess.KNIGHT: "knight", chess.BISHOP: "bishop",
      chess.ROOK: "rook", chess.QUEEN: "queen", chess.KING: "king"}

_PIECE_RE = re.compile("|".join(sorted(map(re.escape, PIECE_WORDS), key=len, reverse=True)), re.I)
_SQ_RE = re.compile(r"(?<![a-z])([a-h])\s*([1-8])(?![0-9])", re.I)
_WHITE_RE = re.compile(r"백|흰|하얀|화이트|white", re.I)
_BLACK_RE = re.compile(r"흑|검은|검정|까만|블랙|black", re.I)
_CAPTURE_RE = re.compile(r"잡아|잡기|잡고|잡자|잡을|먹어|먹기|캡처|take|capture", re.I)
_PROMO_KW = re.compile(r"승격|프로모|promot|진급|변신|바꿔|바꾸", re.I)

_CASTLE_RE = re.compile(r"캐슬링|캐슬|castl|[o0]\s*-\s*[o0]", re.I)
_QSIDE_RE = re.compile(r"퀸\s*사이드|퀸\s*쪽|긴|롱|long|queen\s*side|[o0]\s*-\s*[o0]\s*-\s*[o0]", re.I)
_KSIDE_RE = re.compile(r"킹\s*사이드|킹\s*쪽|짧은|숏|short|king\s*side|[o0]\s*-\s*[o0]", re.I)


def parse(text, board=None):
    """
    반환:
      {"ok": True,  "cmd": {...}}               resolve_move()에 바로 넣을 수 있음
      {"ok": False, "text": "이해 못 한 이유"}
    board를 주면 '폰 + 끝 칸' 같은 승격 상황 판단에 사용
    """
    t = text.strip()
    if not t:
        return {"ok": False, "text": "명령이 비어 있습니다."}
    cmd = {}

    capture = bool(_CAPTURE_RE.search(t))

    # 1) 색 (백/흑) — 지정하면 차례 확인에 사용
    w, b = bool(_WHITE_RE.search(t)), bool(_BLACK_RE.search(t))
    if w and b and not capture:
        return {"ok": False, "text": "백과 흑이 둘 다 나왔어요. 한쪽만 말해 주세요."}
    if w and b:
        # '흑 나이트로 흰 폰 잡아' : 먼저 나온 색 = 움직이는 쪽
        mw, mb = _WHITE_RE.search(t).start(), _BLACK_RE.search(t).start()
        cmd["color"] = "white" if mw < mb else "black"
    elif w or b:
        cmd["color"] = "white" if w else "black"

    # 2) 캐슬링 (킹/퀸 단어가 들어 있어서 기물보다 먼저 처리)
    if _CASTLE_RE.search(t):
        if _QSIDE_RE.search(t):
            cmd["castle"] = "queenside"
        elif _KSIDE_RE.search(t):
            cmd["castle"] = "kingside"
        else:
            cmd["castle"] = None          # 방향 미정 -> 호출 측에서 되묻기
        return {"ok": True, "cmd": cmd}

    # 2-1) 잡기를 기물로 말한 경우: '흑 나이트로 흰 폰 잡아', '폰을 나이트로 잡아', '나이트가 폰 잡아'
    if capture and not _PROMO_KW.search(t):
        pm = [(m, PIECE_WORDS[m.group(0).lower()]) for m in _PIECE_RE.finditer(t)]
        if len(pm) == 2:
            def role(m):
                after = t[m.end():m.end() + 3]
                if re.match(r"\s*(을|를)", after):
                    return "target"
                if re.match(r"\s*(으로|로|가|이)", after):
                    return "mover"
                return None
            r0, r1 = role(pm[0][0]), role(pm[1][0])
            if r0 == "target" or r1 == "mover":
                mover, target = pm[1][1], pm[0][1]
            else:
                mover, target = pm[0][1], pm[1][1]
            cmd["piece"] = EN[mover]
            cmd["capture"] = EN[target]
            sq_ = [(m.group(1) + m.group(2)).lower() for m in _SQ_RE.finditer(t)]
            if len(sq_) == 1:
                cmd["to"] = sq_[0]
            elif len(sq_) == 2:
                cmd["from"], cmd["to"] = sq_
            return {"ok": True, "cmd": cmd}
        if len(pm) == 1 and not _SQ_RE.search(t):
            # '흰 폰 잡아' : 잡을 기물만 말함 (움직일 기물은 아무거나)
            cmd["capture"] = EN[pm[0][1]]
            if "color" in cmd and w != b:
                # 색이 하나만 나오면 그건 잡힐 기물 색일 가능성이 큼 -> 차례 확인에 쓰지 않음
                cmd.pop("color")
            return {"ok": True, "cmd": cmd}

    # 3) 칸 이름
    squares = [(m.group(1) + m.group(2)).lower() for m in _SQ_RE.finditer(t)]
    if len(squares) > 2:
        return {"ok": False, "text": f"칸 이름이 {len(squares)}개 나왔어요({', '.join(squares)}). 출발칸과 도착칸만 말해 주세요."}
    if not squares:
        return {"ok": False, "text": "칸 이름(a1~h8)을 찾지 못했어요. 예: '나이트 f3으로', 'e2 폰 e4로', '나이트로 폰 잡아'"}
    if len(squares) == 2:
        cmd["from"], cmd["to"] = squares
        if cmd["from"] == cmd["to"]:
            return {"ok": False, "text": "출발칸과 도착칸이 같습니다."}
    else:
        cmd["to"] = squares[0]

    # 4) 기물 이름. '퀸으로/나이트로'처럼 뒤에 (으)로가 붙은 기물은 승격일 수도 있음
    found = []
    for m in _PIECE_RE.finditer(t):
        ptype = PIECE_WORDS[m.group(0).lower()]
        ro = bool(re.match(r"\s*(으로|로)", t[m.end():]))
        found.append((ptype, ro))

    pawn_context = any(p == chess.PAWN for p, _ in found)
    last_rank = cmd["to"][1] in "18"
    if board is not None and "from" in cmd:
        p = board.piece_at(chess.parse_square(cmd["from"]))
        pawn_context |= bool(p and p.piece_type == chess.PAWN)
    elif board is not None and last_rank:
        to_sq = chess.parse_square(cmd["to"])     # 'e8 퀸으로'처럼 폰을 생략한 승격
        pawn_context |= any(m.promotion and m.to_square == to_sq for m in board.legal_moves)
    promo_kw = bool(_PROMO_KW.search(t))

    movers = []
    for ptype, ro in found:
        is_promo = (ptype not in (chess.PAWN, chess.KING) and ro
                    and (promo_kw or (pawn_context and last_rank)))
        if is_promo:
            if "promotion" in cmd and cmd["promotion"] != EN[ptype]:
                return {"ok": False, "text": "승격할 기물이 두 개 나왔어요."}
            cmd["promotion"] = EN[ptype]
        else:
            movers.append(ptype)
    if len(set(movers)) > 1:
        names = ", ".join(sorted({EN[p] for p in movers}))
        return {"ok": False, "text": f"움직일 기물이 여러 개 나왔어요({names}). 하나만 말해 주세요."}
    if movers:
        cmd["piece"] = EN[movers[0]]
    if promo_kw and "promotion" not in cmd:
        return {"ok": False, "text": "무엇으로 승격할지 말해 주세요. 예: 'e8 퀸으로 승격'"}
    return {"ok": True, "cmd": cmd}


def parse_promotion_word(text):
    """되묻기 답변('퀸', '나이트로')에서 승격 기물만 뽑기"""
    m = _PIECE_RE.search(text)
    if not m:
        return None
    p = PIECE_WORDS[m.group(0).lower()]
    return None if p in (chess.PAWN, chess.KING) else EN[p]
