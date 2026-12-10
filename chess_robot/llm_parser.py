#!/usr/bin/env python3
"""
LLM 으로 자연어 명령 해석 (키워드 규칙이 실패했을 때 쓰는 보조 해석기).

LLM 은 '수가 규칙상 되는지'는 판단하지 않는다. 사용자 말을 슬롯(JSON)으로 바꾸기만 하고,
그 결과는 키워드 해석 결과와 똑같이 chess_rules.resolve_move() 규칙 검사를 거친다.
→ LLM 이 엉뚱한 수를 말해도 로봇은 규칙에 맞지 않으면 움직이지 않음.

지원하는 LLM (추가 설치 없이 파이썬 기본 라이브러리만 사용)
  1) Claude API    : 환경변수 ANTHROPIC_API_KEY
  2) OpenAI 호환 API: 환경변수 OPENAI_API_KEY (+ 필요하면 LLM_BASE_URL)
                     로컬 Ollama 도 가능: LLM_BASE_URL=http://localhost:11434/v1 , 키 없이
  모델은 --llm-model 또는 환경변수 LLM_MODEL 로 바꿈.
"""
import json
import os
import re
import urllib.request
import urllib.error
import chess

DEFAULT_MODEL = {"anthropic": "claude-haiku-5-5", "openai": "gpt-4o-mini"}
KO = {chess.PAWN: "폰", chess.KNIGHT: "나이트", chess.BISHOP: "비숍",
      chess.ROOK: "룩", chess.QUEEN: "퀸", chess.KING: "킹"}
SIDE = {chess.WHITE: "백", chess.BLACK: "흑"}

SYSTEM = """너는 체스 로봇의 명령 해석기다. 사용자의 한국어(또는 영어) 말을 아래 JSON 하나로만 바꿔라. 설명·코드블록 없이 JSON만 출력.

출력 형식 (해당하는 키만 넣기):
{"piece": "pawn|knight|bishop|rook|queen|king", "from": "e2", "to": "e4", "color": "white|black", "castle": "kingside|queenside", "promotion": "queen|rook|bishop|knight"}
이해할 수 없거나 체스 수가 아니면: {"error": "짧은 한국어 이유"}

규칙
- 칸 이름은 a1~h8 소문자. 음성 인식으로 들어온 말도 고쳐라: "이투"→e2, "에이 원"→a1, "E 4"→e4, "디사"→d4, "에프삼"→f3.
- 판 정보와 '둘 수 있는 수' 목록을 보고 "왼쪽 나이트", "킹 쪽 비숍", "제일 앞 폰", "폰 두 칸 앞으로" 같은 말을 실제 from/to 칸으로 바꿔라.
- 방향은 지금 둘 차례인 사람 기준이다. 백: 앞 = 숫자가 커지는 쪽, 왼쪽 = a열 쪽. 흑: 앞 = 숫자가 작아지는 쪽, 왼쪽 = h열 쪽.
- 사용자가 말한 수가 규칙상 안 되는 수여도 고치지 말고 말한 그대로 from/to 를 적어라. (규칙 검사는 다른 프로그램이 함)
- 캐슬링: 짧은/킹 쪽 = kingside, 긴/퀸 쪽 = queenside. 방향을 말 안 하면 둘 수 있는 쪽 하나만 있을 때 그쪽, 아니면 error.
- 수를 되돌리기·취소·판 보기 같은 요청은 {"error": "수가 아닌 요청"}."""


def _board_text(board):
    lines = [f"지금 차례: {SIDE[board.turn]}"]
    for color in (chess.WHITE, chess.BLACK):
        items = [f"{KO[p.piece_type]} {chess.square_name(s)}" for s, p in sorted(board.piece_map().items()) if p.color == color]
        lines.append(f"{SIDE[color]} 기물: " + ", ".join(items))
    moves = []
    for m in board.legal_moves:
        p = board.piece_at(m.from_square)
        s = f"{KO[p.piece_type]} {chess.square_name(m.from_square)}->{chess.square_name(m.to_square)}"
        if m.promotion:
            s += f"(승격 {KO[m.promotion]})"
        moves.append(s)
    lines.append("둘 수 있는 수: " + "; ".join(sorted(set(moves))))
    if board.is_check():
        lines.append("주의: 지금 체크 상태")
    return "\n".join(lines)


def _extract_json(text):
    text = text.strip()
    m = re.search(r"\{.*\}", text, re.S)
    if not m:
        raise ValueError(f"JSON 이 없음: {text[:80]}")
    return json.loads(m.group(0))


class LLMParser:
    def __init__(self, provider=None, model=None, timeout=20.0):
        self.provider = provider or self.detect()
        if self.provider is None:
            raise RuntimeError("LLM 키가 없습니다. ANTHROPIC_API_KEY 또는 OPENAI_API_KEY(또는 LLM_BASE_URL)를 설정해 주세요.")
        self.model = model or os.environ.get("LLM_MODEL") or DEFAULT_MODEL[self.provider]
        self.timeout = timeout

    @staticmethod
    def detect():
        if os.environ.get("ANTHROPIC_API_KEY"):
            return "anthropic"
        if os.environ.get("OPENAI_API_KEY") or os.environ.get("LLM_BASE_URL"):
            return "openai"
        return None

    def _post(self, url, headers, body):
        req = urllib.request.Request(url, data=json.dumps(body).encode(), headers=headers, method="POST")
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                return json.loads(r.read().decode())
        except urllib.error.HTTPError as e:
            raise RuntimeError(f"LLM 서버 오류 {e.code}: {e.read().decode()[:200]}")
        except urllib.error.URLError as e:
            raise RuntimeError(f"LLM 서버에 연결 못 함: {e.reason}")

    def _ask(self, user):
        if self.provider == "anthropic":
            d = self._post(os.environ.get("ANTHROPIC_BASE_URL", "https://api.anthropic.com").rstrip("/") + "/v1/messages",
                           {"x-api-key": os.environ["ANTHROPIC_API_KEY"], "anthropic-version": "2023-06-01",
                            "content-type": "application/json"},
                           {"model": self.model, "max_tokens": 200, "temperature": 0, "system": SYSTEM,
                            "messages": [{"role": "user", "content": user}]})
            return "".join(b.get("text", "") for b in d.get("content", []))
        base = os.environ.get("LLM_BASE_URL", "https://api.openai.com/v1").rstrip("/")
        headers = {"content-type": "application/json"}
        if os.environ.get("OPENAI_API_KEY"):
            headers["Authorization"] = "Bearer " + os.environ["OPENAI_API_KEY"]
        d = self._post(base + "/chat/completions", headers,
                       {"model": self.model, "temperature": 0, "max_tokens": 200,
                        "messages": [{"role": "system", "content": SYSTEM}, {"role": "user", "content": user}]})
        return d["choices"][0]["message"]["content"]

    def parse(self, text, board):
        """반환: {"ok": True, "cmd": {...}, "raw": ...} 또는 {"ok": False, "text": 이유}"""
        user = f"[판 정보]\n{_board_text(board)}\n\n[사용자 명령]\n{text}"
        try:
            raw = self._ask(user)
            d = _extract_json(raw)
        except Exception as e:
            return {"ok": False, "text": f"LLM 해석 실패: {e}"}
        if "error" in d:
            return {"ok": False, "text": "LLM: " + str(d["error"]), "raw": raw}
        cmd = {}
        for k in ("piece", "from", "to", "color", "castle", "promotion"):
            v = d.get(k)
            if v:
                cmd[k] = str(v).strip().lower()
        for k in ("from", "to"):
            if k in cmd and not re.fullmatch(r"[a-h][1-8]", cmd[k]):
                return {"ok": False, "text": f"LLM 이 이상한 칸 이름을 줌: {cmd[k]}", "raw": raw}
        if "castle" not in cmd and "to" not in cmd:
            return {"ok": False, "text": "LLM 결과에 도착칸이 없음", "raw": raw}
        return {"ok": True, "cmd": cmd, "raw": raw}


def describe(cmd):
    """슬롯을 사람이 읽기 좋게"""
    if cmd.get("castle"):
        return f"{'킹사이드' if cmd['castle'] == 'kingside' else '퀸사이드'} 캐슬링"
    names = {"pawn": "폰", "knight": "나이트", "bishop": "비숍", "rook": "룩", "queen": "퀸", "king": "킹"}
    s = ("흑 " if cmd.get("color") == "black" else "백 " if cmd.get("color") == "white" else "")
    s += names.get(cmd.get("piece", ""), "기물") + " "
    s += (cmd["from"] + " → " if cmd.get("from") else "") + cmd.get("to", "?")
    if cmd.get("promotion"):
        s += f" ({names.get(cmd['promotion'], cmd['promotion'])} 승격)"
    return s
