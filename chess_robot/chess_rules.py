#!/usr/bin/env python3
"""
체스 규칙 적용 + 로봇 동작 계획 모듈 (python-chess 기반)

흐름
  자연어 ──chess_parser(키워드 규칙, 나중에 LLM으로 교체 가능)──> 슬롯(JSON)
         ──resolve_move()──> 합법 수 1개 / 되묻기 / 거절(이유)
                                   │
                                   └─ ok ──plan_actions()──> pick/place 단계 목록(로봇 좌표 포함)
                                                         ──> 로봇 실행 성공 후 board.push(move)

LLM이 채울 슬롯(JSON) 예시
  "퀸을 d5로 옮겨줘"           -> {"piece": "queen", "to": "d5"}
  "e2 폰 e4로"                -> {"piece": "pawn", "from": "e2", "to": "e4"}
  "킹 쪽 나이트 f3로"          -> {"piece": "knight", "from": "g1", "to": "f3"}   (LLM이 board_summary()를 보고 from 채움)
  "캐슬링 해줘(짧은 쪽)"        -> {"castle": "kingside"}
  "흑 퀸 d4로"                -> {"color": "black", "piece": "queen", "to": "d4"}
LLM은 '수의 합법성'을 판단하지 않는다. 합법성 판단은 전부 python-chess가 한다.
"""
import json
import math
import chess

PIECE_TYPES = {
    "pawn": chess.PAWN, "knight": chess.KNIGHT, "bishop": chess.BISHOP,
    "rook": chess.ROOK, "queen": chess.QUEEN, "king": chess.KING,
    # 한국어 별칭 (LLM이 한국어로 채워도 동작하도록)
    "폰": chess.PAWN, "나이트": chess.KNIGHT, "비숍": chess.BISHOP,
    "룩": chess.ROOK, "퀸": chess.QUEEN, "킹": chess.KING,
}
KO = {chess.PAWN: "폰", chess.KNIGHT: "나이트", chess.BISHOP: "비숍",
      chess.ROOK: "룩", chess.QUEEN: "퀸", chess.KING: "킹"}
EN = {chess.PAWN: "pawn", chess.KNIGHT: "knight", chess.BISHOP: "bishop",
      chess.ROOK: "rook", chess.QUEEN: "queen", chess.KING: "king"}
SIDE_KO = {chess.WHITE: "백", chess.BLACK: "흑"}


def _j(word, with_batchim, without):
    """한국어 조사: 마지막 글자 받침 유무로 선택 (예: 폰이 / 나이트가)"""
    c = word[-1]
    if "가" <= c <= "힣":
        return word + (with_batchim if (ord(c) - 0xAC00) % 28 else without)
    return word + with_batchim


def _sq(name):
    try:
        return chess.parse_square(name.strip().lower())
    except (ValueError, AttributeError):
        return None


def board_summary(board):
    """LLM 프롬프트에 넣을 현재 판 상태 (예: '백 킹 e1, 백 퀸 d1, ...')"""
    items = []
    for sq, p in sorted(board.piece_map().items()):
        items.append(f"{SIDE_KO[p.color]} {KO[p.piece_type]} {chess.square_name(sq)}")
    return f"차례: {SIDE_KO[board.turn]}\n" + ", ".join(items)


def _ko_move(board, mv):
    p = board.piece_at(mv.from_square)
    s = f"{KO[p.piece_type]} {chess.square_name(mv.from_square)}→{chess.square_name(mv.to_square)}"
    return s + (" (잡기)" if board.is_capture(mv) else "")


def _why_illegal(board, ptype, frm, to):
    """합법 후보가 0개일 때 사용자에게 보여줄 이유"""
    side = board.turn
    name = KO.get(ptype, "기물") if ptype else "기물"
    own = board.pieces(ptype, side) if ptype else chess.SquareSet(board.occupied_co[side])
    if frm is not None:
        p = board.piece_at(frm)
        if p is None:
            return f"{chess.square_name(frm)}에 기물이 없습니다."
        if p.color != side:
            return f"{chess.square_name(frm)}의 기물은 {SIDE_KO[p.color]} 기물입니다. 지금은 {SIDE_KO[side]} 차례입니다."
        if ptype and p.piece_type != ptype:
            return f"{chess.square_name(frm)}에 있는 기물은 {KO[p.piece_type]}입니다."
        own = chess.SquareSet([frm])
    if not own:
        return f"{SIDE_KO[side]} {_j(name, '이', '가')} 판에 없습니다."
    tp = board.piece_at(to)
    if tp is not None and tp.color == side:
        return f"{chess.square_name(to)}에는 이미 같은 편 {_j(KO[tp.piece_type], '이', '가')} 있습니다."
    # 규칙상 이동은 되지만 킹이 위험해지는 경우 (핀, 체크 회피 실패)
    pseudo = [m for m in board.pseudo_legal_moves if m.from_square in own and m.to_square == to]
    if pseudo:
        if board.is_check():
            return f"지금 {SIDE_KO[side]} 킹이 체크 상태라, 체크를 벗어나는 수만 둘 수 있습니다."
        return f"그 수를 두면 {SIDE_KO[side]} 킹이 공격받게 되어 둘 수 없습니다(핀)."
    # 직선/대각선 이동인데 중간이 막힌 경우
    for f in own:
        pc = board.piece_at(f)
        df = abs(chess.square_file(f) - chess.square_file(to)); dr = abs(chess.square_rank(f) - chess.square_rank(to))
        straight, diag = (df == 0 or dr == 0), (df == dr)
        fits = ((pc.piece_type == chess.ROOK and straight) or (pc.piece_type == chess.BISHOP and diag)
                or (pc.piece_type == chess.QUEEN and (straight or diag)))
        if fits and chess.between(f, to) & board.occupied:
            return f"{chess.square_name(f)}의 {KO[pc.piece_type]}에서 {chess.square_name(to)}까지 가는 길이 막혀 있습니다."
    return f"{_j(name, '은', '는')} 규칙상 {chess.square_name(to)} 칸으로 갈 수 없습니다."


def resolve_move(board, cmd):
    """
    cmd(dict, LLM 출력) -> 결과(dict)
      {"status": "ok", "move": chess.Move, "uci": "d1d5", "text": "..."}
      {"status": "ask", "candidates": [uci, ...], "text": "어느 기물로 둘까요? ..."}
      {"status": "illegal", "text": "이유"}
    """
    if board.is_game_over():
        return {"status": "illegal", "text": f"게임이 끝났습니다 ({board.result()})."}

    color = cmd.get("color")
    if color:
        want = chess.WHITE if color.lower() in ("white", "백", "w") else chess.BLACK
        if want != board.turn:
            return {"status": "illegal", "text": f"지금은 {SIDE_KO[board.turn]} 차례입니다."}

    # 캐슬링
    if cmd.get("castle"):
        side = cmd["castle"].lower()
        k = board.king(board.turn)
        rank = 0 if board.turn == chess.WHITE else 7
        to = chess.square(6 if side.startswith("king") or side in ("short", "짧은") else 2, rank)
        mv = chess.Move(k, to) if k is not None else None
        if mv and board.is_castling(mv) and board.is_legal(mv):
            return {"status": "ok", "move": mv, "uci": mv.uci(), "text": "캐슬링"}
        return {"status": "illegal", "text": "지금은 그 방향으로 캐슬링할 수 없습니다(킹/룩이 움직였거나, 사이가 막혔거나, 체크 관련 조건)."}

    to = _sq(cmd.get("to", ""))
    cap = PIECE_TYPES.get(str(cmd.get("capture", "")).lower()) if cmd.get("capture") else None
    if to is None and cap is None:
        return {"status": "illegal", "text": "목적지 칸을 알 수 없습니다. 예: 'd5'"}
    frm = _sq(cmd["from"]) if cmd.get("from") else None
    ptype = PIECE_TYPES.get(str(cmd.get("piece", "")).lower()) if cmd.get("piece") else None
    promo = PIECE_TYPES.get(str(cmd.get("promotion", "")).lower()) if cmd.get("promotion") else None

    cands = []
    for m in board.legal_moves:
        if to is not None and m.to_square != to:
            continue
        if cap is not None:
            if not board.is_capture(m):
                continue
            ctype = chess.PAWN if board.is_en_passant(m) else board.piece_type_at(m.to_square)
            if ctype != cap:
                continue
        if frm is not None and m.from_square != frm:
            continue
        if ptype is not None and board.piece_type_at(m.from_square) != ptype:
            continue
        if m.promotion and promo and m.promotion != promo:
            continue
        cands.append(m)

    # 프로모션: 기물 종류가 안 정해졌으면 되묻기 (같은 출발칸에서 4가지 후보가 생김)
    if cands and all(m.promotion for m in cands) and len({m.from_square for m in cands}) == 1 and promo is None:
        return {"status": "ask", "candidates": [m.uci() for m in cands],
                "text": "폰이 끝 칸에 도착합니다. 무엇으로 승격할까요? (퀸/룩/비숍/나이트)"}

    if len(cands) == 1:
        return {"status": "ok", "move": cands[0], "uci": cands[0].uci(), "text": _ko_move(board, cands[0])}
    if len(cands) > 1:
        opts = [f"{i+1}) {_ko_move(board, m)}" for i, m in enumerate(cands)]
        return {"status": "ask", "candidates": [m.uci() for m in cands],
                "text": "여러 기물이 갈 수 있습니다. 어느 것으로 둘까요? " + " / ".join(opts)}
    if to is None:
        who = KO[ptype] if ptype else "어떤 기물"
        return {"status": "illegal", "text": f"지금 {who}(으)로 잡을 수 있는 {KO[cap]}이(가) 없습니다."}
    return {"status": "illegal", "text": _why_illegal(board, ptype, frm, to)}


# ---------------------------------------------------------------- 로봇 동작 계획
class Layout:
    """square_centers.json(make_chess.py 출력)으로 칸 좌표·기물 높이를 제공"""

    def __init__(self, path):
        d = json.load(open(path))
        self.path, self.meta = path, d
        self.sq = d["squares"]; self.s = d["square_m"]; self.top = d["board_top_z_m"]
        self.h = d["piece_height_m"]; self.r = d.get("piece_radius_m", 0.33 * self.s)
        self.n = d.get("board", 8)
        self.gap = d.get("gap_m", self.sq["a1"]["x"] - self.s / 2)
        self.grasp = d.get("piece_grasp_z_m") or {k: self.top + v * 0.75 for k, v in self.h.items()}
        self.grave_y0 = d.get("grave_y0_m", self.n / 2 * self.s + 0.027)
        self.center0 = tuple(d.get("board_center_m", [self.gap + self.n / 2 * self.s, 0.0]))
        self.local = {k: (v["x"] - self.center0[0], v["y"] - self.center0[1]) for k, v in self.sq.items()}
        self.pose = (self.center0[0], self.center0[1], 0.0)     # 판 중심 x, y, 회전[rad] (로봇 기준)
        self.grasp_h = None            # 판 윗면 위 집는 높이 (실물 판: 모든 기물 같은 높이)
        self.grave = d.get("grave")    # 잡힌 기물 놓을 자리 {"x","y","z","step":[dx,dy]} / 없으면 손으로 치움
        self.taught = False
        self.zoff = {}
        self.wrist_offset = 0.0
        if d.get("board_pose"):        # 실물 판: 설정 파일에 넣은 대략 위치 (teach_board.py 로 정확히 잼)
            self.set_board_pose(*d["board_pose"])
        if d.get("grasp_h_m") is not None:
            self.set_grasp_h(d["grasp_h_m"])
        import os
        tp = os.path.join(os.path.dirname(os.path.abspath(path)), "board_pose.json")
        if d.get("board_pose") and os.path.exists(tp):
            self.apply_teach(json.load(open(tp)))

    def set_grasp_h(self, h):
        """모든 기물을 판 윗면 + h 높이에서 집음"""
        self.grasp_h = h
        self.grasp = {k: round(self.top + h, 4) for k in self.h}

    def apply_teach(self, t):
        """teach_board.py 로 잰 값 적용: 판 위치·회전, 판 윗면 높이, 잡힌 기물 자리"""
        self.top = t["top_z"]
        for v in self.sq.values():
            v["z"] = self.top
        self.kscale = 1.0
        raw = {k: v for k, v in (t.get("squares") or {}).items() if k in self.local}
        if len(raw) >= 3:
            # 가르친 칸이 3개 이상이면: 회전+이동+'크기'까지 맞춤 (칸 크기 설정 오차·팔 길이 오차를 같이 흡수)
            names = list(raw)
            src = [self.local[n] for n in names]; dst = [raw[n][:2] for n in names]
            mx = sum(p[0] for p in src) / len(src); my = sum(p[1] for p in src) / len(src)
            nx = sum(p[0] for p in dst) / len(dst); ny = sum(p[1] for p in dst) / len(dst)
            sxx = sxy = ss = 0.0
            for (a, b), (c_, d_) in zip(src, dst):
                a, b, c_, d_ = a - mx, b - my, c_ - nx, d_ - ny
                sxx += a * c_ + b * d_; sxy += a * d_ - b * c_; ss += a * a + b * b
            th = math.atan2(sxy, sxx)
            k = math.hypot(sxx, sxy) / ss
            if 0.9 <= k <= 1.15:
                self.kscale = k
                c, s_ = math.cos(th), math.sin(th)
                bx = nx - k * (mx * c - my * s_); by = ny - k * (mx * s_ + my * c)
                zs = sorted(v[2] for v in raw.values()); top = zs[len(zs) // 2]
                self.top = top
                for v in self.sq.values():
                    v["z"] = self.top
                corr = {}
                for n_ in names:
                    lx, ly = self.local[n_]
                    px = bx + k * (lx * c - ly * s_); py = by + k * (lx * s_ + ly * c)
                    corr[n_] = [raw[n_][0] - px, raw[n_][1] - py, raw[n_][2] - top]
                t = dict(t, bx=bx, by=by, th=th, top_z=top, corr=corr if len(raw) >= 4 else None)
        self.set_board_pose(t["bx"], t["by"], t["th"])
        self.set_grasp_h(self.grasp_h if self.grasp_h is not None else 0.012)
        # 여러 칸을 가르쳤으면: 칸마다 남는 오차(팔 처짐 등)를 가까운 가르친 칸들로 보간해서 보정
        self.zoff = {}
        corr = t.get("corr") or {}
        if corr:
            pts = [(self.local[k], v) for k, v in corr.items() if k in self.local]
            for name, (lx, ly) in self.local.items():
                ws, acc = 0.0, [0.0, 0.0, 0.0]
                for (px, py), v in pts:
                    d2 = (lx - px) ** 2 + (ly - py) ** 2
                    if d2 < 1e-10:
                        ws, acc = 1.0, list(v); break
                    w = 1.0 / d2
                    ws += w
                    acc = [a + w * b for a, b in zip(acc, v)]
                else:
                    acc = [a / ws for a in acc]
                self.sq[name]["x"] = round(self.sq[name]["x"] + acc[0], 5)
                self.sq[name]["y"] = round(self.sq[name]["y"] + acc[1], 5)
                self.zoff[name] = round(acc[2], 5)
        if t.get("grave"):
            self.grave = t["grave"]
        self.wrist_offset = math.radians(t.get("wrist_offset_deg", 0.0))
        self.taught = True

    def robot_to_board(self, x, y):
        """로봇 좌표 -> 판 기준 좌표 (판 중심 원점, +x = 8랭크 쪽, +y = a열 쪽)"""
        bx, by, th = self.pose
        dx, dy = x - bx, y - by
        ks = getattr(self, "kscale", 1.0)
        return (dx * math.cos(th) + dy * math.sin(th)) / ks, (-dx * math.sin(th) + dy * math.cos(th)) / ks

    def set_board_pose(self, bx, by, th):
        """카메라로 잰 실제 판 위치로 64칸 좌표를 다시 계산"""
        c, s_ = math.cos(th), math.sin(th)
        ks = getattr(self, "kscale", 1.0)
        for k, (lx, ly) in self.local.items():
            lx, ly = lx * ks, ly * ks
            self.sq[k]["x"] = round(bx + lx * c - ly * s_, 5)
            self.sq[k]["y"] = round(by + lx * s_ + ly * c, 5)
        self.pose = (bx, by, th)
        self.gap = bx - self.n / 2 * self.s

    def board_to_robot(self, lx, ly):
        bx, by, th = self.pose
        ks = getattr(self, "kscale", 1.0)
        lx, ly = lx * ks, ly * ks
        return bx + lx * math.cos(th) - ly * math.sin(th), by + lx * math.sin(th) + ly * math.cos(th)

    def xy(self, square):
        c = self.sq[chess.square_name(square)]
        return c["x"], c["y"]

    def grasp_z(self, ptype):
        return round(self.grasp[EN[ptype]], 4)                    # 기물 종류별 몸통/목 높이

    def safe_z(self):
        return round(self.top + max(self.h.values()) + 0.05, 4)

    def grave_z(self, ptype):
        """잡힌 기물을 놓을 높이 (실물: 책상 높이 + 집는 높이)"""
        if self.meta.get("board_pose") and self.grave:
            return round(self.grave["z"] + (self.grasp_h if self.grasp_h is not None else 0.012) + 0.005, 4)
        return self.grasp_z(ptype)

    def grave_xy(self, color, index):
        """
        잡힌 기물 보관 자리(index번째). 판 옆, 로봇 가까운 쪽에 2열 x 8칸 (로봇 기준 고정 위치).
          백 기물 -> 판 오른쪽(h파일 쪽, -y) / 흑 기물 -> 판 왼쪽(a파일 쪽, +y)
        판 마커 바깥 열부터, 로봇 옆(x = 판 가까운 변 - 6.5 cm)에서 시작해 판 방향으로 채움.
        """
        if self.meta.get("board_pose"):              # 실물 판: 가르친 자리부터 한 줄로
            g = self.grave
            if not g:
                return None
            x, y = round(g["x"] + index * g["step"][0], 4), round(g["y"] + index * g["step"][1], 4)
            try:
                from omx_ik import ik_down
                ik_down((x, y, g["z"] + 0.06), jaw="radial")       # 그 자리 위로 팔이 가는지
            except Exception:
                return None                                       # 못 가면 사람이 치움
            return x, y
        col, row = divmod(index, 8)
        side = -1 if color == chess.WHITE else 1
        y = side * (self.grave_y0 + col * self.s)
        x = self.meta.get("gap_m", self.gap) - 0.065 + row * self.s
        return round(x, 4), round(y, 4)


def graveyard_count(board, color):
    """지금까지 판 밖으로 나간 color 기물 수 = (시작 수 - 판 위 수) + 승격으로 치운 폰 수"""
    root = board.root()
    start = len(chess.SquareSet(root.occupied_co[color]))
    now = len(chess.SquareSet(board.occupied_co[color]))
    promos, b = 0, root.copy()
    for mv in board.move_stack:
        if mv.promotion and b.turn == color:
            promos += 1
        b.push(mv)
    return start - now + promos


def plan_actions(board, move, layout):
    """
    합법 수 -> 로봇이 실행할 단계 목록. board는 아직 push 하기 전 상태여야 함.
    각 단계: {"do": "move_piece", "piece": "black_pawn", "from": "d5", "to": "graveyard",
              "pick": [x, y, z], "place": [x, y, z], "safe_z": z}
    """
    steps = []
    safe = layout.safe_z()

    zo = getattr(layout, "zoff", {}) or {}

    def add(piece, from_sq_name, from_xy, to_name, to_xy):
        gz = layout.grasp_z(piece.piece_type)
        steps.append({"do": "move_piece", "piece": f"{'white' if piece.color else 'black'}_{EN[piece.piece_type]}",
                      "from": from_sq_name, "to": to_name,
                      "pick": [*from_xy, round(gz + zo.get(from_sq_name, 0.0), 4)],
                      "place": [*to_xy, round(gz + zo.get(to_name, 0.0), 4)],
                      "safe_z": safe})

    mover = board.piece_at(move.from_square)
    # 1) 잡기: 잡힌 기물을 먼저 판 밖으로 (앙파상은 잡힌 폰 위치가 목적지와 다름)
    if board.is_capture(move):
        cap_sq = move.to_square
        if board.is_en_passant(move):
            cap_sq = chess.square(chess.square_file(move.to_square), chess.square_rank(move.from_square))
        cap = board.piece_at(cap_sq)
        gxy = layout.grave_xy(cap.color, graveyard_count(board, cap.color))
        if gxy is None:                         # 놓을 자리를 안 가르쳤으면 사람이 치움
            steps.append({"do": "manual", "square": chess.square_name(cap_sq),
                          "text": f"{chess.square_name(cap_sq)}의 잡힌 {KO[cap.piece_type]}을(를) 손으로 판 밖에 치워 주세요"})
        else:
            add(cap, chess.square_name(cap_sq), layout.xy(cap_sq), "graveyard", gxy)
            steps[-1]["place"][2] = layout.grave_z(cap.piece_type)
    # 2) 본 이동
    add(mover, chess.square_name(move.from_square), layout.xy(move.from_square),
        chess.square_name(move.to_square), layout.xy(move.to_square))
    # 3) 캐슬링: 룩도 이동
    if board.is_castling(move):
        rank = chess.square_rank(move.from_square)
        if chess.square_file(move.to_square) == 6:
            r_from, r_to = chess.square(7, rank), chess.square(5, rank)
        else:
            r_from, r_to = chess.square(0, rank), chess.square(3, rank)
        add(board.piece_at(r_from), chess.square_name(r_from), layout.xy(r_from),
            chess.square_name(r_to), layout.xy(r_to))
    # 4) 프로모션: 폰을 도착칸까지 옮긴 뒤, 폰을 치우고 새 기물로 교체
    #    시뮬레이션: 폰은 보관 자리로 순간이동 + 새 기물 모델 생성 / 실제 로봇: 사람이 교체 (예비 기물 필요)
    if move.promotion:
        color = 'white' if mover.color else 'black'
        steps.append({"do": "promote", "square": chess.square_name(move.to_square),
                      "new_piece": f"{color}_{EN[move.promotion]}",
                      "pawn_to": [*(layout.grave_xy(mover.color, graveyard_count(board, mover.color)) or (0.0, 0.0)), layout.top],
                      "place": [*layout.xy(move.to_square), layout.top],
                      "text": f"{chess.square_name(move.to_square)}의 폰을 {KO[move.promotion]}(으)로 교체"})
    return steps


def handle_command(board, cmd, layout):
    """한 번의 명령 처리: 규칙 판정 -> 동작 계획. 로봇 실행이 성공하면 호출 측에서 board.push(move)"""
    r = resolve_move(board, cmd)
    if r["status"] != "ok":
        return r
    r["steps"] = plan_actions(board, r["move"], layout)
    return r
