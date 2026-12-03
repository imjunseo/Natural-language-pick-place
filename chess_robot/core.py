"""Deterministic command parsing and transactional chess planning."""
import re
import chess

class CommandError(ValueError):
    pass

PIECES = {'폰': chess.PAWN, '나이트': chess.KNIGHT, '비숍': chess.BISHOP,
          '룩': chess.ROOK, '퀸': chess.QUEEN, '킹': chess.KING}
PROMOTION_NAMES = {name: kind for name, kind in PIECES.items()
                   if kind in (chess.QUEEN, chess.ROOK, chess.BISHOP, chess.KNIGHT)}

SAN_PATTERN = re.compile(
    r'(?:O-O(?:-O)?|0-0(?:-0)?|[KQRBN](?:[a-h][1-8]?|[1-8])?x?[a-h][1-8]'
    r'|(?:[a-h]x)?[a-h][1-8](?:=[QRBN])?)[+#]?'
)
PROMOTION_REQUIRED = '승격할 기물을 지정하세요. 예: e8=Q 또는 폰을 e8에서 퀸으로 승격해'


def illegal_move_error(board):
    if board.is_checkmate():
        return CommandError('체크메이트입니다. 체크를 벗어날 수 있는 수가 없습니다.')
    if board.is_check():
        return CommandError('현재 체크 상황입니다. 체크를 벗어나는 수를 다시 입력하세요.')
    return CommandError('현재 차례·배치에서 불가능한 수입니다.')


def ambiguous_source_error(moves):
    sources = sorted({chess.square_name(move.from_square) for move in moves})
    return CommandError('출발할 수 있는 기물이 여러 개입니다. 출발 칸을 지정하세요. (' + ', '.join(sources) + ')')


def parse_command(text, board):
    raw = text.strip()
    text = raw.lower()
    if any(word in text for word in ('하지', '말고', '말아', '취소', '아니', '또는', '혹은', '말라')):
        raise CommandError('부정·선택 표현이 포함되었습니다. 실행할 한 수를 명확히 지정하세요.')
    if re.fullmatch(r'[a-h][1-8][a-h][1-8][qrbn]?', text):
        move = chess.Move.from_uci(text)
        if not move.promotion and any(
            chess.Move(move.from_square, move.to_square, promotion=kind) in board.legal_moves
            for kind in PROMOTION_NAMES.values()
        ):
            raise CommandError(PROMOTION_REQUIRED)
        if move not in board.legal_moves:
            raise illegal_move_error(board)
        return move
    if SAN_PATTERN.fullmatch(raw):
        try:
            return board.parse_san(raw)
        except chess.AmbiguousMoveError:
            destination = chess.parse_square(raw.rstrip('+#')[-2:])
            kind = chess.PIECE_SYMBOLS.index(raw[0].lower())
            moves = (move for move in board.legal_moves if move.to_square == destination
                     and board.piece_type_at(move.from_square) == kind)
            raise ambiguous_source_error(moves) from None
        except (chess.IllegalMoveError, chess.InvalidMoveError):
            if re.fullmatch(r'(?:[a-h]x)?[a-h][18][+#]?', raw):
                for kind in 'QRBN':
                    suffix = raw.rstrip('+#') + '=' + kind
                    try:
                        board.parse_san(suffix)
                    except (chess.IllegalMoveError, chess.InvalidMoveError):
                        continue
                    raise CommandError(PROMOTION_REQUIRED) from None
            raise illegal_move_error(board) from None

    squares = re.findall(r'(?<![a-z0-9])([a-h][1-8])(?![a-z0-9])', text)
    if not 1 <= len(squares) <= 2:
        raise CommandError('도착 칸 하나를 지정하세요. 예: 나이트를 f3으로 옮겨')
    promotion = re.search(r'(퀸|룩|비숍|나이트)(?:으로|로)\s*(?:승격|바꿔|교체)', text)
    source_text = text if promotion is None else text[:promotion.start()] + text[promotion.end():]
    kinds = {kind for name, kind in PIECES.items() if name in source_text}
    if len(kinds) > 1:
        raise CommandError('움직일 기물 종류를 하나만 지정하세요.')
    if ('백' in text and not board.turn) or ('흑' in text and board.turn):
        raise CommandError('말 색상이 현재 차례와 일치하지 않습니다.')

    source = chess.parse_square(squares[0]) if len(squares) == 2 else None
    destination = chess.parse_square(squares[-1])
    if source is not None and kinds and board.piece_type_at(source) not in kinds:
        raise CommandError('말 이름이 출발 칸의 말과 일치하지 않습니다.')
    captures_only = any(word in text for word in ('잡', '먹', '포획'))
    candidates = [
        move for move in board.legal_moves if move.to_square == destination
        and (source is None or move.from_square == source)
        and (not kinds or board.piece_type_at(move.from_square) in kinds)
        and (not captures_only or board.is_capture(move))
    ]
    if promotion:
        candidates = [move for move in candidates if move.promotion == PROMOTION_NAMES[promotion[1]]]
    elif any(move.promotion for move in candidates):
        if len({move.from_square for move in candidates}) == 1:
            raise CommandError(PROMOTION_REQUIRED)
    if not candidates:
        raise illegal_move_error(board)
    if len(candidates) > 1:
        raise ambiguous_source_error(candidates)
    return candidates[0]

class Session:
    def __init__(self, fen=chess.STARTING_FEN):
        self.board = chess.Board(fen)
        if not self.board.is_valid():
            raise CommandError('유효하지 않은 보드입니다.')
        self.entities = {sq: f'{"white" if p.color else "black"}_{chess.piece_name(p.piece_type)}_{chess.square_name(sq)}'
                         for sq, p in self.board.piece_map().items()}
        self.blocked = False
        self.ply = 0

    def plan(self, text):
        if self.blocked:
            raise CommandError('실행 결과 불명 또는 검증 실패 상태입니다. 장면을 재설정하고 다시 시작하세요.')
        move = parse_command(text, self.board)
        transfers = []
        capture_sq = move.to_square
        if self.board.is_en_passant(move):
            capture_sq += -8 if self.board.turn else 8
        if self.board.is_capture(move):
            transfers.append({'entity': self.entities[capture_sq], 'from': chess.square_name(capture_sq),
                              'to': 'capture_bin'})
        transfers.append({'entity': self.entities[move.from_square], 'from': chess.square_name(move.from_square),
                          'to': chess.square_name(move.to_square)})
        if self.board.is_castling(move):
            rank = chess.square_rank(move.from_square)
            kingside = move.to_square > move.from_square
            src = chess.square(7 if kingside else 0, rank)
            dst = chess.square(5 if kingside else 3, rank)
            transfers.append({'entity': self.entities[src], 'from': chess.square_name(src), 'to': chess.square_name(dst)})
        after = self.board.copy()
        after.push(move)
        plan = {'uci': move.uci(), 'before_fen': self.board.fen(), 'after_fen': after.fen(), 'transfers': transfers}
        if move.promotion:
            square = chess.square_name(move.to_square)
            kind = chess.piece_name(move.promotion)
            color = 'white' if self.board.turn else 'black'
            plan['promotion'] = {'square': square, 'piece': kind,
                                 'replacement_entity': f'{color}_{kind}_{square}_promotion_{self.ply + 1}'}
        return plan

    def commit(self, plan):
        if self.blocked or plan['before_fen'] != self.board.fen():
            raise CommandError('상태가 바뀐 이동 계획입니다.')
        mapping = dict(self.entities)
        for action in plan['transfers']:
            src = chess.parse_square(action['from'])
            entity = mapping.pop(src)
            if action['to'] != 'capture_bin':
                mapping[chess.parse_square(action['to'])] = entity
        if 'promotion' in plan:
            replacement = plan['promotion']
            mapping[chess.parse_square(replacement['square'])] = replacement['replacement_entity']
        self.board.push_uci(plan['uci'])
        self.entities = mapping
        self.ply += 1
