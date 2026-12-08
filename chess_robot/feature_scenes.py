"""Repeatable compact-board scenes for physical feature trials."""


PIECE_TRIALS = {
    'rook': ('R', 'd4d5'),
    'knight': ('N', 'd4e6'),
    'bishop': ('B', 'd4e5'),
    'queen': ('Q', 'd4d5'),
    'king': ('K', 'd4d5'),
}
PROMOTIONS = {'queen': 'q', 'rook': 'r', 'bishop': 'b', 'knight': 'n'}
FEATURES = (*PIECE_TRIALS, 'castle', 'en-passant', *(f'promote-{kind}' for kind in PROMOTIONS))
RESERVE_XY = (.155, .165)


def feature_trial(feature):
    if feature in PIECE_TRIALS:
        symbol, uci = PIECE_TRIALS[feature]
        home = '8' if symbol == 'K' else 'K7'
        return f'8/1p5k/8/8/3{symbol}4/8/8/{home} w - - 0 1', uci
    if feature == 'castle':
        return '7k/8/8/8/8/8/8/R3K3 w Q - 0 1', 'e1c1'
    if feature == 'en-passant':
        return '7k/8/8/3pP3/8/8/8/K7 w - d6 0 2', 'e5d6'
    kind = feature.removeprefix('promote-')
    return '7k/4P3/8/8/8/8/8/K7 w - - 0 1', 'e7e8' + PROMOTIONS[kind]


def reserve_entity(feature):
    return f'white_{feature.removeprefix("promote-")}_reserve'


def physical_transfers(feature, plan):
    transfers = list(plan['transfers'])
    if 'promotion' in plan:
        pawn = transfers.pop()
        transfers.extend([
            {**pawn, 'to': 'capture_bin'},
            {'entity': reserve_entity(feature), 'from': 'reserve', 'to': pawn['to']},
        ])
    return transfers


def feature_entities(feature):
    import chess
    from .core import Session
    fen, uci = feature_trial(feature)
    session = Session(fen)
    active = {action['entity'] for action in physical_transfers(feature, session.plan(uci))}
    return {name: (chess.square_name(square), name in active)
            for square, name in session.entities.items()} | (
                {reserve_entity(feature): ('reserve', True)} if feature.startswith('promote-') else {}
            )


def execute_feature(feature, plan, root):
    """Run the same physical pick/carry/place stages for each planned transfer."""
    import fcntl
    import subprocess
    import sys
    import chess
    from .camera_vision import compact_board_scores
    from .core import CommandError, Session
    from .demo_reach import check_demo_transfers, lift_height

    fen, uci = feature_trial(feature)
    if plan != Session(fen).plan(uci):
        raise CommandError(f'이 시험 장면에서 지원하는 수는 {uci}입니다.')
    transfers = physical_transfers(feature, plan)
    affected = {action[key] for action in transfers for key in ('from', 'to')}
    affected.difference_update({'reserve', 'capture_bin'})

    def verify_view(board, scores):
        for square in sorted(affected):
            piece = board.piece_at(chess.parse_square(square))
            score = scores[square]
            if piece is None:
                good = max(score.values()) <= .18
            else:
                color = 'white_fraction' if piece.color else 'black_fraction'
                other_color = 'black_fraction' if piece.color else 'white_fraction'
                good = score[color] > .18 and score[color] > score[other_color]
            if not good:
                raise RuntimeError(f'카메라에서 {square}의 예상 점유 상태를 확인하지 못했습니다.')

    def run(module, *args):
        result = subprocess.run([sys.executable, '-m', f'chess_robot.{module}', *args], cwd=root)
        if result.returncode:
            raise RuntimeError(f'{module} 단계 실패 (종료 코드 {result.returncode}). 시험 장면을 초기화하세요.')

    lock = root / 'runs/move_e2_e4.lock'
    lock.parent.mkdir(parents=True, exist_ok=True)
    with lock.open('a') as handle:
        try:
            fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise CommandError('이미 다른 로봇팔 이동을 실행 중입니다.') from None
        check_demo_transfers(transfers, root / 'runs/original_limited_robot.urdf')
        common = ('--full-board-test', '--quick-checks')
        run('arm_approach', '--full-board-test', '--camera-park',
            '--urdf', 'runs/original_limited_robot.urdf', '--execute')
        verify_view(chess.Board(plan['before_fen']), compact_board_scores())
        for index, action in enumerate(transfers, start=1):
            entity, source, destination = (action[k] for k in ('entity', 'from', 'to'))
            print(f'{index}/{len(transfers)} {entity} {source} → {destination}', flush=True)
            kind = entity.split('_')[1]
            run('grasp_probe', *common, '--source', source, '--entity', entity, '--execute',
                '--contact-diagnostics', '--approach-min-seconds', '1.5',
                '--lift-min-seconds', '2', '--stop-height', str(lift_height(kind)))
            transport_speed = '4' if kind != 'pawn' or feature.startswith('promote-') else '6'
            run('carry_current', *common, '--entity', entity, '--from-square', source,
                '--to-square', destination, '--segments', '1', '--speed-mm-s', transport_speed)
            camera_clear = ('--camera-clear',) if index == len(transfers) else ()
            run('place_current', *common, *camera_clear, '--entity', entity, '--to-square', destination)
        verify_view(chess.Board(plan['after_fen']), compact_board_scores())
