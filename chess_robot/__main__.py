import argparse
import json
from pathlib import Path
import chess
from .core import Session, CommandError
from .feature_scenes import FEATURES, feature_trial
from .backends import MemoryBackend, GazeboPoseBackend, GazeboArmBackend, TWO_PAWN_FEN, PAWN_CAPTURE_FEN

def main():
    parser=argparse.ArgumentParser(description='개인 체스 로봇 개발 버전')
    parser.add_argument('--backend',choices=['memory','gazebo-pose','gazebo-arm'],default='memory')
    parser.add_argument('--command',action='append',help='여러 번 지정하면 순서대로 실행')
    parser.add_argument('--fen', help='메모리 모드의 시작 배치')
    parser.add_argument('--log',default='runs/session.jsonl')
    parser.add_argument('--reference-images',action='store_true',help='합성 이미지 비전 회귀 검증 (실카메라 아님)')
    parser.add_argument('--camera-verify', action='store_true', help='물리 팔 이동 전후 가상 카메라로 폰 위치 확인')
    parser.add_argument('--two-pawn-test', action='store_true', help='백 e2e3, 흑 d4d3, 백 e3e4 연속 시험')
    parser.add_argument('--full-board-test', action='store_true', help='M-210 전체 배치 e2e4 물리·카메라 시험')
    parser.add_argument('--pawn-capture-test', action='store_true', help='전체 배치에서 e4 백 폰이 d5 흑 폰 포획')
    parser.add_argument('--feature-test', choices=FEATURES, help='M-210 물리 기능별 시험 장면')
    args=parser.parse_args()
    if args.feature_test and args.pawn_capture_test:
        parser.error('기능 시험과 폰 포획 시험은 각각 실행하세요.')
    args.full_board_test = args.full_board_test or args.pawn_capture_test or bool(args.feature_test)
    if args.full_board_test and (args.backend!='gazebo-arm' or args.two_pawn_test):
        parser.error('--full-board-test는 gazebo-arm 전용이며 --two-pawn-test와 함께 쓸 수 없습니다.')
    if args.two_pawn_test and args.backend!='gazebo-arm':
        parser.error('--two-pawn-test는 gazebo-arm 물리 검증 전용입니다.')
    if args.camera_verify and args.backend!='gazebo-arm':
        parser.error('--camera-verify는 gazebo-arm 전용입니다.')
    if args.backend!='memory' and args.reference_images:
        parser.error('Gazebo 실장면 검증에 합성 이미지를 사용할 수 없습니다.')
    if args.fen is not None and args.backend != 'memory':
        parser.error('--fen은 메모리 모드에서만 사용할 수 있습니다.')
    try:
        fen = PAWN_CAPTURE_FEN if args.pawn_capture_test else TWO_PAWN_FEN if args.two_pawn_test else args.fen
        if args.feature_test:
            fen, _ = feature_trial(args.feature_test)
        s = Session(fen if fen is not None else chess.STARTING_FEN)
    except ValueError as error:
        parser.error(str(error))
    backends = {'memory': MemoryBackend, 'gazebo-pose': GazeboPoseBackend, 'gazebo-arm': GazeboArmBackend}
    backend = (GazeboArmBackend(s.board, camera_verify=args.camera_verify, two_pawn_test=args.two_pawn_test,
                                full_board_test=args.full_board_test, pawn_capture_test=args.pawn_capture_test, feature=args.feature_test)
               if args.camera_verify or args.two_pawn_test or args.full_board_test
               else backends[args.backend](s.board))
    log=Path(args.log); log.parent.mkdir(parents=True,exist_ok=True)
    print('실행 모드:',backend.label,flush=True)
    if args.backend=='gazebo-pose':
        print('새 초기 배치 Gazebo 장면에서 시작하세요. 포즈 변경만 수행하며, 이동 후 수동 확인 전에는 다음 명령을 실행하지 않습니다.')
    outcome = s.board.outcome()

    def report_outcome(outcome):
        labels = {
            chess.Termination.CHECKMATE: '체크메이트',
            chess.Termination.STALEMATE: '스테일메이트',
            chess.Termination.INSUFFICIENT_MATERIAL: '메이트에 필요한 기물 부족',
            chess.Termination.SEVENTYFIVE_MOVES: '75수 규칙',
            chess.Termination.FIVEFOLD_REPETITION: '동일 배치 5회 반복',
            chess.Termination.FIFTY_MOVES: '50수 규칙 무승부 선언',
            chess.Termination.THREEFOLD_REPETITION: '동일 배치 3회 반복 무승부 선언',
        }
        result = '무승부' if outcome.winner is None else '백 승리' if outcome.winner else '흑 승리'
        print(f'게임 종료 / {labels[outcome.termination]} / {result}', flush=True)

    if outcome:
        report_outcome(outcome)
        return 1 if args.command else 0

    def run(text):
        nonlocal outcome
        record={'command':text,'backend':backend.label}
        try:
            if text.strip() == '무승부 선언':
                if not (s.board.is_fifty_moves() or s.board.is_repetition(3)):
                    raise CommandError('현재 배치에서는 3회 반복이나 50수 규칙으로 무승부를 선언할 수 없습니다.')
                outcome = s.board.outcome(claim_draw=True)
                record['status'] = 'committed'
                record['outcome'] = outcome.result()
                report_outcome(outcome)
                record['fen'] = s.board.fen()
                with log.open('a', encoding='utf-8') as f:
                    f.write(json.dumps(record, ensure_ascii=False) + '\n')
                return record['status']
            plan=s.plan(text)
            record['plan']=plan
            backend.execute(plan)
            verified=backend.verify(plan)
            if args.backend=='gazebo-arm' and verified:
                record['verification']=('gazebo-placement-and-camera' if args.camera_verify or args.full_board_test
                                        else 'gazebo-placement-after-retreat')
            if args.reference_images:
                import cv2
                from .vision import render_reference,detect_occupancy,expected_occupancy
                b=chess.Board(plan['after_fen'])
                image=render_reference(backend.board)
                cv2.imwrite(str(log.parent/f'after_{s.ply+1}.png'),image)
                verified=verified and detect_occupancy(image)==expected_occupancy(b)
                record['verification']='synthetic-image-regression'
            if args.backend=='gazebo-pose':
                verified=input('장면에서 이동·잡힌 말 위치를 확인했나요? 맞으면 yes: ').strip()=='yes'
                record['verification']='human-confirmed' if verified else 'unconfirmed'
            if not verified:
                s.blocked=True
                record['status']='blocked'
                print('미확인: 논리 보드를 갱신하지 않고 정지합니다. 장면 재설정 필요.')
            else:
                s.commit(plan)
                record['status']='committed'
                outcome = s.board.outcome()
                if outcome:
                    record['outcome'] = outcome.result()
                    print(plan['uci'], '완료')
                    report_outcome(outcome)
                else:
                    print(plan['uci'], '완료 / 다음 차례:', '백' if s.board.turn else '흑')
        except CommandError as e:
            record.update(status='rejected',reason=str(e)); print('거절:',e)
        except (Exception, KeyboardInterrupt) as e:
            s.blocked=True
            reason = '사용자 중단' if isinstance(e, KeyboardInterrupt) else str(e)
            record.update(status='blocked',reason=reason); print('실행 중단:',reason)
        record['fen']=s.board.fen()
        with log.open('a',encoding='utf-8') as f: f.write(json.dumps(record,ensure_ascii=False)+'\n')
        return record['status']
    if args.command:
        statuses=[]
        for command in args.command:
            statuses.append(run(command))
            if s.blocked or outcome: break
        return 0 if all(v=='committed' for v in statuses) else 1
    while not s.blocked and not outcome:
        try: command=input('이동 명령 (quit 종료): ')
        except (EOFError,KeyboardInterrupt): break
        if command.strip().lower()=='quit': break
        run(command)
    return 1 if s.blocked else 0

if __name__=='__main__':
    raise SystemExit(main())
