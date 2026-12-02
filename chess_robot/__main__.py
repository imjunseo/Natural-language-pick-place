import argparse
import json
from pathlib import Path
import chess
from .core import Session, CommandError
from .backends import MemoryBackend, GazeboPoseBackend, GazeboArmBackend, TWO_PAWN_FEN, PAWN_CAPTURE_FEN

def main():
    parser=argparse.ArgumentParser(description='개인 체스 로봇 개발 버전')
    parser.add_argument('--backend',choices=['memory','gazebo-pose','gazebo-arm'],default='memory')
    parser.add_argument('--command',action='append',help='여러 번 지정하면 순서대로 실행')
    parser.add_argument('--log',default='runs/session.jsonl')
    parser.add_argument('--reference-images',action='store_true',help='합성 이미지 비전 회귀 검증 (실카메라 아님)')
    parser.add_argument('--camera-verify', action='store_true', help='물리 팔 이동 전후 가상 카메라로 폰 위치 확인')
    parser.add_argument('--two-pawn-test', action='store_true', help='백 e2e3, 흑 d4d3, 백 e3e4 연속 시험')
    parser.add_argument('--full-board-test', action='store_true', help='20cm 전체 배치 e2e4 물리·카메라 시험')
    parser.add_argument('--pawn-capture-test', action='store_true', help='전체 배치에서 e4 백 폰이 d5 흑 폰 포획')
    args=parser.parse_args()
    args.full_board_test = args.full_board_test or args.pawn_capture_test
    if args.full_board_test and (args.backend!='gazebo-arm' or args.two_pawn_test):
        parser.error('--full-board-test는 gazebo-arm 전용이며 --two-pawn-test와 함께 쓸 수 없습니다.')
    if args.two_pawn_test and args.backend!='gazebo-arm':
        parser.error('--two-pawn-test는 gazebo-arm 물리 검증 전용입니다.')
    if args.camera_verify and args.backend!='gazebo-arm':
        parser.error('--camera-verify는 gazebo-arm 전용입니다.')
    if args.backend!='memory' and args.reference_images:
        parser.error('Gazebo 실장면 검증에 합성 이미지를 사용할 수 없습니다.')
    s=Session(PAWN_CAPTURE_FEN) if args.pawn_capture_test else Session(TWO_PAWN_FEN) if args.two_pawn_test else Session()
    backends = {'memory': MemoryBackend, 'gazebo-pose': GazeboPoseBackend, 'gazebo-arm': GazeboArmBackend}
    backend = (GazeboArmBackend(s.board, camera_verify=args.camera_verify, two_pawn_test=args.two_pawn_test,
                                full_board_test=args.full_board_test, pawn_capture_test=args.pawn_capture_test)
               if args.camera_verify or args.two_pawn_test or args.full_board_test
               else backends[args.backend](s.board))
    log=Path(args.log); log.parent.mkdir(parents=True,exist_ok=True)
    print('실행 모드:',backend.label,flush=True)
    if args.backend=='gazebo-pose':
        print('새 초기 배치 Gazebo 장면에서 시작하세요. 포즈 변경만 수행하며, 이동 후 수동 확인 전에는 다음 명령을 실행하지 않습니다.')
    def run(text):
        record={'command':text,'backend':backend.label}
        try:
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
            if s.blocked: break
        return 0 if all(v=='committed' for v in statuses) else 1
    while not s.blocked:
        try: command=input('이동 명령 (quit 종료): ')
        except (EOFError,KeyboardInterrupt): break
        if command.strip().lower()=='quit': break
        run(command)
    return 1 if s.blocked else 0

if __name__=='__main__':
    raise SystemExit(main())
