"""Gazebo pose integration gated by observed camera occupancy; no arm control."""
import argparse
import json
from pathlib import Path
import chess
import cv2
from .core import Session, CommandError
from .backends import GazeboPoseBackend
from .camera_vision import analyze, capture_ros, SAMPLE_CORNERS
from .vision import expected_occupancy

class VerificationError(RuntimeError):
    pass

def differences(observed, board):
    expected=expected_occupancy(board)
    return [sq for sq in expected if observed.get(sq)!=expected[sq]]

def execute_verified(session, backend, command, observe, attempts=6):
    """observe() must return a fresh full 64-square camera observation."""
    plan=session.plan(command) # Illegal requests never invoke camera or motion.
    try:
        mismatch=differences(observe(),session.board)
        if mismatch:
            raise VerificationError('이동 전 실제 배치 불일치: '+','.join(mismatch))
        backend.execute(plan)
        expected=chess.Board(plan['after_fen'])
        consecutive=0
        for _ in range(attempts):
            mismatch=differences(observe(),expected)
            consecutive=0 if mismatch else consecutive+1
            if consecutive>=3:
                session.commit(plan)
                return plan
        raise VerificationError('이동 후 3회 연속 검증 실패. 마지막 불일치: '+','.join(mismatch))
    except BaseException:
        session.blocked=True # Including interruption after physical scene may have changed.
        raise

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--topic',default='/chess/camera')
    p.add_argument('--corners',help='a8,h8,h1,a1 픽셀 좌표 JSON')
    p.add_argument('--out',default='runs/camera_play')
    args=p.parse_args()
    corners=json.loads(Path(args.corners).read_text()) if args.corners else SAMPLE_CORNERS
    out=Path(args.out);out.mkdir(parents=True,exist_ok=True)
    s=Session();backend=GazeboPoseBackend(s.board);frame_id=0
    def observe():
        nonlocal frame_id
        image=capture_ros(args.topic,3.0)
        if not args.corners and image.shape[:2]!=(640,640):
            raise VerificationError('기본 보정은 640x640 전용입니다.')
        state,scores,grid=analyze(image,corners)
        frame_id+=1
        prefix=out/f'frame_{frame_id:04d}'
        if not cv2.imwrite(str(prefix)+'_raw.png',image) or not cv2.imwrite(str(prefix)+'_grid.png',grid):
            raise OSError('검증 이미지 저장 실패')
        Path(str(prefix)+'.json').write_text(json.dumps({'squares':state,'scores':scores},indent=2),encoding='utf-8')
        return state
    print('Gazebo 포즈 이동 + 실제 카메라 점유 검증 (로봇팔 파지 아님)')
    print('초기 배치 장면에서 시작하세요. e2e4 입력 / quit 종료. 불일치 시 자동 정지합니다.')
    while not s.blocked:
        try: command=input('이동 명령: ').strip()
        except (EOFError,KeyboardInterrupt): break
        if command.lower()=='quit': break
        record={'command':command,'before_fen':s.board.fen(),'backend':backend.label,'first_frame':frame_id+1}
        try:
            record['plan']=execute_verified(s,backend,command,observe)
            record['status']='committed'
            print('카메라 검증 완료:',record['plan']['uci'],'/ 다음 차례:','백' if s.board.turn else '흑')
        except CommandError as e:
            record.update(status='rejected',reason=str(e));print('명령 거절:',e)
        except (Exception,KeyboardInterrupt) as e:
            s.blocked=True
            record.update(status='blocked',reason=str(e));print('정지:',e)
            print('논리 보드 미갱신. 장면과 프로그램을 초기화한 후 다시 시작하세요.')
        record.update(after_fen=s.board.fen(),last_frame=frame_id)
        with (out/'session.jsonl').open('a',encoding='utf-8') as f:
            f.write(json.dumps(record,ensure_ascii=False)+'\n')
    return 1 if s.blocked else 0

if __name__=='__main__': raise SystemExit(main())
