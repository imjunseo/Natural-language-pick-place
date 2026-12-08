"""Calibrated occupancy baseline for our Gazebo cylinders, not general chess vision."""
import argparse
import json
import time
from pathlib import Path
import cv2
import numpy as np

# Measured from the user's 640x640 overhead frame. Must recalibrate if camera moves.
SAMPLE_CORNERS = [[125,125],[515,125],[515,515],[125,515]] # a8,h8,h1,a1

def analyze(image, corners):
    if image is None:
        raise ValueError('이미지를 읽지 못했습니다.')
    pts=np.asarray(corners,dtype=np.float32)
    if pts.shape != (4,2) or not np.isfinite(pts).all():
        raise ValueError('모서리 4개가 필요합니다: a8,h8,h1,a1')
    h,w=image.shape[:2]
    if (pts[:,0]<0).any() or (pts[:,0]>=w).any() or (pts[:,1]<0).any() or (pts[:,1]>=h).any():
        raise ValueError('모서리가 이미지 범위를 벗어났습니다.')
    if not cv2.isContourConvex(pts.astype(np.int32)) or abs(cv2.contourArea(pts))<100:
        raise ValueError('모서리는 교차하지 않는 사각형이어야 합니다.')
    target=np.float32([[0,0],[639,0],[639,639],[0,639]])
    board=cv2.warpPerspective(image,cv2.getPerspectiveTransform(pts,target),(640,640))
    hsv=cv2.cvtColor(board,cv2.COLOR_BGR2HSV)
    states={}; scores={}; annotated=board.copy()
    for row in range(8):
        for col in range(8):
            square=f'{chr(97+col)}{8-row}'
            x,y=col*80,row*80
            patch=hsv[y+16:y+64,x+16:x+64]
            neutral=patch[:,:,1]<22
            white=float(np.mean(neutral & (patch[:,:,2]>160)))
            black=float(np.mean(neutral & (patch[:,:,2]<130)))
            if white>0.18 and black>0.18 and abs(white-black)<0.15:
                state='unknown'
            elif white>0.18 and white>black:
                state='white'
            elif black>0.18:
                state='black'
            else:
                state='empty'
            states[square]=state
            scores[square]={'white_fraction':round(white,3),'black_fraction':round(black,3)}
            color={'white':(30,210,30),'black':(30,30,230),'empty':(180,130,40),'unknown':(0,200,255)}[state]
            cv2.rectangle(annotated,(x,y),(x+79,y+79),color,1)
            cv2.putText(annotated,square+':'+state[0],(x+3,y+75),cv2.FONT_HERSHEY_SIMPLEX,0.40,color,1,cv2.LINE_AA)
    return states,scores,annotated

def capture_ros(topic, timeout):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    frame=[]; errors=[]
    def receive(msg):
        try:
            channels={'rgb8':3,'bgr8':3,'rgba8':4,'bgra8':4}.get(msg.encoding.lower())
            if channels is None:
                raise ValueError('미지원 이미지 encoding: '+msg.encoding)
            raw=np.frombuffer(bytes(msg.data),dtype=np.uint8).reshape(msg.height,msg.step)
            packed=raw[:,:msg.width*channels].reshape(msg.height,msg.width,channels)
            code={'rgb8':cv2.COLOR_RGB2BGR,'rgba8':cv2.COLOR_RGBA2BGR,'bgra8':cv2.COLOR_BGRA2BGR}
            img=cv2.cvtColor(packed,code[msg.encoding.lower()]) if msg.encoding.lower() in code else packed.copy()
            frame.append(img)
        except Exception as e:
            errors.append(str(e))
    rclpy.init(); node=rclpy.create_node('chess_camera_snapshot')
    sub=node.create_subscription(Image,topic,receive,qos_profile_sensor_data)
    try:
        deadline=time.monotonic()+timeout
        while not frame and not errors and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=0.2)
        if errors: raise ValueError(errors[0])
        if not frame: raise TimeoutError('영상 수신 시간 초과. Gazebo 재생과 ros_gz_bridge를 확인하세요.')
        return frame[0]
    finally:
        node.destroy_subscription(sub); node.destroy_node(); rclpy.shutdown()

def compact_board_scores(topic='/chess/camera'):
    frame = capture_ros(topic, 20.)
    if frame.shape[:2] != (640, 640):
        raise ValueError('M-210 전체 배치의 카메라 검증에는 640x640 영상이 필요합니다.')
    _, scores, _ = analyze(frame, SAMPLE_CORNERS)
    return scores


def verify_compact_move_camera(before, source, destination, after=None):
    """Compare occupancy signals from the same parked camera view."""
    if before[source]['white_fraction'] <= .18 or before[destination]['white_fraction'] > .18:
        raise RuntimeError(f'카메라에서 {source} 출발 폰과 빈 {destination}을 확인하지 못했습니다.')
    if after is None:
        return
    if (after[source]['white_fraction'] > .18 or after[destination]['white_fraction'] <= .18
            or before[source]['white_fraction'] - after[source]['white_fraction'] < .12
            or after[destination]['white_fraction'] - before[destination]['white_fraction'] < .12):
        raise RuntimeError(f'카메라에서 {source} → {destination} 이동을 확인하지 못했습니다.')
    changed = [square for square, scores in before.items() if square not in (source, destination)
               and any(abs(value - after[square][kind]) >= .12 for kind, value in scores.items())]
    if changed:
        raise RuntimeError('카메라에서 주변 칸의 변화가 감지됐습니다: ' + ', '.join(changed))


def verify_test_pawn_camera(square, *, topic='/chess/camera'):
    """Check the white pawn and return the measured square scores."""
    image = capture_ros(topic, 8.)
    if image.shape[:2] != (640, 640):
        raise ValueError('물리 시험 카메라 보정은 640x640 영상이 필요합니다.')
    # In the isolated scene, the arm and its shadow add dark pixels around the pawn.
    _, scores, _ = analyze(image, SAMPLE_CORNERS)
    white = {cell for cell, score in scores.items() if score['white_fraction'] > .18}
    if white != {square}:
        observed = ', '.join(sorted(white)) or '없음'
        raise RuntimeError(f'카메라에서 {square}의 흰 폰을 확인하지 못했습니다. 감지한 흰 칸: {observed}')
    return scores


def verify_dark_pawn_transfer(before, after, source, destination):
    """Compare images captured with the arm parked at the same pose."""
    source_before = before[source]['black_fraction']
    destination_after = after[destination]['black_fraction']
    source_drop = source_before - after[source]['black_fraction']
    destination_rise = destination_after - before[destination]['black_fraction']
    if (source_before <= .18 or destination_after <= .18
            or source_drop < .12 or destination_rise < .12):
        raise RuntimeError(f'카메라에서 흑 폰 이동 {source} → {destination}을 확인하지 못했습니다. '
                           f'출발 칸 감소 {source_drop:.0%}, 도착 칸 증가 {destination_rise:.0%}.')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    source=p.add_mutually_exclusive_group(required=True)
    source.add_argument('--image',help='저장된 원본 카메라 PNG')
    source.add_argument('--ros',action='store_true',help='실행 중인 ROS 브리지에서 새 프레임 한 장 수신')
    p.add_argument('--topic',default='/chess/camera')
    p.add_argument('--timeout',type=float,default=15)
    p.add_argument('--corners',help='a8,h8,h1,a1 픽셀 모서리 JSON 파일. 생략 시 제공된 640x640 장면 보정값')
    p.add_argument('--out',default='runs/camera_vision')
    p.add_argument('--expect-initial',action='store_true',help='초기 점유 배치와 비교 (말 종류는 평가하지 않음)')
    args=p.parse_args()
    try:
        image=capture_ros(args.topic,args.timeout) if args.ros else cv2.imread(args.image)
        if image is None: raise ValueError('원본 이미지 경로를 확인하세요.')
        if args.corners:
            corners=json.loads(Path(args.corners).read_text())
        else:
            if image.shape[:2]!=(640,640): raise ValueError('기본 보정은 640x640 전용입니다. --corners로 보정값을 지정하세요.')
            corners=SAMPLE_CORNERS
        states,scores,annotated=analyze(image,corners)
        counts={k:list(states.values()).count(k) for k in ['white','black','empty','unknown']}
        result={'method':'gazebo-neutral-cylinder-color-baseline','source':'ros-snapshot' if args.ros else 'image',
                'corners_a8_h8_h1_a1':corners,'counts':counts,'squares':states,'scores':scores}
        if args.expect_initial:
            expected={f'{f}{rank}':'white' if rank<=2 else 'black' if rank>=7 else 'empty'
                      for f in 'abcdefgh' for rank in range(1,9)}
            result['initial_mismatches']=[s for s in states if states[s]!=expected[s]]
        out=Path(args.out); out.parent.mkdir(parents=True,exist_ok=True)
        for path,img in [(str(out)+'_raw.png',image),(str(out)+'_grid.png',annotated)]:
            if not cv2.imwrite(path,img): raise OSError('이미지 저장 실패: '+path)
        Path(str(out)+'.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
        print(json.dumps(counts,ensure_ascii=False))
        if args.expect_initial: print('초기 배치 불일치:',result['initial_mismatches'])
        print('격자 이미지:',str(out)+'_grid.png')
        print('주의: 이 장면용 색상 기준이며 말 종류 인식이나 실제 웹캠 정확도를 검증한 결과는 아닙니다.')
        return 1 if counts['unknown'] or result.get('initial_mismatches') else 0
    except Exception as e:
        print('카메라 검사 실패:',e)
        return 1

if __name__=='__main__': raise SystemExit(main())
