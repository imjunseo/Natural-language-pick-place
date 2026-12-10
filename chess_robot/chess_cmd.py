#!/usr/bin/env python3
"""자연어로 폰을 옮긴다. 카메라로 폰 위치를 직접 보고 움직인다 (12/2 파이프라인).

한 번의 명령에서 일어나는 일
  ① 팔 접기 (사진 자세: 판을 안 가림)
  ② 사진 찍기 → 폰 찾기 (vision.py) → game_state.json 을 사진 결과로 고침
  ③ 명령 해석 (LLM 또는 규칙, nl_command.py)
  ④ 검사: 어느 폰? 판 밖? 다른 폰 자리? (resolve)
  ⑤ 사진에서 찾은 "실제 위치"에서 집어서 → 목적지 칸 중심에 놓기 → 다시 접기
  ⑥ 다시 사진 → 목적지에 잘 놓였는지 확인 → game_state.json 고침

사용 예 (컨테이너 안, Gazebo(chess_world) + 영상 다리(image_bridge) 켜진 상태)
  python3 chess_cmd.py "흰색 폰 2칸 앞으로 옮겨"     # 한 번 실행
  python3 chess_cmd.py                              # 계속 입력받기 (끝내려면 q, 사진만 보려면 '봐')
  python3 chess_cmd.py "검은 폰 c3로" --dry-run      # 사진 + 해석 + 검사까지만, 팔은 안 움직임
  python3 chess_cmd.py "..." --no-camera             # 예전처럼 game_state.json 만 믿고 움직임
  python3 chess_cmd.py "..." --parser rule           # LLM 대신 규칙으로 해석
  python3 chess_cmd.py "..." --assist                # 놓은 뒤 어긋나면 폰을 목적지로 맞춰 줌(시뮬레이션 보조)
  python3 chess_cmd.py --listen --parser rule        # 말로 명령: Windows 의 voice_cmd.py 가 보낸 글자를 기다렸다 실행

사진은 snaps/ 에 <시각>_before.png, _after.png (+ _vision.png: 폰으로 본 픽셀 표시) 로 남음
"""
import argparse
import io
import json
import os
import sys
import time
from contextlib import redirect_stdout
from pathlib import Path

from make_pieces import load_config, load_state, save_state, teleport_pawn
from nl_command import parse, resolve

HERE = Path(__file__).resolve().parent
NAME = {'white': '흰색', 'black': '검은색'}
PLACE_TOL_MM = 6.0        # 목적지 칸 중심에서 이만큼 안이면 "잘 놓임" (그리퍼 여유 ≈ (30-18)/2 = 6mm)


class Session:
    def __init__(self, args):
        self.args = args
        self.cfg = load_config()
        self.robot = None
        self.cam = None
        self.last_seen = {}       # 마지막 사진에서 찾은 폰: {'white': {...}, ...}

    # ---- 부품 준비 (처음 필요할 때) ----
    def get_robot(self):
        if self.robot is None:
            from robot import Robot
            self.robot = Robot()
        return self.robot

    def get_cam(self):
        if self.cam is None:
            from camera import Camera
            self.cam = Camera(self.get_robot().node)       # 로봇과 같은 ROS 노드를 같이 씀
        return self.cam

    def close(self):
        if self.robot is not None:
            self.robot.close()

    # ---- ①② 접고 보기 ----
    def look(self, tag, fold=True, step='②', expect=None):
        """팔을 접고 사진을 찍어 폰 위치를 알아냄. 성공하면 state 를 사진 결과로 바꿔 저장하고 돌려줌."""
        import camera
        import vision
        if fold and not self.args.dry_run:
            print('  ① 팔 접기 (사진 자세)')
            self.get_robot().home()
        img = self.get_cam().capture()
        det = vision.detect(img, cfg=self.cfg)
        stem = camera.save(img, tag, det)
        print(f'  {step} 사진 → {stem.name}.png')
        print(vision.describe(det))
        if det['_warnings']:
            raise RuntimeError('사진을 믿을 수 없어서 멈춰요 (위 경고 참고)')
        old = load_state()
        new = {c: d['square'] for c in ('white', 'black') if (d := det.get(c)) and d['square']}
        if expect:                                   # 방금 옮긴 것은 바뀌는 게 당연하므로 빼고 비교
            old = {**old, **expect}
        for c in ('white', 'black'):
            if old.get(c) != new.get(c):
                print(f'     기록과 다름: {NAME[c]} 폰 {old.get(c, "없음")} → {new.get(c, "안 보임")} (사진을 믿음)')
        self.last_seen = {c: det[c] for c in new}
        save_state(new)
        return new

    # ---- 명령 하나 ----
    def handle(self, text):
        a = self.args
        n = self.cfg.get('n', 8)
        if a.no_camera:
            state = load_state()
        else:
            try:
                state = self.look('before', fold=True)
            except Exception as e:
                print(f'  ✗ 사진 단계 실패: {e}')
                return
        try:
            cmd = parse(text, state, n, a.parser)
        except Exception as e:                       # 네트워크/키 문제 등
            print(f'  해석 실패: {e}')
            return
        shown = {k: v for k, v in cmd.items() if v is not None}
        print(f'  ③ 해석({cmd["parser"]}): {json.dumps(shown, ensure_ascii=False)}')
        try:
            color, src, dst = resolve(cmd, state, n)
        except ValueError as e:
            print(f'  ✗ 거절: {e}')
            return
        seen = self.last_seen.get(color)
        if seen:
            x, y = seen['x'], seen['y']
            where = f'{src} (사진 속 실제 위치, 칸 중심에서 {seen["off_mm"]:.0f}mm)'
        else:
            from board import square_center
            x, y, _ = square_center(self.cfg, src)
            where = f'{src} (기록, 칸 중심)'
        print(f'  ④ → {NAME[color]} 폰 {where} → {dst}')
        if a.dry_run:
            print('  (dry-run: 로봇은 움직이지 않음)')
            return
        try:
            print('  ⑤ 옮기기')
            self.get_robot().move_xy(x, y, dst, label=src)
        except Exception as e:
            print(f'  로봇 동작 실패: {e}')
            return
        if a.no_camera:
            if a.assist:
                teleport_pawn(self.cfg, color, dst)
            state[color] = dst
            save_state(state)
            print(f'  ✓ 완료 (카메라 확인 없음). 기록: {state}')
            return
        self.verify(color, dst)

    # ---- ⑥ 확인 ----
    def verify(self, color, dst):
        try:
            after = self.look('after', fold=False, step='⑥', expect={color: dst})   # move_xy 가 이미 접어 둠
        except Exception as e:
            print(f'  ⑥ 확인 사진 실패: {e}')
            return
        seen = self.last_seen.get(color)
        if after.get(color) == dst and seen and seen['off_mm'] <= PLACE_TOL_MM:
            print(f'     ✓ 성공: {NAME[color]} 폰이 {dst} 에 있어요 (중심에서 {seen["off_mm"]:.0f}mm)')
            return
        if after.get(color) == dst:
            print(f'     △ {dst} 칸 안이지만 중심에서 {seen["off_mm"]:.0f}mm 비켜났어요 (기준 {PLACE_TOL_MM:.0f}mm)')
        else:
            print(f'     ✗ {NAME[color]} 폰이 {dst} 에 없어요 (사진: {after.get(color, "안 보임")}). '
                  f'그리퍼로 못 집었거나 놓다가 쓰러졌을 수 있어요')
        if self.args.assist:
            teleport_pawn(self.cfg, color, dst)
            print('     (assist: 폰을 목적지 칸 중심으로 옮겨 놓고 다시 봄)')
            self.look('assist', fold=False, step='⑥', expect={color: dst})


class Tee:
    """화면에도 쓰고 기록에도 쓰기 (결과를 voice_cmd.py 에 돌려주려고)."""
    def __init__(self, *streams):
        self.streams = streams

    def write(self, text):
        for st in self.streams:
            st.write(text)
        return len(text)

    def flush(self):
        for st in self.streams:
            st.flush()


def listen(s, inbox_name):
    """voice_inbox/ 에 cmd_*.txt 가 들어오면 읽어서 실행하고, 화면에 나온 글을 res_*.txt 로 돌려줌.

    Windows 의 voice_cmd.py 는 이 폴더를 wsl.localhost 공유 주소로 보고 파일을 씀.
    컨테이너(root)가 만든 폴더라도 Windows 쪽이 쓸 수 있게 권한을 열어 둠(777).
    """
    inbox = Path(inbox_name)
    if not inbox.is_absolute():
        inbox = HERE / inbox
    done = inbox / 'done'
    for d in (inbox, done):
        d.mkdir(exist_ok=True)
        os.chmod(d, 0o777)
    beat = inbox / 'listener_alive'
    print(f'🎤 말 명령 기다리는 중: {inbox}')
    print('   Windows 에서 python voice_cmd.py 를 켜고 말하세요. 끝내려면 Ctrl+C')
    last_beat = 0.0
    while True:
        now = time.time()
        if now - last_beat > 1.0:                      # "나 살아 있어요" 표시 (voice_cmd 가 확인)
            beat.write_text(f'{now:.0f}')
            os.chmod(beat, 0o666)
            last_beat = now
        files = sorted(inbox.glob('cmd_*.txt'))
        if not files:
            time.sleep(0.3)
            continue
        f = files[0]
        cid = f.stem[len('cmd_'):]
        try:
            text = f.read_text(encoding='utf-8').strip()
        except OSError:
            time.sleep(0.3)                            # 아직 쓰는 중일 수 있음 → 다음에 다시
            continue
        f.replace(done / f.name)
        buf = io.StringIO()
        with redirect_stdout(Tee(sys.__stdout__, buf)):
            print(f'\n🎤 받은 명령: 「{text}」')
            try:
                if text in ('봐', '보기', 'look'):
                    s.look('look', fold=not s.args.dry_run)
                else:
                    s.handle(text)
            except Exception as e:                     # 어떤 문제가 나도 듣기는 계속
                print(f'  ✗ 처리 중 오류: {e}')
        tmp = inbox / f'res_{cid}.tmp'
        tmp.write_text(buf.getvalue(), encoding='utf-8')
        os.chmod(tmp, 0o666)
        tmp.replace(inbox / f'res_{cid}.txt')
        last_beat = 0.0


def main():
    p = argparse.ArgumentParser()
    p.add_argument('text', nargs='?', help='명령 문장. 없으면 계속 입력받음')
    p.add_argument('--parser', choices=['auto', 'llm', 'rule'], default='auto')
    p.add_argument('--dry-run', action='store_true', help='사진·해석·검사까지만 (팔 안 움직임, 접지도 않음)')
    p.add_argument('--no-camera', action='store_true', help='카메라 없이 game_state.json 만 믿음')
    p.add_argument('--assist', action='store_true')
    p.add_argument('--listen', nargs='?', const='voice_inbox', metavar='폴더',
                   help='말 명령 받기 모드: 이 폴더(기본 voice_inbox)에 들어오는 명령 파일을 실행')
    args = p.parse_args()
    s = Session(args)
    try:
        if args.listen:
            listen(s, args.listen)
        elif args.text:
            s.handle(args.text)
        else:
            print('명령을 입력하세요. 사진만 보려면 "봐", 끝내려면 q')
            while True:
                try:
                    text = input('명령> ').strip()
                except EOFError:
                    break
                if text.lower() in ('q', 'quit', 'exit', '끝'):
                    break
                if text in ('봐', '보기', 'look'):
                    try:
                        s.look('look', fold=not args.dry_run)
                    except Exception as e:
                        print(f'  ✗ {e}')
                elif text:
                    s.handle(text)
    except KeyboardInterrupt:
        print('\n끝')
    finally:
        s.close()


if __name__ == '__main__':
    sys.exit(main())
