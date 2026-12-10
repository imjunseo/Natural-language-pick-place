#!/usr/bin/env python3
"""말로 체스 로봇에 명령하기 (Windows 쪽에서 실행).

흐름
  [Enter] 녹음 시작 → 말하기 → [Enter] 녹음 끝
  → faster-whisper 로 글자로 바꿈 (STT)
  → 알아들은 글자를 보여 줌:  Enter = 보내기 / r = 다시 말하기 / e = 고쳐 쓰기 / q = 끝
  → 공유 폴더(voice_inbox)에 명령 파일로 저장
  → 컨테이너의 chess_cmd.py --listen 이 받아서 ①~⑥ 실행
  → 결과(성공/거절)를 다시 파일로 받아 여기 화면에 보여 줌

처음 한 번 설치 (Windows PowerShell 또는 명령 프롬프트)
  pip install faster-whisper sounddevice numpy
  ※ 첫 실행 때 음성 인식 모델(small 약 0.5GB 추정)을 인터넷에서 내려받아요.

사용 예 (Windows, 이 파일이 있는 폴더에서)
  python voice_cmd.py                     # 기본: small 모델, CPU
  python voice_cmd.py --model medium      # 더 정확하지만 느림
  python voice_cmd.py --text              # 마이크 없이 글자로 쳐서 보내기 (연결 시험용)
  python voice_cmd.py --wav 녹음.wav       # 녹음 파일로 STT 시험 (보내지는 않음)
  python voice_cmd.py --inbox "\\\\wsl.localhost\\Ubuntu\\home\\csb10073\\open_manipulator\\docker\\workspace\\chess_robot\\voice_inbox"

미리 컨테이너에서 켜 둘 것
  python3 chess_cmd.py --listen --parser rule     (또는 --parser llm)
"""
import argparse
import os
import sys
import time
from pathlib import Path

# 컨테이너의 /workspace/chess_robot/voice_inbox 를 Windows 에서 본 주소 (WSL 배포판 이름이 다르면 --inbox 로 바꾸기)
DEFAULT_INBOX = r'\\wsl.localhost\Ubuntu-24.04\home\csb10073\open_manipulator\docker\workspace\chess_robot\voice_inbox'
SAMPLE_RATE = 16000          # Whisper 가 쓰는 소리 빠르기 (초당 16000개 숫자)
MAX_SECONDS = 15             # 녹음 최대 길이
# 자주 쓰는 낱말을 미리 알려 주면 그 낱말로 받아 적을 가능성이 커짐 (효과는 아직 확인 안 함)
HINT = ('체스 로봇 명령. 흰색 폰, 검은색 폰, 앞으로, 뒤로, 왼쪽, 오른쪽, 한 칸, 두 칸, 세 칸, 네 칸, '
        'a1, b2, c3, d4, e5, c4로 옮겨.')


# ---------------- 녹음 ----------------
def record():
    """Enter 를 누를 때까지 마이크 녹음 → 소리 숫자 배열(float32, 16kHz, 한 채널)."""
    import numpy as np
    import sounddevice as sd
    chunks = []

    def cb(indata, frames, t, status):
        if sum(len(c) for c in chunks) < MAX_SECONDS * SAMPLE_RATE:
            chunks.append(indata[:, 0].copy())

    with sd.InputStream(samplerate=SAMPLE_RATE, channels=1, dtype='float32', callback=cb):
        input('  🔴 녹음 중... 말한 뒤 Enter ')
    audio = np.concatenate(chunks) if chunks else np.zeros(0, 'float32')
    sec = len(audio) / SAMPLE_RATE
    loud = float(np.abs(audio).max()) if len(audio) else 0.0
    print(f'  녹음 {sec:.1f}초 (가장 큰 소리 {loud:.2f})')
    if loud < 0.02:
        print('  ⚠️ 소리가 거의 없어요. 마이크가 켜져 있나요? (Windows 설정 → 소리 → 입력)')
    return audio


# ---------------- STT ----------------
class STT:
    def __init__(self, model, device, compute):
        from faster_whisper import WhisperModel
        print(f'음성 인식 모델 불러오는 중: {model} ({device}, {compute}) ... 처음엔 내려받느라 오래 걸려요')
        t = time.time()
        self.m = WhisperModel(model, device=device, compute_type=compute)
        print(f'  준비 완료 ({time.time() - t:.0f}초)')

    def __call__(self, audio_or_path):
        t = time.time()
        segs, _ = self.m.transcribe(audio_or_path, language='ko', initial_prompt=HINT,
                                    beam_size=5, vad_filter=True)
        text = ' '.join(s.text.strip() for s in segs).strip()
        print(f'  (인식 {time.time() - t:.1f}초)')
        return text


# ---------------- 보내기 / 결과 받기 ----------------
def listener_alive(inbox):
    """컨테이너 쪽 chess_cmd.py --listen 이 살아 있는지 (1초마다 고치는 파일의 시각으로 확인)."""
    beat = Path(inbox) / 'listener_alive'
    try:
        return time.time() - beat.stat().st_mtime < 10
    except OSError:
        return False


def send(inbox, text):
    """명령을 파일로 저장. 반쯤 쓴 파일을 읽지 않도록 .tmp 로 쓴 뒤 이름을 바꿈."""
    cid = time.strftime('%Y%m%d_%H%M%S') + f'_{int(time.time() * 1000) % 1000:03d}'
    tmp = Path(inbox) / f'cmd_{cid}.tmp'
    tmp.write_text(text, encoding='utf-8')
    tmp.rename(tmp.with_suffix('.txt'))
    return cid


def wait_result(inbox, cid, timeout=180):
    res = Path(inbox) / f'res_{cid}.txt'
    t0 = time.time()
    print('  로봇이 일하는 중', end='', flush=True)
    while time.time() - t0 < timeout:
        if res.exists():
            time.sleep(0.2)
            print()
            out = res.read_text(encoding='utf-8')
            try:
                res.unlink()
            except OSError:
                pass
            return out
        print('.', end='', flush=True)
        time.sleep(1.0)
    print()
    return None


# ---------------- 메인 ----------------
def main():
    p = argparse.ArgumentParser()
    p.add_argument('--inbox', default=os.environ.get('CHESS_INBOX', DEFAULT_INBOX))
    p.add_argument('--model', default='small', help='tiny / base / small / medium / large-v3 (클수록 정확, 느림)')
    p.add_argument('--device', default='cpu', help='cpu 또는 cuda (NVIDIA 그래픽카드)')
    p.add_argument('--compute', default='int8', help='cpu 는 int8, cuda 는 float16 추천')
    p.add_argument('--text', action='store_true', help='마이크 대신 글자로 쳐서 보내기')
    p.add_argument('--wav', help='녹음 파일 하나를 STT 해 보고 끝 (보내지 않음)')
    a = p.parse_args()

    if a.wav:
        print('알아들은 글자:', STT(a.model, a.device, a.compute)(a.wav))
        return

    inbox = Path(a.inbox)
    if not inbox.is_dir():
        sys.exit(f'공유 폴더를 못 찾았어요: {inbox}\n'
                 '  ① 컨테이너에서 python3 chess_cmd.py --listen 을 먼저 켜면 voice_inbox 폴더가 생겨요\n'
                 '  ② WSL 배포판 이름이 다르면 탐색기에서 \\\\wsl.localhost 를 열어 확인하고 --inbox 로 알려 주세요')
    if not listener_alive(inbox):
        print('⚠️ 컨테이너의 chess_cmd.py --listen 이 안 켜진 것 같아요. 켜 두지 않으면 명령이 쌓이기만 해요.')

    stt = None if a.text else STT(a.model, a.device, a.compute)
    print('\n말로 명령하기. Enter = 녹음 시작, q + Enter = 끝' if stt else '\n글자로 명령하기. q = 끝')
    while True:
        if stt:
            k = input('\n[Enter] 녹음 시작 > ').strip().lower()
            if k == 'q':
                break
            text = stt(record())
        else:
            text = input('\n명령> ').strip()
            if text.lower() == 'q':
                break
        while True:                                  # 확인 단계
            if not text:
                print('  알아들은 말이 없어요. 다시 해 주세요.')
                break
            print(f'  알아들은 말: 「{text}」')
            k = input('  Enter = 보내기 / r = 다시 말하기 / e = 고쳐 쓰기 / q = 끝 > ').strip().lower()
            if k == 'q':
                return
            if k == 'r':
                text = ''
                break
            if k == 'e':
                text = input('  고쳐 쓰기> ').strip()
                continue
            if not listener_alive(inbox):
                print('  ⚠️ 받는 쪽(chess_cmd.py --listen)이 안 켜진 것 같아요. 그래도 보내 둘게요.')
            cid = send(inbox, text)
            out = wait_result(inbox, cid)
            print(out if out is not None else '  ⏱ 3분 안에 결과가 안 왔어요. 컨테이너 쪽 화면을 확인하세요.')
            break


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        print('\n끝')
