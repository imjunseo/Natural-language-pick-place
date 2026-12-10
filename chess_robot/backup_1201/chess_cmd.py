#!/usr/bin/env python3
"""자연어로 폰을 옮긴다: 명령 해석(LLM 또는 규칙) → 검사 → 로봇이 집어서 옮김 → 위치 기록.

사용 예 (컨테이너 안, Gazebo·판·폰이 떠 있는 상태)
  python3 chess_cmd.py "흰색 폰 2칸 앞으로 옮겨"     # 한 번 실행
  python3 chess_cmd.py                              # 계속 입력받기 (끝내려면 q)
  python3 chess_cmd.py "검은 폰 c3로" --dry-run      # 해석과 검사만, 로봇은 안 움직임
  python3 chess_cmd.py "..." --parser rule           # LLM 대신 규칙으로 해석
  python3 chess_cmd.py "..." --assist                # 놓은 뒤 폰을 목적지로 맞춰 줌(시뮬레이션 보조)
"""
import argparse
import json
import sys

from make_pieces import load_config, load_state, save_state, teleport_pawn
from nl_command import parse, resolve

NAME = {'white': '흰색', 'black': '검은색'}


def handle(text, args, cfg, robot_holder):
    state = load_state()
    n = cfg.get('n', 8)
    try:
        cmd = parse(text, state, n, args.parser)
    except Exception as e:                       # 네트워크/키 문제 등
        print(f'  해석 실패: {e}')
        return
    shown = {k: v for k, v in cmd.items() if v is not None}
    print(f'  해석({cmd["parser"]}): {json.dumps(shown, ensure_ascii=False)}')
    try:
        color, src, dst = resolve(cmd, state, n)
    except ValueError as e:
        print(f'  ✗ 거절: {e}')
        return
    print(f'  → {NAME[color]} 폰 {src} → {dst}')
    if args.dry_run:
        print('  (dry-run: 로봇은 움직이지 않음)')
        return
    if robot_holder[0] is None:
        from robot import Robot
        robot_holder[0] = Robot()
    try:
        robot_holder[0].move(src, dst)
    except Exception as e:
        print(f'  로봇 동작 실패: {e}')
        return
    if args.assist:
        teleport_pawn(cfg, color, dst)
        print('  (assist: 폰을 목적지 칸에 맞춤)')
    state[color] = dst
    save_state(state)
    print(f'  ✓ 완료. 지금 위치: {state}')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('text', nargs='?', help='명령 문장. 없으면 계속 입력받음')
    p.add_argument('--parser', choices=['auto', 'llm', 'rule'], default='auto')
    p.add_argument('--dry-run', action='store_true')
    p.add_argument('--assist', action='store_true')
    args = p.parse_args()
    cfg = load_config()
    robot = [None]
    try:
        if args.text:
            handle(args.text, args, cfg, robot)
        else:
            print(f'지금 위치: {load_state()}  (끝내려면 q)')
            while True:
                try:
                    text = input('명령> ').strip()
                except EOFError:
                    break
                if text.lower() in ('q', 'quit', 'exit', '끝'):
                    break
                if text:
                    handle(text, args, cfg, robot)
    finally:
        if robot[0] is not None:
            robot[0].close()


if __name__ == '__main__':
    sys.exit(main())
