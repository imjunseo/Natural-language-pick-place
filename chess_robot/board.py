"""판 좌표 약속 (모든 스크립트가 이 파일 하나만 씀).

로봇 위에서 내려다보고, 로봇이 아래쪽에 있다고 생각하면 보통 체스판처럼 읽으면 된다.
  - 1랭크 = 로봇에 가장 가까운 줄, 숫자가 커질수록 로봇에서 멀어짐 (+x)
  - a파일 = 왼쪽(로봇의 왼쪽, +y), e파일 = 오른쪽(-y)
  - 흰색은 1랭크 쪽(로봇 쪽)에서, 검은색은 반대쪽에서 출발한다고 봄
"""
import json
from pathlib import Path

CONFIG = Path(__file__).resolve().parent / 'board_config.json'
FILES = 'abcdefgh'
CONVENTION = 'rank1 nearest robot (+x = higher rank), a-file on robot left (+y), viewed from above with robot at bottom'


def load_config():
    if not CONFIG.exists():
        raise SystemExit(f'{CONFIG} 가 없어요. 먼저 make_chessboard.py 를 실행하세요.')
    return json.loads(CONFIG.read_text())


def parse_square(cfg, name):
    """'b1' → (파일 번호 0.., 랭크 번호 0..). 판 밖이면 ValueError."""
    name = name.strip().lower()
    n = cfg.get('n', 8)
    if len(name) < 2 or name[0] not in FILES or not name[1:].isdigit():
        raise ValueError(f'"{name}" 은(는) 칸 이름이 아니에요 (예: b1)')
    f, r = FILES.index(name[0]), int(name[1:]) - 1
    if not (0 <= f < n and 0 <= r < n):
        raise ValueError(f'{name} 은(는) {n}x{n} 판 밖이에요')
    return f, r


def square_center(cfg, name):
    """칸 이름 → world 좌표 (x, y, 판 윗면 z)."""
    f, r = parse_square(cfg, name)
    s = cfg['square']
    x = cfg['play_x0'] + (r + 0.5) * s          # 랭크가 커질수록 로봇에서 멀어짐
    y = cfg['size'] / 2 - (f + 0.5) * s         # a파일이 로봇 왼쪽(+y)
    return x, y, cfg['top_z']
