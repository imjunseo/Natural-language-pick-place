#!/usr/bin/env python3
"""자연어 명령 → {"color", "target" 또는 "direction"+"steps"} 로 바꾼다.

두 가지 방법:
  - LLM (Claude API): 환경 변수 ANTHROPIC_API_KEY 가 있으면 사용
  - 규칙(rule): 키가 없거나 --parser rule 일 때. 정해진 낱말만 알아들음
"""
import json
import os
import re
import urllib.request

DIRECTIONS = ('forward', 'back', 'left', 'right')
KO = {'white': '흰색', 'black': '검은색'}
NUM_WORDS = {'한': 1, '하나': 1, '두': 2, '둘': 2, '세': 3, '셋': 3, '네': 4, '넷': 4,
             '다섯': 5, '여섯': 6, '일곱': 7, '여덟': 8}


# ---------------- 규칙 기반 ----------------
def parse_rule(text):
    t = text.lower().replace(' ', '')
    out = {'color': None, 'target': None, 'direction': None, 'steps': None}
    if re.search(r'흰|백|하얀|white', t):
        out['color'] = 'white'
    elif re.search(r'검|흑|까만|black', t):
        out['color'] = 'black'
    m = re.search(r'([a-h])([1-8])', t)
    if m:
        out['target'] = m.group(0)
        return out
    m = re.search(r'(\d+)칸', t)
    if m:
        out['steps'] = int(m.group(1))
    else:
        for w, v in sorted(NUM_WORDS.items(), key=lambda kv: -len(kv[0])):
            if w + '칸' in t:
                out['steps'] = v
                break
    if re.search(r'오른|우측|right', t):
        out['direction'] = 'right'
    elif re.search(r'왼|좌측|left', t):
        out['direction'] = 'left'
    elif re.search(r'뒤|후진|아래|back', t):
        out['direction'] = 'back'
    elif re.search(r'앞|전진|위로|forward', t) or out['steps']:
        out['direction'] = 'forward'                 # 방향을 안 말하면 앞으로
    if out['direction'] and not out['steps']:
        out['steps'] = 1                             # 칸 수를 안 말하면 1칸
    return out


# ---------------- LLM (Claude) ----------------
SYSTEM = """너는 체스 로봇의 명령 해석기야. 사용자의 한국어/영어 명령을 JSON 하나로만 바꿔.
판은 {n}x{n} 칸이고 칸 이름은 a1~{last}{n} 이야. 지금 폰 위치: {state}
출력 형식 (다른 글자 없이 JSON만):
{{"color": "white"|"black"|null, "target": "칸 이름"|null, "direction": "forward"|"back"|"left"|"right"|null, "steps": 정수|null, "note": "애매한 점이 있으면 짧게, 없으면 null"}}
규칙:
- 목적지 칸을 직접 말하면 target 에 넣고 direction/steps 는 null.
- "앞으로/전진"은 forward, "뒤로"는 back, "오른쪽"은 right, "왼쪽"은 left. 방향은 그 폰 주인의 시점이야.
- 칸 수를 말하지 않으면 steps 는 1. 방향을 말하지 않고 칸 수만 말하면 forward.
- 판 밖으로 나가는지 여부는 판단하지 마. 해석만 해.
- 체스 명령이 아니면 모든 값을 null 로 하고 note 에 이유를 써."""


def parse_llm(text, state, n):
    key = os.environ.get('ANTHROPIC_API_KEY')
    if not key:
        raise RuntimeError('ANTHROPIC_API_KEY 가 없어요')
    model = os.environ.get('CHESS_LLM_MODEL', 'claude-haiku-5-5')
    body = {
        'model': model,
        'max_tokens': 200,
        'system': SYSTEM.format(n=n, last='abcdefgh'[n - 1], state=json.dumps(state, ensure_ascii=False)),
        'messages': [{'role': 'user', 'content': text}],
    }
    req = urllib.request.Request(
        'https://api.anthropic.com/v1/messages', data=json.dumps(body).encode(),
        headers={'x-api-key': key, 'anthropic-version': '2023-06-01', 'content-type': 'application/json'})
    with urllib.request.urlopen(req, timeout=30) as r:
        data = json.loads(r.read())
    reply = ''.join(b.get('text', '') for b in data.get('content', []))
    m = re.search(r'\{.*\}', reply, re.S)
    if not m:
        raise RuntimeError(f'LLM 답에서 JSON을 못 찾았어요: {reply!r}')
    out = json.loads(m.group(0))
    out.setdefault('note', None)
    return out


def parse(text, state, n, parser='auto'):
    """parser: 'auto' | 'llm' | 'rule'. 돌려주는 값에 'parser' 키로 무엇을 썼는지 표시."""
    if parser == 'llm' or (parser == 'auto' and os.environ.get('ANTHROPIC_API_KEY')):
        out = parse_llm(text, state, n)
        out['parser'] = 'llm'
    else:
        out = parse_rule(text)
        out['parser'] = 'rule'
    return out


# ---------------- 해석 결과 → 목적지 칸 ----------------
def resolve(cmd, state, n):
    """(color, src, dst) 를 돌려주거나 ValueError(이유)."""
    color = cmd.get('color')
    if color is None:
        pawns = [c for c in ('white', 'black') if c in state]
        if len(pawns) == 1:
            color = pawns[0]
        else:
            raise ValueError('어느 폰인지 모르겠어요 (흰색/검은색을 말해 주세요)')
    if color not in state:
        raise ValueError(f'{KO[color]} 폰이 판 위에 없어요')
    src = state[color]
    f, r = 'abcdefgh'.index(src[0]), int(src[1:]) - 1
    if cmd.get('target'):
        dst = cmd['target'].lower()
        tf, tr = 'abcdefgh'.find(dst[0]), int(dst[1:]) - 1 if dst[1:].isdigit() else -1
    else:
        d, k = cmd.get('direction'), cmd.get('steps')
        if d not in DIRECTIONS or not k:
            raise ValueError('어디로 옮길지 모르겠어요 (예: "흰색 폰 2칸 앞으로", "검은 폰 c3로")')
        sign = 1 if color == 'white' else -1           # 흰색은 5랭크 쪽이 앞, 검은색은 1랭크 쪽이 앞
        df, dr = {'forward': (0, sign), 'back': (0, -sign), 'right': (sign, 0), 'left': (-sign, 0)}[d]
        tf, tr = f + df * k, r + dr * k
        dst = f"{'abcdefgh'[tf] if 0 <= tf < 8 else '?'}{tr + 1}"
    if not (0 <= tf < n and 0 <= tr < n):
        raise ValueError(f'판 밖이에요 ({src} 에서 그렇게 가면 {n}x{n} 판을 벗어나요)')
    if dst == src:
        raise ValueError('지금 있는 칸과 같아요')
    other = 'black' if color == 'white' else 'white'
    if state.get(other) == dst:
        raise ValueError(f'{dst} 에는 {KO[other]} 폰이 있어요 (잡기는 아직 지원 안 함)')
    return color, src, dst
