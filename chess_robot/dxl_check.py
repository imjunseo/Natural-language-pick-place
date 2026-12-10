#!/usr/bin/env python3
"""OMX-F 모터 6개(ID 11~16)의 설정을 '읽기만' 한다. 아무것도 바꾸지 않음.

왜: 실물 팔의 joint3(ID 13)가 ROS가 생각하는 각도와 약 90도 다르게 서 있음 (12/4).
    조립이 맞다면, 모터 안에 저장된 '0점 옮기기 값(Homing Offset)'이 0이 아닐 수 있음.
    90도 = 1024 칸 (한 바퀴 4096칸).

실행 (컨테이너 안, 팔 launch 는 꺼 둔 상태 — 같은 USB 를 동시에 못 씀):
  python3 dxl_check.py
  python3 dxl_check.py --port /dev/ttyACM0
"""
import argparse
import sys

try:
    from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS
except ImportError:
    sys.exit('dynamixel_sdk 가 없어요. pip install dynamixel-sdk --break-system-packages 후 다시 실행')

# X 시리즈(XL430, XL330) 표 주소
ADDR = {
    'model': (0, 2),
    'drive_mode': (10, 1),
    'op_mode': (11, 1),
    'homing_offset': (20, 4),
    'max_pos': (48, 4),
    'min_pos': (52, 4),
    'torque': (64, 1),
    'present_pos': (132, 4),
}
NAMES = {11: 'joint1', 12: 'joint2', 13: 'joint3', 14: 'joint4', 15: 'joint5', 16: 'gripper'}


def signed32(v):
    return v - (1 << 32) if v >= (1 << 31) else v


def read(pk, port, dxl_id, key):
    addr, n = ADDR[key]
    fn = {1: pk.read1ByteTxRx, 2: pk.read2ByteTxRx, 4: pk.read4ByteTxRx}[n]
    val, res, err = fn(port, dxl_id, addr)
    if res != COMM_SUCCESS:
        return None
    return signed32(val) if n == 4 else val


def deg(ticks):
    return ticks * 360.0 / 4096


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--port', default='/dev/ttyACM0')
    p.add_argument('--baud', type=int, default=1000000)
    a = p.parse_args()

    port = PortHandler(a.port)
    try:
        ok = port.openPort()
    except Exception as e:                      # 포트가 없거나 다른 프로그램이 쓰는 중
        ok = False
        print('오류:', e)
    if not ok:
        sys.exit(f'{a.port} 를 못 열었어요. USB 연결(ls /dev/ttyACM*)과 팔 launch 가 꺼졌는지 확인하세요.')
    port.setBaudRate(a.baud)
    pk = PacketHandler(2.0)

    print(f'{"ID":>3} {"이름":<8} {"모델":>5} {"토크":>4} {"방향":>4} {"0점옮김(칸/도)":>16} '
          f'{"지금 위치(칸)":>12} {"→ ROS각도(도)":>13} {"범위(칸)":>13}')
    for i in range(11, 17):
        model = read(pk, port, i, 'model')
        if model is None:
            print(f'{i:>3} {NAMES[i]:<8} 응답 없음')
            continue
        r = {k: read(pk, port, i, k) for k in ADDR}
        ho = r['homing_offset']
        pos = r['present_pos']
        reverse = 'O' if r['drive_mode'] is not None and (r['drive_mode'] & 1) else '-'
        print(f'{i:>3} {NAMES[i]:<8} {model:>5} {r["torque"]:>4} {reverse:>4} '
              f'{ho:>8}/{deg(ho):>6.1f} {pos:>12} {deg(pos - 2048):>13.1f} '
              f'{r["min_pos"]:>6}~{r["max_pos"]:<6}')
    port.closePort()
    print('\n읽기만 했어요 (바뀐 것 없음).')
    print('보는 법: "0점옮김"이 0이 아닌 모터가 있으면 그게 원인 후보. 90도 ≈ 1024칸.')
    print('         "방향"이 O 면 그 모터는 반대로 도는 설정.')


if __name__ == '__main__':
    main()
