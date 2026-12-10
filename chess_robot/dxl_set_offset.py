#!/usr/bin/env python3
"""모터 하나의 '0점 옮기기 값(Homing Offset)'을 바꾼다. (12/4, joint3 = ID 13 의 90도 어긋남 고치기)

근거 (12/4 측정):
  - 전원 켜고 ROS 가 joint3 = +90도 라고 할 때, 실제 팔은 아래팔이 '위로 선' 모양 (설계상 0도 모양)
  - 토크 끄고 팔이 접혀 내려앉았을 때(설계상 joint3 = +90도 모양), 모터 값 = +182도
  → 모터 값 = 설계 각도 + 약 90도.  그래서 Homing Offset = -1024칸(-90도) 을 넣으면
    '모터가 말하는 각도 = 설계 각도'가 됨.  모터 안의 허용 범위(1024~3140칸)도 원래 의도대로 맞게 됨.

되돌리기:  python3 dxl_set_offset.py --id 13 --offset 0 --yes

실행 (컨테이너 안, 팔 launch 는 끈 상태, 12V 전원은 켠 상태):
  python3 dxl_set_offset.py --id 13 --offset -1024          # 무엇을 할지 보여 주기만
  python3 dxl_set_offset.py --id 13 --offset -1024 --yes    # 실제로 쓰기
"""
import argparse
import sys

try:
    from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS
except ImportError as e:
    sys.exit(f'dynamixel_sdk 를 불러오지 못했어요: {e}')

ADDR_TORQUE = 64
ADDR_HOMING = 20
ADDR_POS = 132


def s32(v):
    return v - (1 << 32) if v >= (1 << 31) else v


def deg(t):
    return t * 360.0 / 4096


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--id', type=int, required=True)
    p.add_argument('--offset', type=int, required=True, help='칸 단위. 90도 = 1024')
    p.add_argument('--port', default='/dev/ttyACM0')
    p.add_argument('--yes', action='store_true', help='이게 있어야 실제로 씀')
    a = p.parse_args()

    if abs(a.offset) > 4096:
        sys.exit('offset 이 한 바퀴(4096칸)보다 커요. 숫자를 다시 확인하세요.')

    port = PortHandler(a.port)
    try:
        ok = port.openPort()
    except Exception as e:
        ok = False
        print('오류:', e)
    if not ok:
        sys.exit(f'{a.port} 를 못 열었어요. 팔 launch 가 꺼졌는지 확인하세요.')
    port.setBaudRate(1000000)
    pk = PacketHandler(2.0)

    def r1(addr):
        v, res, _ = pk.read1ByteTxRx(port, a.id, addr)
        return v if res == COMM_SUCCESS else None

    def r4(addr):
        v, res, _ = pk.read4ByteTxRx(port, a.id, addr)
        return s32(v) if res == COMM_SUCCESS else None

    torque, ho, pos = r1(ADDR_TORQUE), r4(ADDR_HOMING), r4(ADDR_POS)
    if torque is None:
        sys.exit(f'ID {a.id} 이(가) 대답하지 않아요 (12V 전원 켜져 있나요?)')
    print(f'ID {a.id} 지금: 토크 {torque}, 0점옮김 {ho}칸({deg(ho):.1f}도), 위치 {pos}칸 → {deg(pos - 2048):.1f}도')
    pos_after = pos - ho + a.offset
    print(f'바꾸면:    0점옮김 {a.offset}칸({deg(a.offset):.1f}도), 위치 약 {pos_after}칸 → {deg(pos_after - 2048):.1f}도 (예상)')

    if not a.yes:
        print('\n아직 안 바꿨어요. 실제로 쓰려면 끝에 --yes 를 붙여서 다시 실행하세요.')
        port.closePort()
        return
    if torque != 0:
        sys.exit('토크가 켜져 있어요 (launch 가 켜져 있나요?). 0점옮김 값은 토크가 꺼져 있어야 쓸 수 있어요.')

    res, err = pk.write4ByteTxRx(port, a.id, ADDR_HOMING, a.offset & 0xFFFFFFFF)
    if res != COMM_SUCCESS or err != 0:
        sys.exit(f'쓰기 실패: {pk.getTxRxResult(res)} {pk.getRxPacketError(err)}')
    ho2, pos2 = r4(ADDR_HOMING), r4(ADDR_POS)
    print(f'\n바꿨어요. 다시 읽기: 0점옮김 {ho2}칸({deg(ho2):.1f}도), 위치 {pos2}칸 → {deg(pos2 - 2048):.1f}도')
    print('이 값은 모터 안(EEPROM)에 저장돼서 전원을 꺼도 남아요.')
    port.closePort()


if __name__ == '__main__':
    main()
