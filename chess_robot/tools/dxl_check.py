#!/usr/bin/env python3
"""OMX-F 모터(ID 11~16) 전압·전압 한계·하드웨어 에러 읽기. ROS launch 를 끈 상태에서 실행.
에러코드(주소 70): 1 = 입력 전압, 4 = 과열, 8 = 엔코더, 16 = 전기 충격, 32 = 과부하"""
import sys
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

port = PortHandler(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0")
port.openPort()
ph = PacketHandler(2.0)
for baud in (1000000, 57600, 4000000):
    port.setBaudRate(baud)
    _, res, _ = ph.ping(port, 11)
    if res == COMM_SUCCESS:
        break
print("baud", baud)
for i in range(11, 17):
    v, r, _ = ph.read2ByteTxRx(port, i, 144)       # Present Input Voltage (0.1 V)
    if r != COMM_SUCCESS:
        print(f"ID {i}: 응답 없음"); continue
    vmax, _, _ = ph.read2ByteTxRx(port, i, 32)      # Max Voltage Limit
    vmin, _, _ = ph.read2ByteTxRx(port, i, 34)      # Min Voltage Limit
    err, _, _ = ph.read1ByteTxRx(port, i, 70)       # Hardware Error Status
    print(f"ID {i}: 지금 {v/10:.1f}V  (허용 {vmin/10:.1f}~{vmax/10:.1f}V)  에러코드 {err}")
port.closePort()
