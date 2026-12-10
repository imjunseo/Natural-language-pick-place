#!/usr/bin/env python3
"""모든 통신 속도에서 broadcast ping -> {ID: 모델번호}. ROS launch 를 끈 상태에서 실행.
모델: 1060 = XL430-W250, 1200 = XL330-M288, 1190 = XL330-M077"""
import sys
from dynamixel_sdk import PortHandler, PacketHandler, COMM_SUCCESS

port = PortHandler(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0")
port.openPort()
ph = PacketHandler(2.0)
for baud in [1000000, 57600, 115200, 2000000, 3000000, 4000000, 9600]:
    port.setBaudRate(baud)
    ids, res = ph.broadcastPing(port)
    print(baud, {i: v[0] for i, v in ids.items()} if res == COMM_SUCCESS and ids else "없음")
port.closePort()
