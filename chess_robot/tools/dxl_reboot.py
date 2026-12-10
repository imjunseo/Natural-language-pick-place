#!/usr/bin/env python3
"""모터 재부팅(하드웨어 에러 해제). 예: python3 dxl_reboot.py 14 15 16  (인자 없으면 11~16)"""
import sys, time
from dynamixel_sdk import PortHandler, PacketHandler

ids = [int(a) for a in sys.argv[1:]] or list(range(11, 17))
port = PortHandler("/dev/ttyACM0"); port.openPort(); port.setBaudRate(1000000)
ph = PacketHandler(2.0)
for i in ids:
    print(i, ph.reboot(port, i))
port.closePort()
time.sleep(1.0)
print("재부팅 후 몇 초 기다렸다가 dxl_check.py 로 확인하세요.")
