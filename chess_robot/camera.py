#!/usr/bin/env python3
"""위쪽 카메라에서 "지금" 사진을 한 장 받아 오는 부품. chess_cmd.py 가 씀.

미리 켜 둘 것: ros2 run ros_gz_image image_bridge /chess_camera/image   (터미널 4, GZ_IP=127.0.0.1)

혼자 시험하기:  python3 camera.py     → 사진 받아서 폰 찾기 결과 출력 + snaps/ 에 저장
"""
import json
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CAM_CONFIG = HERE / 'camera_config.json'
SNAP_DIR = HERE / 'snaps'


def to_array(msg):
    """sensor_msgs/Image → 세로 x 가로 x 3 RGB 배열."""
    enc = msg.encoding.lower()
    ch = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4}.get(enc)
    if ch is None:
        raise RuntimeError(f'처음 보는 영상 형식: {msg.encoding}')
    a = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * ch]
    a = a.reshape(msg.height, msg.width, ch)[:, :, :3]
    return a[:, :, ::-1].copy() if enc.startswith('bgr') else a.copy()


class Camera:
    def __init__(self, node=None):
        """node: 이미 만든 ROS 2 노드(robot.py 의 것)를 같이 씀. 없으면 새로 만듦."""
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Image
        self.rclpy = rclpy
        self.own = node is None
        if self.own:
            rclpy.init()
            node = rclpy.create_node('chess_camera_client')
        self.node = node
        self.cfg = json.loads(CAM_CONFIG.read_text())
        self.latest, self.latest_t = None, 0.0
        node.create_subscription(Image, self.cfg['topic'], self._cb, qos_profile_sensor_data)

    def _cb(self, msg):
        self.latest, self.latest_t = msg, time.time()

    def capture(self, settle=0.6, timeout=10.0):
        """부른 뒤 settle 초가 지나서 도착한 사진을 돌려줌 (팔이 멈춘 뒤의 모습을 보려고)."""
        t_call = time.time()
        while time.time() - t_call < timeout:
            self.rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.latest is not None and self.latest_t >= t_call + settle:
                return to_array(self.latest)
        raise RuntimeError(f'{timeout:.0f}초 동안 새 사진이 안 왔어요. 영상 다리(image_bridge)가 켜져 있나요? '
                           f'(터미널 4: ros2 run ros_gz_image image_bridge {self.cfg["topic"]})')

    def close(self):
        if self.own:
            self.node.destroy_node()
            self.rclpy.shutdown()


def save(img, tag, det=None):
    """snaps/<시각>_<tag>.png 저장 (+ det 가 있으면 _vision.png 도). 저장한 경로를 돌려줌."""
    import vision
    SNAP_DIR.mkdir(exist_ok=True)
    stem = SNAP_DIR / f'{time.strftime("%m%d_%H%M%S")}_{tag}'
    vision.write_png(f'{stem}.png', img)
    if det is not None:
        vision.write_png(f'{stem}_vision.png', vision.debug_image(img, det))
    return stem


if __name__ == '__main__':
    import vision
    cam = Camera()
    try:
        img = cam.capture(settle=0.0)
        det = vision.detect(img)
        print(vision.describe(det))
        print(f'저장: {save(img, "look", det)}.png / _vision.png')
    finally:
        cam.close()
