# Gazebo 카메라 점유 인식

`camera_vision.py`는 사용자가 제공한 640×640 Gazebo 원본 프레임을 기준으로 만든 원통 말 점유·색상 검사다. 말 종류는 판별하지 않는다. 시뮬레이터 내부 상태가 아닌 입력 이미지의 픽셀을 사용한다.

기본 모서리(a8,h8,h1,a1)는 [125,125], [515,125], [515,515], [125,515]다. 백이 아래에 있는 현재 장면에 한정되며 카메라 위치·해상도·보드 배치가 바뀌면 --corners JSON 파일로 다시 지정해야 한다. 자동 체스판 검출이 아니다. 색·명암 임계값도 현재 Gazebo 원통과 배경을 위한 기준이며 실제 웹캠이나 다른 조명에서 검증되지 않았다. 출력 scores는 픽셀 비율이지 모델 정확도/확률이 아니다.

## 저장 이미지

```bash
cd ~/chess_robot_junseo
source /opt/ros/jazzy/setup.bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot.camera_vision --image /실제/경로/camera.png --expect-initial
```

제공된 초기 배치 이미지에서 white=16, black=16, empty=32, unknown=0 및 초기 배치 불일치 []를 확인했다. 이는 단일 프레임 결과이며 연속 이동 정확도를 의미하지 않는다. 기존 9개와 새 3개 단위 테스트가 통과했다. 새 테스트는 합성 원통 이미지의 초기 배치, e2→e4에 따른 칸 변화, 잘못된 모서리 거절을 확인한다.

## 실행 중인 카메라에서 한 장 받기

Gazebo를 재생하고 별도 터미널에서 브리지를 실행한 채 유지한다.

```bash
source /opt/ros/jazzy/setup.bash
ros2 run ros_gz_bridge parameter_bridge '/chess/camera@sensor_msgs/msg/Image[gz.msgs.Image'
```

다른 터미널에서:

```bash
cd ~/chess_robot_junseo
source /opt/ros/jazzy/setup.bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot.camera_vision --ros
```

ROS 수신은 센서용 best-effort QoS를 사용하고 15초 동안 한 프레임을 기다린다. rgb8/bgr8/rgba8/bgra8를 지원하며 별도 cv_bridge 설치는 필요 없다. 이 ROS 수신 경로는 작성 환경에 ROS가 없어 아직 런타임 검증하지 못했다. 데이터가 없으면 무한 대기하지 않고 오류를 출력한다.

## 출력

- runs/camera_vision_raw.png: 받은 원본 프레임
- runs/camera_vision_grid.png: 보정된 보드에 칸 이름과 w/b/e/u 표시
- runs/camera_vision.json: 칸별 white/black/empty/unknown 및 픽셀 비율

같은 출력 이름은 다음 실행에서 덮어쓴다. 전후 비교 시 각각 다른 이름을 사용한다.

```bash
python -m chess_robot.camera_vision --ros --out runs/before
# 다른 터미널에서 말을 이동하고 이동이 끝난 후:
python -m chess_robot.camera_vision --ros --out runs/after
```

unknown 또는 --expect-initial 불일치 시 종료 코드는 1이다. --expect-initial은 실제 초기 배치일 때만 사용한다. 이동한 보드에서는 생략한다. 이 스크립트는 체스 게임 상태를 갱신하거나 로봇을 움직이지 않으며, 다음 단계에서 이동 계획과 실제 이미지 결과를 비교하도록 연결해야 한다.
