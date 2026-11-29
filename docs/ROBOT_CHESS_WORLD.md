# OMX-AI와 체스판을 같은 Gazebo 장면으로 실행

사용자 PC에서 확인된 구성:

- ROS Jazzy, ~/omx_ws 설치 환경
- open_manipulator_bringup/omx_f_follower_ai_gazebo.launch.py
- 모델 omx_f, config_type omx_f_follower_ai
- arm_controller 활성화, 명령 토픽 /leader/joint_trajectory
- 제어 관절 joint1~joint5, gripper_joint_1
- joint1=0.2 명령 후 상태 0.2 확인
- 그리퍼 명령 0.2 후 관절 피드백 +0.2/-0.2 확인. 실제 파지/물리 연동 검증은 아님

## 기존 장면 종료 후 실행

기존 Gazebo를 시작한 터미널에서 Ctrl+C로 launch를 종료한다. camera_play가 실행 중이면 quit으로 끝낸다. Gazebo 서버를 여러 개 동시에 시작하지 않는다.

```bash
cd ~/chess_robot_junseo
git pull --ff-only
bash sim/start_robot.sh
```

스크립트가 ROS Jazzy 및 ~/omx_ws/install/setup.bash를 적용하고 기존 vendor launch에 생성한 체스 월드 경로를 전달한다. 기존 omx_ws 소스나 설치 파일을 수정하거나 재빌드하지 않는다. 다른 워크스페이스라면:

```bash
CHESS_OMX_WS=/실제/omx_ws bash sim/start_robot.sh
```

화면에서 omx_f 로봇, 체스판, 32개 말이 함께 표시되는지 확인한다. 카메라도 동일 월드에 포함된다. Entity Tree에서 omx_f와 chessboard 존재 여부도 확인한다. 화면에 일부만 보이면 시점을 조절해 확인한다.

## 구성 방식

vendor launch는 world 인자 뒤에 .sdf를 붙이며 GZ_SIM_RESOURCE_PATH를 덮어쓴다. prepare_robot_world.py는 기존 sim/chess_world.sdf의 로컬 모델 include를 원시 도형 모델로 확장한 단일 SDF를 runs/robot_world/chess_robot_world.sdf에 생성한다. 따라서 별도 체스 모델 검색 경로 없이 기존 vendor 로봇 리소스 경로를 사용할 수 있다. 외부 mesh/리소스가 있는 모델은 조용히 잘못 생성하지 않고 오류로 중단한다.

world 인자에는 .sdf 확장자를 제외한 절대경로를 전달한다. 로봇은 vendor launch가 원점에 스폰하며, 체스판과 말 좌표·카메라 위치는 기존 장면과 동일하다. 이 배치는 기존 좌표를 유지하는 초기 배치이며 로봇 링크와 보드의 간섭/각 칸 도달 가능성을 검증한 배치는 아니다.

## 카메라 및 제어 확인

새 터미널에서:

```bash
source /opt/ros/jazzy/setup.bash
source ~/omx_ws/install/setup.bash
ros2 control list_controllers
```

arm_controller 및 joint_state_broadcaster가 active인지 확인한다.

카메라 브리지가 아직 없으면 별도 터미널에서 실행하고 유지한다. 같은 토픽의 브리지를 중복 시작할 필요는 없다.

```bash
source /opt/ros/jazzy/setup.bash
ros2 run ros_gz_bridge parameter_bridge '/chess/camera@sensor_msgs/msg/Image[gz.msgs.Image'
```

다른 터미널에서 한 프레임 확인:

```bash
cd ~/chess_robot_junseo
source /opt/ros/jazzy/setup.bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot.camera_vision --ros --expect-initial
```

로봇이 카메라 시야를 가리면 이 초기 검사에서 불일치가 나올 수 있다. 보정값을 바꾸기 전에 실제 원본 프레임부터 확인한다.

## 한계와 다음 단계

- 이 통합 실행 구성은 Python 테스트와 shell 문법 검사만 완료했으며 실제 Gazebo 실행은 사용자 PC에서 확인해야 한다.
- 전체 Python 테스트 20개 통과. 새 2개는 33개 include 확장, 총 35개 모델, 좌표·카메라·원본 파일 보존 및 외부 모델 거절을 확인한다.
- 기존 체스 말은 정적 모델이다. 아직 로봇으로 잡아 움직일 수 없다.
- camera_play는 여전히 말 직접 포즈 이동 방식이다. 로봇 장면이 추가됐다고 팔이 말을 옮기는 코드로 바뀌지 않는다.
- 다음은 로봇의 좌표계·관절 한계·엔드이펙터 위치를 확인한 뒤 보드 위 접근 경로를 만들고, 동적 말과 파지 방식을 구성하는 단계다.
