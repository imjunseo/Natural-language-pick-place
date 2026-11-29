# 동적 폰 파지 시험 — 낮춘 파지점과 물체 위치 확인

## 첫 시험에서 확인된 내용

사용자 PC에서 TCP 하강/상승은 완료했지만 폰이 바닥에 남았다. 닫기 목표0.10rad에 대해 실제 양쪽 각도는 +0.16345/-0.17427rad였다. 접촉 가능성을 보여주지만 폰 접촉이나 유지 성공을 확정하는 값은 아니다. 파지점이 얕았을 가능성을 검증하기 위해 높이를 낮추고 물체 자체 위치를 관측한다. 마찰이나 질량을 임의 변경하거나 물체를 강제 부착하지 않는다.

## 반드시 장면 재시작

이 업데이트는 폰에 PosePublisher 센서를 추가하므로 코드만 다시 실행하면 안 된다. 기존 Gazebo launch 터미널에서 Ctrl+C 후:

```bash
cd ~/chess_robot_junseo
git pull --ff-only
bash sim/start_robot.sh --grasp-test
```

이 장면은 chess_grasp_test라는 세계에 로봇·보드·카메라·e2의 동적 백 폰 하나를 둔다. 기본 `bash sim/start_robot.sh`는 기존 정적32말 장면이다. 동시에 여러 Gazebo를 실행하지 않는다.

## 실행

새 터미널:

```bash
cd ~/chess_robot_junseo
source /opt/ros/jazzy/setup.bash
source ~/omx_ws/install/setup.bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot.grasp_probe --execute
```

계산만 보려면 --execute를 생략한다.

동작:

1. e2 위 TCP 높이0.12m로 접근.
2. 그리퍼 열기 목표0.25rad.
3. TCP 높이0.08→0.05→**0.015m**로 하강. 이전0.0225m보다7.5mm 낮다.
4. 닫기 목표0.10rad로 접촉 시도. 물체에 걸리면 목표각에 도달하지 않아도 된다.
5. **TCP를5mm만 들어 올려0.020m에서 정지.** 폰의 실제 높이가 기준보다3mm 이상 올랐고, 예상 상승량5mm와4mm 이내로 일치하며, 옆밀림8mm 이내·기울기20도 이내인지3초의 시뮬레이션 시간 동안 검사.
6. 통과하면0.05→0.08→0.12m로 상승. 각 높이에서도 폰의 예상 상승량과 유지 여부를 검사한다.

실패하면 `폰 들기/유지 실패: 예상 상승 ..., 실제 ...`를 출력하고 중단한다. 그리퍼는 자동으로 열지 않는다. 이 실패 기록과 접촉 모습을 확인해서 다음 파라미터를 조정한다.

완료 메시지는 `폰 모델 좌표 기준으로 상승·유지 확인 완료`다. 자동 판정은 **Gazebo 모델 위치를 이용한 시뮬레이터 정답값** 기반이며 카메라 비전이나 접촉력 검증이 아니다. 화면에서도 폰이 손가락 사이에 들려 있는지 확인한다. 현재 수정본의 실제 ROS/Gazebo 파지 결과는 아직 검증 전이다.

해제만 실행하려면 (현재 위치에서 물체가 떨어질 수 있음):

```bash
python -m chess_robot.grasp_probe --release --execute
```

## 물체 위치 관측

동적 폰에 추가한 `gz::sim::systems::PosePublisher`는 모델 pose만 `/chess/grasp_pawn_pose`로20Hz 발행한다. 링크/visual/collision/sensor pose는 발행하지 않는다. 루트 모델의 pose는 부모 월드 기준이다.

`object_feedback.py`가 ros_gz_bridge 자식 프로세스를 시작해 gz.msgs.Pose를 geometry_msgs/msg/PoseStamped로 읽기 전용 변환한다. 별도의 수동 브리지는 필요 없다. 기존 카메라 브리지를 켜둬도 된다. 이 프로세스는 시험 종료 시 정리한다. 폰 pose를 받지 못하면 팔을 움직이기 전에 중단하며 `runs/grasp_pose_bridge.log`를 확인한다.

시작 시 폰이 초기 e2의 x/y 위치3mm 이내, 모델 원점 z=0.005m에서3mm 이내인지 확인한다. 값이 없거나 다른 프레임이면 추측해서 진행하지 않는다. 그리퍼가 닫힐 때와 각 상승 단계의 물체 위치 및 그리퍼 각도도 기록한다.

## 좌표와 한계

- 목표 프레임은 URDF end_effector_link다. 실제 접촉점 보정은 아직 실험 중이다.
- 높이는 월드 기준. 보드 윗면0.005m, 폰 높이0.025m, 파지TCP0.015m다.
- 팔 위치는 예정된 이동 시간이 지난 뒤 관절 오차0.005rad·TCP 오차0.7mm·방향 오차 기준을 만족하는 연속3샘플을 확인한다.
- URDF 한계와 링크 중심선 검사만 수행한다. 마지막 tool 구간에 한해 e2 중심30mm 이내·월드 z≥10mm에서65mm 높이 제한 예외를 허용한다. 메시/자기 충돌 계획은 아니다.
- 힘·토크 기반 파지 제어, 실제 웹캠 검증, 실장비 전환은 아직 구현하지 않았다.
- set_pose, 강제 고정/부착이나 물체를 따라 이동시키는 코드를 사용하지 않는다.

최근 기록은 runs/grasp_probe.json, 실행별 보존본은 runs/grasp_probe_시각.json이다. runs/grasp_pose_bridge.log는 추가 기록된다. 실패 후 장면을 재시작해서 폰을 초기 위치로 복원한다.

## 코드 검증

전체 Python 테스트37개 통과. 물리 파지 결과를 뜻하지 않는다. 새5개는 실제 물체 상승 필요, 큰 상승 후 미끄러짐 거절, 옆밀림·기울어짐 거절, 잘못된 좌표/회전 거절, world 부모 프레임 검사를 확인한다. 기존 동적 폰 생성 테스트는 PosePublisher 토픽과 모델 전용 발행 설정도 확인한다. 새5mm 접근 단계는 실제 URDF의 오프라인 IK/FK와 중심선 조건을 통과했다. ROS 브리지·센서 플러그인·실제 접촉은 사용자 PC에서 추가 확인해야 한다.

공식 인터페이스 참고: [Gazebo PosePublisher 소스](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/pose_publisher/PosePublisher.cc), [ROS–Gazebo PoseStamped 변환](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/src/convert/geometry_msgs.cpp).
