# 기준 파지 복원 후 상승 시간 비교

## 관측 결과와 현재 목표

원본 메시/벤더 위치 제어/파지 TCP 15mm/닫기 0.10rad로 되돌린 시험에서
5mm 상승·3초 유지는 재현됐다. 다음 상승에서 20도 이상 기울어 중단했고,
정지 후 시간이 지나자 폰이 떨어졌다고 사용자가 보고했다.
현재는 **부분 상승 성공, 유지 불안정** 상태다. 운반 성공은 아니다.

이 브랜치는 eee025eb214d9451551706ecdfb2b3f414840f96에서 시작한다.
flat-pad, 토크 제한 패치, 독립 모터, 새 PID, async 설정 변경을 포함하지 않는다.
원본 기준은 `junseo-grasp-baseline`, 토크 실험은 `junseo-simulation`에 보존한다.

## 이번 비교에서 바뀌는 동작

기존 계획은 작은 상승에도 최소 8 시뮬레이션 초를 사용한다. 새 옵션은 **잡은 뒤
상승 구간의 최소 시간만** 낮춘다. 잡기 전 경로, 파지 높이, 열기/닫기 각도,
닫기 안정화, 마찰, 질량, 그리퍼 메시, 제어 방식은 그대로다.

- `--lift-min-seconds 2`: 상승 최소 시간을 2초로 선택한다. 기존 기본값은 8초다.
- 속도 계획 상한은 기존 0.25rad/s 이내를 유지한다. 큐빅 궤적의 가속도는
  추가로 0.5rad/s² 이내가 되도록 필요한 시간을 계산한다.
- `--stop-height 0.075`: TCP 75mm에서 끝낸다. 기존 기본값 120mm는 그대로다.
  작은 5mm 시험 상승과 TCP 50mm 단계를 건너뛰지 않는다.
- **각 높이에서 3초 유지, 기울기 20도, 옆밀림 8mm, 예상 상승 오차 4mm 검사는 유지한다.**

이는 시간 노출과 불필요한 추가 상승의 영향을 확인하는 비교다. 빨리 옮기면
떨어지지 않을 것이라는 보장은 없다. 여전히 미끄러지면 파지 유지 문제는 남아 있다.
원래의 긴 시간 경로와 비교할 때는 종료 높이도 동일하게 설정해야 한다:

```bash
# 같은 75mm 목표에서 기존 시간
python -m chess_robot.grasp_probe --close-angle 0.10 --lift-min-seconds 8 --stop-height 0.075 --execute
# 장면 초기화 후, 시간만 줄인 조건
python -m chess_robot.grasp_probe --close-angle 0.10 --lift-min-seconds 2 --stop-height 0.075 --execute
```

## 운반 높이 판정의 범위

현재 자산은 폰 높이25mm, 왕 높이45mm, 보드 윗면 z=5mm다.
최고 기물 윗면은 월드 z=50mm다. TCP 높이와 물체 하단 높이는 다르다.
초기 폰 원점5mm와 파지 TCP15mm의 차이가10mm이므로 TCP50mm에서는
이상적인 수직 폰 하단도 약40mm다. 다른 높은 기물 위를 지나갈 수 있는 높이가 아니다.

TCP75mm에서 수직 폰 원점의 예상 높이는65mm다. 실제 폰 pose와 원통 치수를
이용해 기울어진 원통의 최저점을 계산하고, 자산의 최고 기물 윗면보다10mm 이상
높아야 수직 여유 높이 검사를 통과한다. 단순 TCP 좌표로 성공 처리하지 않는다.

**현재 장면에는 e2 폰 하나만 있다.** 이 검사는 자산 높이에 대한 수직 여유이며,
다른 기물과의 실제 충돌, 그리퍼/팔 메시 충돌, 옆으로 운반하는 경로의 충돌을
검증한 것이 아니다. 이 단계에서는 e4 이동을 아직 수행하지 않는다.

## 실행

기존 Gazebo launch를 Ctrl+C로 종료한 뒤:

```bash
cd ~/chess_robot_junseo
git fetch origin
git switch junseo-grasp-recovery
bash sim/start_robot.sh --grasp-test
```

다른 터미널:

```bash
cd ~/chess_robot_junseo
source /opt/ros/jazzy/setup.bash
source ~/omx_ws/install/setup.bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot.grasp_probe --close-angle 0.10 --lift-min-seconds 2 --stop-height 0.075 --execute
```

실패 후에는 장면을 초기화한다. `runs/grasp_probe.json`과 시각별 보존본에
선택한 시간/종료 높이, 관절 계획, 폰 pose 및 실패 이유를 저장한다.
기울기 제한을 넘어 멈추거나 유지 실패가 나면 운반 단계로 진행하지 않는다.
최종 높이에서3초 유지 및 수직 여유를 통과한 뒤 같은 조건의 반복성을 확인하고,
다음 단계로 수평 이동/내려놓기를 검토한다.

## 검증

새 비교 옵션과 기하 검사 등을 포함한 오프라인 테스트15개 통과.
기본 경로/시간 유지, 잡은 뒤 구간만 시간 변경, 목표 관절 유지, 속도/가속도 상한,
종료 높이와 작은 시험 상승 보존, 잘못된 입력 거절, 실제 기울기를 반영한 원통 하단,
왕을 포함한 최대 자산 높이, 기존 낙하/기울기 차단을 검사했다.
업로드된 실제 OMX-F URDF로 계획을 계산했을 때 상승20→50→75mm 구간은
각2초다. Python 문법 검사 통과. ROS/Gazebo에서 이 비교 옵션은 아직 실행하지 못했다.
