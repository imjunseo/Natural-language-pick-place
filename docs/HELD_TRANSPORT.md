# 파지 유지 수평 운반

`carry_current`은 이미 파지·상승·정지 유지가 확인된 폰을 **열지 않은 채** `e2`에서 `e4`로 수평 이동하는 분리된 시험이다.

실행 전 조건은 다음과 같다.

- `bash sim/start_robot.sh --grasp-test --contact-diagnostics --gripper-effort-limit 0.06`으로 원본 메시 장면을 시작했다.
- `grasp_probe`에서 폰을 들었고 `inspect_current_hold.sh`가 통과했다.

```bash
bash sim/carry_current.sh
```

수행 내용은 출발 위치 확인, 3초 파지 유지 검사, 현재 측정 TCP 높이를 유지한 두 개의 수평 운반 구간, 각 구간 뒤 3초 유지 검사, 도착 후 5초 유지 검사, e4 중심 오차 확인이다. 팔이 수평으로 움직일 때 손가락 방향을 유지하고, 측정한 폰 중심의 오프셋을 도착 목표에 반영한다. 팔 끝이 일정한 높이의 직선을 따라가도록 중간 관절 목표를 계산하고 약 1mm/s 이하로 이동한다. 이동 중에도 폰 기울기, 그리퍼 기준 미끄러짐, 양쪽 손가락 접촉과 보드 여유 높이를 검사한다. 검사에 실패하면 해당 구간의 위치에서 팔을 정지시키고 로그를 남긴다. 그리퍼 열기나 하강 명령은 전혀 보내지 않는다.

성공은 `held-transport-verified`이며, **e4 위에서 잡고 있는 상태까지만** 뜻한다. 내려놓기와 그 뒤의 안정성은 다음 별도 단계에서 검증한다.

## e4 내려놓기

운반이 성공하고 e4 위에서 폰을 잡고 있는 상태에서 같은 Gazebo 세션으로 실행한다.

```bash
bash sim/place_current.sh
```

폰을 잡은 채 수직으로 내리고, 폰 하단을 보드 위 약 2mm까지 내린다. 팔 끝 높이는 11mm 이상 유지하고, 실제 폰 하단 간격이 6mm 미만일 때 그리퍼를 연다. 보드 접촉과 손가락 분리를 확인한 뒤 팔을 수직으로 올린다. e4 중심 오차 4mm 이내와 기울기 5도 이내를 3초간 확인하면 `placement-verified`를 기록한다. 실행 결과는 `runs/place_current.json`에 저장된다.

## 파지부터 내려놓기까지 한 번에 실행

초기 상태의 테스트 장면을 별도 WSL 터미널에서 시작한다.

```bash
bash sim/start_robot.sh --grasp-test --contact-diagnostics --gripper-effort-limit 0.15
```

`Configured and activated arm_controller`가 출력되면 다른 터미널에서 실행한다.

```bash
bash sim/move_e2_e4.sh
```

e2에서 두 손가락이 닫히는 축을 운반 방향에 맞춘다. 통합 실행에서는 중간 상승에서 연속 피드백을 확인하고 운반 중간의 정지 대기를 생략한다. e3 운반은 한 구간으로 연속 이동한다. 통합 실행의 수평 운반 속도 상한은 전체 기물 모드에서 6mm/s, 그 외에는 1.25mm/s이며, 빈 팔의 이동은 파지 직전까지 더 빠르게 하고, 그리퍼 개폐 명령은 0.85초로 설정한다. 운반 전후와 하강 전에는 고정 시간 대신 새로운 접촉·위치 샘플을 확인한다. 통합 실행에서는 최종 상승과 내려놓은 뒤 팔이 물러난 시점에도 최신 피드백으로 상태를 확인한다. 폰을 든 수직 하강은 5mm/s를 유지하며 이동 중 접촉과 미끄러짐을 감시한다. --no-camera는 가상 카메라 영상만 끄며 Gazebo 화면과 접촉 검사는 유지된다. 개별 진단 명령은 기존 유지 검사 시간을 사용한다. 파지·상승, 수평 운반, 내려놓기 순으로 실행하며, 어느 단계든 실패하면 다음 단계로 넘어가기 전에 종료한다. 각 단계의 결과는 `runs/grasp_probe.json`, `runs/carry_current.json`, `runs/place_current.json`에 기록된다. 다시 실행하려면 초기 e2 상태로 Gazebo를 새로 시작한다.

## 자연어 명령으로 실행

위와 같은 초기 Gazebo 시험 장면을 시작한 뒤 다른 WSL 터미널에서 실행한다.

```bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot --backend gazebo-arm --command 'e2 폰을 e4로 옮겨'
```

`e2e4`도 입력할 수 있다. 현재 물리 팔 명령은 초기 배치의 e2 폰을 e3 또는 e4로 옮기는 한 수를 지원한다. e3 예시는 `e2 폰을 e3로 옮겨`다. Gazebo에서 하강, 분리, 팔 후퇴 후 안정성까지 확인하면 논리 보드에 이동을 반영하고 `runs/session.jsonl`에 기록한다. 검증 중 실패하면 기존 FEN을 기록하고 실행을 중단한다.


## 가상 카메라 검증

위 명령으로 카메라가 켜진 초기 시험 장면을 시작한다. 카메라 브리지는 함께 시작한다.
ROS 환경이 로드된 WSL 터미널에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot --backend gazebo-arm --camera-verify --command 'e2 폰을 e3로 옮겨'
```

이동 전에는 e2, 이동 후에는 명령에 지정된 칸에서 흰 폰을 확인한다.
팔이 보드를 가리지 않도록 내려놓은 뒤 옆으로 이동한다.
Gazebo 접촉·안정성 검사와 영상 검사가 모두 통과해야 논리 보드를 갱신한다.
현재 영상 검사는 동적 흰 폰 하나가 있는 640×640 Gazebo 시험 장면을 대상으로 한다.


## 같은 장면에서 백·흑·백 세 수 실행

별도 시험 배치의 백 e2 폰과 흑 d4 폰만 Gazebo에 둔다. 체스 규칙 검사용 FEN에는 양쪽 킹이 포함된다.

```bash
bash sim/start_robot.sh --two-pawn-test --contact-diagnostics --gripper-effort-limit 0.15
```

다른 WSL 터미널에서 실행한다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot --backend gazebo-arm --two-pawn-test --camera-verify \
  --command '백 e2 폰을 e3로 옮겨' \
  --command '흑 d4 폰을 d3로 옮겨' \
  --command '백 e3 폰을 e4로 옮겨'
```

앞선 수의 내려놓기가 확인된 뒤 같은 장면에서 다음 수를 시작한다. 세 번째 수는 처음 e2에서 출발한 흰 폰을 e3에서 다시 집는다. 세 수 모두 Gazebo 접촉과 위치를 검증한다. 카메라 검증을 켜면 백 폰의 위치도 확인하고, 흑 차례에는 팔을 같은 위치로 물린 전후 영상에서 d4의 어두운 픽셀 감소와 d3의 증가를 함께 확인한다. 영상 검증에 실패한 수는 논리 보드에 반영하지 않는다.

## M-210 전체 배치 접근 시험

[미보드 M-210](https://miboard.co.kr/shop/view/yrygqzhgkawr)의 외곽은 290 × 285mm다. 격자는 한 칸 30mm, 전체 240 × 240mm로 가정한다. 로봇은 a파일 쪽 중앙에 놓고, 베이스 기준점에서 보드 외곽까지 62mm를 둔다. 기물의 충돌 메시와 질량은 시뮬레이션 값을 사용한다.

데모에서는 a~e파일에서 수를 고른다. f~h파일은 표준 95mm 접근 자세 기준으로 범위 밖이다. 체스 규칙 검사는 64칸 모두에 적용하며 데모 경로 검사는 Gazebo의 물리 이동에만 적용한다. 로봇 모델을 생성한 후 `python -m chess_robot.demo_reach`로 칸별 도달 범위를 다시 계산할 수 있다.

탑뷰 카메라와 ROS 영상 브리지는 장면과 함께 시작한다. Gazebo 화면은 체스판을 가까이 보여주는 시점으로 열고, 팔은 탑뷰를 가리지 않는 촬영 자세에서 시작한다.

```bash
cd ~/chess_robot_junseo
bash sim/start_robot.sh --full-board-test
```

다른 WSL 터미널에서 120mm 높이의 접근을 실행한다.

```bash
cd ~/chess_robot_junseo
source /opt/ros/jazzy/setup.bash
source ~/omx_ws/install/setup.bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot.arm_approach --full-board-test --urdf runs/original_limited_robot.urdf --square d4 --execute
```

`--square`로 접근할 칸을 바꿀 수 있다. `--execute`를 빼면 경로 계산만 수행한다.
이 단계는 전체 배치 위에서 팔이 접근하는 시험이다. 기물 파지와 메시 충돌 검증은 별도 단계다.

## M-210 전체 배치에서 e2 → e4

기물 32개를 초기 배치로 두고 e2 백 폰을 동적 모델로 설정한다.
다른 기물은 자기 칸 중심의 고정 충돌체다. e2에서 그리퍼를 0.16rad로 열고 22mm 높이로 내려와 닫기 목표 0.065rad를 보낸다. 손가락 접촉과 대상 기물 상승을 확인한 뒤 수평 운반한다.

```bash
cd ~/chess_robot_junseo
bash sim/start_robot.sh --full-board-test --contact-diagnostics --gripper-effort-limit 0.15
```

다른 WSL 터미널에서 통합 명령을 실행한다.

```bash
cd ~/chess_robot_junseo
source /opt/ros/jazzy/setup.bash
source ~/omx_ws/install/setup.bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot --backend gazebo-arm --full-board-test --command 'e2 폰을 e4로 옮겨'
```

팔을 같은 위치에 둔 전후 영상에서 출발·도착 칸의 흰색 픽셀 변화와 나머지 칸의 색상 점수를 비교한다.
접촉·위치·영상 검사가 통과해야 논리 보드를 갱신한다. 이 시험은 초기 배치에서 e2 → e4 한 수를 지원한다.

전체 배치 통합 실행은 파지 성공 후 TCP를 90mm로 올린 뒤 수평 운반을 시작한다. 실제 폰 하단이 가장 높은 기물보다 10mm 이상 높은지 확인한다.

## 다른 M-210 데모 수

각 장면은 새 Gazebo에서 시작한다. 특수 수와 기물별 시험은 `bash sim/start_robot.sh --feature-test 이름`으로 장면을 열고, 이동 명령에 같은 `--feature-test 이름`을 붙인다. GUI 없이 물리와 카메라를 검증할 때는 Gazebo 실행 명령에 `--headless`를 추가한다.

| 장면 | 명령 |
| --- | --- |
| `rook` | `Rd5` |
| `knight` | `Ne6` |
| `bishop` | `Be5` |
| `queen` | `Qd5` |
| `king` | `Kd5` |
| `castle` | `O-O-O` |
| `en-passant` | `exd6` |
| `promote-queen`, `promote-rook`, `promote-bishop`, `promote-knight` | 각각 `e8=Q`, `e8=R`, `e8=B`, `e8=N` |

일반 잡기는 두 명령에서 모두 `--pawn-capture-test`를 사용하고 `exd5`를 입력한다. 먼저 흑 폰을 수거 트레이로 옮긴 뒤 백 폰을 d5에 놓는다.
