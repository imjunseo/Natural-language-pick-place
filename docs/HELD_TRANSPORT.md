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
bash sim/start_robot.sh --grasp-test --contact-diagnostics --gripper-effort-limit 0.1
```

`Configured and activated arm_controller`가 출력되면 다른 터미널에서 실행한다.

```bash
bash sim/move_e2_e4.sh
```

e2에서 두 손가락이 닫히는 축을 e4 이동 방향에 맞춘다. 파지·상승, 두 구간의 수평 운반, 내려놓기 순으로 실행하며, 어느 단계든 실패하면 다음 단계로 넘어가기 전에 종료한다. 각 단계의 결과는 `runs/grasp_probe.json`, `runs/carry_current.json`, `runs/place_current.json`에 기록된다. 다시 실행하려면 초기 e2 상태로 Gazebo를 새로 시작한다.

## 자연어 명령으로 실행

위와 같은 초기 Gazebo 시험 장면을 시작한 뒤 다른 WSL 터미널에서 실행한다.

```bash
source ~/chess_robot_venv/bin/activate
python -m chess_robot --backend gazebo-arm --command 'e2 폰을 e4로 옮겨'
```

`e2e4`도 입력할 수 있다. 현재 물리 팔 명령은 초기 배치의 e2 폰을 e4로 이동하는 한 수를 지원한다. Gazebo에서 하강, 분리, 팔 후퇴 후 안정성까지 확인하면 논리 보드에 이동을 반영하고 `runs/session.jsonl`에 기록한다. 검증 중 실패하면 기존 FEN을 기록하고 실행을 중단한다.
