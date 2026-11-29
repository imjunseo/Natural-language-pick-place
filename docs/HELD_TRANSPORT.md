# 파지 유지 수평 운반

`carry_current`은 이미 파지·상승·정지 유지가 확인된 폰을 **열지 않은 채** `e2`에서 `e4`로 수평 이동하는 분리된 시험이다.

실행 전 조건은 다음과 같다.

- `bash sim/start_robot.sh --grasp-test --contact-diagnostics --gripper-effort-limit 0.06`으로 원본 메시 장면을 시작했다.
- `grasp_probe`에서 폰을 들었고 `inspect_current_hold.sh`가 통과했다.

```bash
bash sim/carry_current.sh
```

수행 내용은 출발 위치 확인, 3초 파지 유지 검사, 현재 측정 TCP 높이를 유지한 두 개의 수평 운반 구간, 각 구간 뒤 3초 유지 검사, 도착 후 5초 유지 검사, e4 중심 오차 확인이다. 한 번에 큰 관절 궤적을 보내지 않아 수평 가속도를 낮추며, 어느 구간에서 파지가 무너졌는지도 기록한다. 그리퍼 열기나 하강 명령은 전혀 보내지 않는다.

성공은 `held-transport-verified`이며, **e4 위에서 잡고 있는 상태까지만** 뜻한다. 내려놓기와 그 뒤의 안정성은 다음 별도 단계에서 검증한다.
