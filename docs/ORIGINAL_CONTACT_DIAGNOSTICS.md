# 원본 그리퍼 접촉 진단

이 변경은 기울기 해결 패치가 아니라 원인 확인용 계측이다.
높이15mm/17.5mm 모두 회전이 커져 중단된 뒤, 같은 원본 메시와 벤더 위치 제어에서
실제 접촉점과 힘을 확인한다. 패드, 충돌 형상, 마찰, 질량, 토크 상한, PID,
is_async, 경로, 유지 시간, 기울기 제한을 바꾸지 않는다.

## 수집 값

- 양쪽 손가락 및 보드와의 접촉 이름/ID, 모든 접촉점 좌표/법선/침투 깊이.
- 각 접촉점 body1 힘/토크 원시 값과, 충돌쌍 순서를 고려한 폰에 가해지는 힘의 합.
- 원통 모델 중심에 대한 힘의 모멘트 합: sum((contact-center) cross force).
  이 값은 별도의 직접 접촉 토크를 포함한 총 외부 모멘트가 아니다.
- 폰 pose, TCP, 팔/손가락 각도, 단계, 센서 시각 및 수신 시각.
- pose 수신 경과 시간이0.1 시뮬레이션 초를 넘으면 그 pose로 모멘트를 계산하지 않는다.

좌표는 Gazebo Physics가 제공하는 world 접촉 좌표/벡터다. 센서 frame 문자열도
원시대로 저장한다. 자세와 접촉은 서로 다른 ROS 스트림이므로 동시 측정이 아니며,
모멘트는 현재 균일 원통 모델 중심을 이용한 추정이다. 다른 엔진/모델로 옮기면
좌표와 관성 중심 가정을 재확인해야 한다. 접촉점 수와 힘 수가 다르거나
충돌 이름으로 폰 방향을 알 수 없으면 모멘트/힘을0으로 대체하지 않고 null로 남긴다.

최대20Hz의 시뮬레이션 수신 시각 기준으로 JSONL을 저장한다. ROS 수신 큐는1개로
제한해 오래된 접촉 메시지가 쌓이는 것을 줄인다. 계측은 CPU/디스크 부하를 추가하며
물리 실행 결과의 완전 동일성을 보장하지는 않는다.

## 실행

기존 Gazebo launch를 Ctrl+C로 종료한다.

```bash
cd ~/chess_robot_junseo
git pull --ff-only
bash sim/start_robot.sh --grasp-test --contact-diagnostics
```

다른 터미널:

```bash
cd ~/chess_robot_junseo
bash sim/probe_grasp_contacts.sh
```

probe 스크립트는 ROS/OMX/가상환경을 불러오고 Python 문법·전체 단위 검사를
먼저 실행한다. 검사 실패 시 팔 명령 단계로 진행하지 않는다.
시험 조건은 가장 최근 실행과 같은 파지17.5mm/닫기0.10rad/상승 최소2초/종료TCP75mm다.
20도 기울기 제한과3초 유지 검사는 그대로다.

실행 중 URDF에서 원본 link6/7 메시, 첫 손가락 position 인터페이스와 두 번째
손가락 mimic을 확인한다. 평면 패드나 독립 effort 실험 모델이면 시작을 거절한다.
초기 폰-보드 접촉이 수신되지 않거나 충돌 이름이 없으면 팔을 움직이기 전에 중단한다.

닫기, 유지 후, 중단 시 접촉 요약을 출력한다. 접촉점 평균 위치는 기하학적 평균이며
힘 가중 평균이 아니다. 상세 기록은 runs/original_contacts_시각.jsonl,
단계별 요약과 파일 경로는 runs/grasp_probe.json에 저장된다.

진단 없이 기존 시험을 하려면 기존 startup 명령과 probe 명령을 사용하면 된다.
새 world 센서도 --contact-diagnostics를 선택했을 때만 추가한다.

## 확인할 내용

1. 폰 옆면을 양쪽에서 잡는지, 모서리나 좁은 높이에 접촉이 몰리는지.
2. 폰이 로봇 쪽으로 기울 때 어느 접촉의 위치/법선/모멘트가 변하는지.
3. 유지 중 한쪽 접촉이 사라지는지, 양쪽 접촉은 남지만 돌아가는지.

이 기록으로 파지점/접촉 형상의 수정 근거를 먼저 확보한다.
기울기 임계값을 높이거나 가짜 부착으로 성공 처리하지 않는다.

## 검증 상태

개발 실행 환경이 사용 불가라 이 변경의 Python 테스트 및 ROS/Gazebo 실행을
수행하지 못했다. 새7개 테스트는 힘 부호, 회전 중심, 모멘트, 누락/비유한 값,
센서의 선택적 추가 및 물성 보존, 원본 메시 확인을 검사하도록 작성했다.
실행 스크립트의 사용자 PC 검사 결과를 확인해야 한다. 이전 테스트 통과 수는
이번 변경의 통과 결과를 뜻하지 않는다.

인터페이스 근거:
[Contact 메시지](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_interfaces/msg/Contact.msg),
[Contacts 메시지](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_interfaces/msg/Contacts.msg),
[Gazebo Physics 접촉 메시지 생성](https://github.com/gazebosim/gz-sim/blob/gz-sim8/src/systems/physics/Physics.cc).
