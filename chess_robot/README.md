# 자연어 체스 로봇 (OMX-F, Gazebo + 실물)

터미널에 입력한 한국어 텍스트 명령으로 체스 기물을 집어 옮기는 프로그램. 규칙에 안 맞는 수는 이유를 알려 주고 다시 입력받는다.
체크 상태에서는 체크를 벗어나는 수만 받는다.

## 파일
| 파일 | 하는 일 |
|---|---|
| `chess_robot.py` | 실행 파일 (명령 입력 → 해석 → 규칙 판정 → 팔 동작) |
| `chess_parser.py` | 한국어 명령 해석 (키워드 규칙, 인터넷 필요 없음) |
| `llm_parser.py` | 키워드 해석에 실패한 텍스트를 선택적으로 처리 (Anthropic API / OpenAI 호환 / 로컬 Ollama) |
| `chess_rules.py` | 체스 규칙(python-chess), 잡기·캐슬링·앙파상·승격 동작 순서 |
| `omx_ik.py` | OMX-F 역기구학 (ROBOTIS URDF 치수 기준) |
| `motion.py` | 칸 좌표 → 팔 경로 (수직으로 내리고 올리기, 기물 위로 지나가기) |
| `arm_executor.py` | ROS 2 액션으로 팔·집게 실행 (`--dry-run` 이면 출력만) |
| `gz_world.py` | Gazebo 기물 추적·순간이동·생성 |
| `chess_vision.py` | 카메라: 마커로 판 위치 보정, 칸 읽기(빈칸/흰/검), 옮긴 뒤 확인, 사람 수 인식 |
| `make_chess.py` | 체스 월드 만들기 (판·종류별 기물 모양·ArUco 마커·1080p 카메라) |
| `b8_22/` | 이미 만들어 둔 8x8 월드 (칸 2.2 cm, 로봇 중심~판 6.5 cm). `chess_world.sdf` 로 Gazebo 실행 |
| `test_all.py` | ROS 없이 규칙·동작 점검 |
| `live_view.py` | 웹캠 실시간 화면 + 마커·칸 격자·W/B/. 겹쳐 보기 (로봇 없이) |
| `make_print.py` | 실제 인쇄용 PDF (A3 판 + 마커 + 로봇 자리, A4 기준 마커) → `chess_print.pdf` |
| `test_vision.py` | ROS 없이 비전 점검 (시뮬 카메라와 같은 장면을 직접 그려서 시험) |
| `make_wood.py` | 실물 나무판 설정 만들기 → `wood30/square_centers.json` (칸 3 cm, 로봇은 h열 옆) |
| `teach_board.py` | 실물 판 위치 가르치기: 팔을 칸 위에 직접 맞춰서 판 위치·회전·크기·높이 측정, 손목 기울기 보정, 잡힌 기물 놓을 자리 |
| `plane_vision.py` | 실물 판 비전: 빈 판 사진과 비교해 칸 상태 판정, 귀퉁이 8점(접이식 판 반쪽별) 보정, 조명 변화 보정 |
| `wood30/` | 실물 판 설정. `board_pose.json`, `camera_pose.json`, `vision_calib.json`, `empty_board.png`는 각 로봇·카메라에서 만들어지는 파일이라 저장소에 올리지 않음 |

## 팀원이 처음 쓸 때

1. 환경: [`docs/TEAM_ENVIRONMENT.md`](../docs/TEAM_ENVIRONMENT.md) 대로 Ubuntu 24.04 + ROS 2 Jazzy + `~/chess_robot_venv`(python-chess) 준비.
   실물 로봇까지 쓰려면 추가로 확인:
   ```bash
   ros2 pkg prefix open_manipulator_bringup        # ROBOTIS OMX 패키지 (없으면 ROBOTIS open_manipulator jazzy 설치 필요)
   python3 -c "import dynamixel_sdk; print('ok')"  # 없으면: sudo apt install ros-jazzy-dynamixel-sdk
   ```
2. 코드 받기 (저장소 문서 8번과 같은 위치):
   ```bash
   cd ~/projects && git clone https://github.com/imjunseo/Natural-language-pick-place.git   # 이미 있으면: git pull --ff-only
   ln -sfn ~/projects/Natural-language-pick-place/chess_robot ~/chess_robot                 # 아래 명령들이 ~/chess_robot 기준이라 바로가기
   cd ~/chess_robot && source ~/chess_robot_venv/bin/activate
   python3 test_all.py b8_22/square_centers.json      # 13 checks passed 가 나오면 준비 끝
   ```
3. 시뮬레이션만: 아래 "실행 (VM)". 실물 판: 맨 아래 "실물 나무판".
   **실물은 로봇·카메라마다 보정이 필요**: `teach_board.py`로 판 위치(+ `--grave-only`로 잡힌 기물 자리), 체스 프로그램 첫 실행 때 카메라 보정(빈 판 + 귀퉁이 8점). 이 결과 파일들은 저장소에 올리지 않음.

명령 해석기의 비교 평가는 [별도 시험 방법과 원본 결과](../docs/COMMAND_BASELINE.md)에서 재현할 수 있습니다.

## 판 배치
- 8x8, 칸 2.2 cm (판 17.6 cm). 로봇 중심에서 판 가까운 변까지 6.5 cm (로봇 베이스 앞 끝에서 약 0.5 cm).
- 로봇은 1행(백) 쪽 가운데. a열이 로봇 왼쪽, h열이 오른쪽.
- 잡힌 기물 보관 자리: 판 양옆, 로봇 가까운 쪽. 백 기물은 오른쪽(h열 쪽), 흑 기물은 왼쪽(a열 쪽).
- 7.5 cm로 띄우면 판 먼 구석에서 팔을 충분히 못 들어 올려서 6.5 cm로 정함.

## 실행 (VM)
터미널 1 — 체스 월드(판·기물·마커·카메라 포함)로 Gazebo 켜기:
```bash
ros2 launch open_manipulator_bringup omx_f_gazebo.launch.py world:=$HOME/chess_robot/b8_22/chess_world
```
(끝에 `.sdf` 는 안 붙임. 판·기물이 이미 들어 있어서 `--spawn` 필요 없음)

터미널 2 — 로봇이 보이면:
```bash
cd ~/chess_robot
source ~/chess_robot_venv/bin/activate
python3 test_all.py b8_22/square_centers.json        # 13 checks passed
python3 test_vision.py b8_22/square_centers.json     # 12 checks passed
python3 chess_robot.py --layout b8_22/square_centers.json
```
시작하면 팔을 뒤로 돌리고 사진을 찍어 판 위치를 재고(보정), 시작 배치로 색을 배운 뒤 명령을 받는다.
수를 둘 때마다 다시 찍어서 판 상태와 놓은 기물의 중심 오차를 확인한다. 인식 결과는 `vision_debug.jpg`.

예전처럼 빈 월드에서 하려면 `--spawn --camera none`.

## 명령 예시
```
e2 폰 e4로        e2에서 e4        e2e4
나이트 f3으로      퀸 d5로 옮겨      나이트로 d5 잡아
흑 퀸 d4로        (색을 말하면 차례 확인)
킹사이드 캐슬링 / 짧은 캐슬링 / O-O       퀸사이드 캐슬링 / 긴 캐슬링 / O-O-O
e7 폰 e8 퀸으로 승격
판 / 가능한 수 / 정리 / 새 게임 / 도움말 / 종료
확인 / 보정 / 학습 / 인식(사람이 손으로 둔 수 반영) / 클릭보정(마커가 안 보일 때 판 귀퉁이 4개 클릭)
```
갈 수 있는 기물이 둘 이상이면 번호로 되묻는다.

## LLM 해석 (선택)
키워드 규칙으로 못 알아들은 말("왼쪽 나이트 앞으로", "이투 이포", "킹 쪽 비숍 c4")만 LLM 에 보낸다.
LLM 은 말을 {piece, from, to ...} 로 바꾸기만 하고, 둘 수 있는 수인지는 똑같이 체스 규칙으로 검사한다.
LLM 이 해석한 수는 실행 전에 "이렇게 둘까요?" 로 한 번 묻는다 (`--llm-no-confirm` 으로 끌 수 있음).
```bash
export ANTHROPIC_API_KEY=sk-ant-...          # Anthropic API
# 또는 export OPENAI_API_KEY=sk-...           # OpenAI (기본 gpt-4o-mini)
# 또는 export LLM_BASE_URL=http://localhost:11434/v1 LLM_MODEL=qwen2.5:7b   # 로컬 Ollama
python3 chess_robot.py --layout b8_22/square_centers.json
```
`--llm always` 면 모든 명령을 LLM 으로, `--llm off` 면 안 씀. 키가 없으면 자동으로 꺼짐.
API 키는 코드나 깃허브에 넣지 말고 환경변수로만.

## 옵션
| 옵션 | 기본 | 설명 |
|---|---|---|
| `--dry-run` | | ROS 없이 계획만 출력 |
| `--carry teleport/physics` | teleport | 시뮬에서 기물 옮기는 방식 (아래) |
| `--jaw auto/diagonal/radial/각도` | auto | 집게 방향. auto = 칸마다 주변 기물이 낮고 먼 쪽으로 벌어지게 고름 |
| `--grip-open`, `--grip-close` | 0.35, 0.12 | 집게 값(rad). ROBOTIS SRDF 기준 open=1.0, close=0.0 |
| `--speed` | 0.06 | 그리퍼 끝 이동 속도 m/s |
| `--world` | 자동 | Gazebo world 이름 |
| `--camera auto/sim/usb/file/none` | auto | 카메라 입력. 실제 웹캠은 `--camera usb --cam-index 0` |
| `--hfov`, `--calib` | 78, 없음 | 실제 카메라 화각 / 캘리브레이션 JSON {K, dist, size} |
| `--no-verify` | | 수 둔 뒤 확인 생략 |

## 실제 카메라만 먼저 시험 (로봇 없이)
1. `chess_print.pdf` 1쪽을 A3 **실제 크기(100%)** 로 인쇄, 100 mm 선을 자로 확인. 2쪽(기준 마커)은 A4.
2. 웹캠을 판 위 약 55 cm 에서 아래를 보게 고정 (사진 위쪽 = 8행).
3. `python3 chess_robot.py --layout b8_22/square_centers.json --dry-run --camera usb --cam-index 0`
   팔은 안 움직이고 사진으로 보정·칸 읽기. 마커를 못 찾으면 귀퉁이 4개 클릭 보정으로 넘어감.

## 카메라 배치 (시뮬과 실제 같게)
- 판 중심 바로 위 55 cm, 아래를 보게. 사진 위쪽 = 판 먼 쪽(8행), 사진 왼쪽 = a열.
- ArUco DICT_4X4_50 마커. 마커 그림 위쪽이 판 먼 쪽을 향하게.
  - 판 마커 id 0~3 (2.5 cm): 판 네 귀퉁이 바깥 대각선. 판 종이에 같이 인쇄 → 칸 위치 찾기
  - 기준 마커 id 10~13 (3 cm): 로봇 기준 고정 위치에 책상에 붙임 (좌표는 `square_centers.json` 의 markers.robot)
    → 판이 몇 mm 밀리거나 돌아가도 칸 좌표 자동 보정. 없으면 판은 설정값 위치로 봄
- 판 색은 회청색/녹색 중간 밝기: 흰 기물과 흰 칸, 검은 기물과 검은 칸이 헷갈리지 않게.
- 조명이 크게 바뀌면 `학습`. 천천히 바뀌는 건 확인할 때마다 자동으로 따라감.
- 시뮬 보정 시험: `python3 make_chess.py --out b8_shift --board-shift 4,-3,1.5` 로 판을 일부러 밀어 둔 월드를 만들어 실행.

## 알아 둘 한계
- **teleport 모드:** 팔은 실제로 내려가서 집고 옮기는 동작을 다 하지만, 기물은 집게를 닫을 때 화면 밖으로 치웠다가 놓을 때 목적 칸에 나타난다. 이 Gazebo world는 물리 계산 간격이 5 ms라서 10 g짜리 작은 기물을 물리로 집으면 튀거나 미끄러질 가능성이 크기 때문. `--carry physics`로 실제 집기도 시험할 수 있다.
- **집게 값:** `--grip-open/--grip-close` 기본값은 추정값이다. 실제 집게 폭을 재고 Gazebo에서 보면서 맞춰야 한다.
- **관절 한계:** URDF에 ±2π로만 적혀 있어서, 실제 모터 한계는 검사하지 않는다 (도달 거리와 바닥 충돌만 검사).
- 기물이 쓰러지거나 밀리면 `정리`를 입력하면 판 상태대로 다시 놓인다. 시뮬에서는 카메라 확인이 틀리면 자동으로 정리 후 다시 확인.
- 비전은 기물 종류를 보지 않는다 (시작 배치 + 수 기록으로 앎). 칸마다 빈칸/흰/검만 구분.
- 실제 카메라: 화각을 모르면 `--hfov` 추정값을 쓰는데, 렌즈 왜곡까지 맞추려면 체커보드 캘리브레이션 결과를 `--calib` 로 주는 게 정확하다.
- 승격은 시뮬에서는 폰을 보관 자리로 옮기고 새 기물을 생성한다. 실제 로봇에서는 사람이 바꿔야 한다.

## 실물 나무판 (칸 3 cm, 로봇은 판 h열 옆)

자로 잴 필요 없이 팔로 직접 위치를 가르치고, 카메라는 빈 판 사진을 기준으로 쓴다.
작업 과정과 문제 해결 기록: [`docs/2026-12-10_실물_체스로봇_작업기록.md`](../docs/2026-12-10_실물_체스로봇_작업기록.md)

### 0. 연결 (VM)
- UTM USB 메뉴에서 **OpenRB-150**, **FHD Camera** 체크 → `ls /dev/ttyACM*`, `ls /dev/video*`
- 권한: `sudo chmod 666 /dev/ttyACM0` (한 번만: `sudo usermod -aG dialout $USER` 후 재부팅)
- 모터 확인 (launch 끈 상태): `python3 tools/dxl_check.py` → 6개(ID 11~16) 응답 + 에러코드 0 (ID 11~13 XL430 12V, ID 14~16 XL330 6V)
  - 응답 없는 모터: `python3 tools/dxl_scan.py` (ID·모델 스캔), 에러 해제: `python3 tools/dxl_reboot.py 14 15 16`

### 1. 로봇 실행 (터미널 1, 켜 두기)
`ros2 launch open_manipulator_bringup omx_f.launch.py port_name:=/dev/ttyACM0`

### 2. 판 위치 가르치기 (터미널 2, 처음 한 번 / 판이나 로봇을 옮겼을 때) — 판은 비우고
`python3 teach_board.py --squares e2 h1 e1 h3 e6 g5 h8 e8 g7`
- 키: `w/s` 8랭크/1랭크 쪽, `a/d` a열/h열 쪽, `r/f` 위/아래, `1 2 3 4` = 1/5/10/30 mm, `[ ]` 손목(14번) 기울기 1도, `ok` 기록, `q` 건너뛰기
- 첫 칸에서 `[ ]`로 그리퍼를 수직으로 세운 뒤, 칸마다 **기물을 집을 높이(기물 목 아래 정도)로 모두 같은 높이**에서 칸 가운데를 맞추고 `ok`
- 기본 집는 높이 `grasp_h_m = -0.006`(기준점보다 6 mm 아래)은 이 높이로 가르친 값에 맞춰 정한 것이다. 판 바닥에 닿게 가르치면 집게가 판을 누르므로 `--grasp-h`를 0 이상으로 올려야 한다.
- 3칸 이상이면 회전·이동·**크기**까지 맞추고, 칸마다 남는 오차는 가까운 기준 칸으로 보간해서 보정
- 잡힌 기물 놓을 자리만 다시: `python3 teach_board.py --grave-only` (판 밖 책상 위, 로봇에서 너무 가깝지 않게)

### 3. 체스 프로그램 (카메라 사용)
`python3 chess_robot.py --layout wood30/square_centers.json --no-gz --camera usb --cam-index 0`
(편하게: `alias chess='cd ~/chess_robot && source ~/chess_robot_venv/bin/activate && python3 chess_robot.py --layout wood30/square_centers.json --no-gz --camera none'` 후 `chess --camera usb --cam-index 0`)
- **카메라 보정(처음 한 번):** 빈 판 찍기 → 귀퉁이 8점 클릭 `a1 → h1 → h4 → a4 → a5 → h5 → h8 → a8` (h4/a4/h5/a5는 판이 접히는 선) → 시작 배치 찍기. 다음부터는 엔터.
- 켤 때 판을 **시작 배치**로 두면 흰/검 밝기 기준을 자동으로 다시 배움
- 수마다 이동 전 출발·도착 칸을 확인한다. 예상 상태와 다르면 기본 동작은 정지이며, 사용자가 명시적으로 승인하면 진행한다. 이동 후 불일치 시 `r`로 재촬영, `u`로 수 기록 취소, 엔터로 계속 진행한다. 취소 시 실제 기물은 사람이 원위치시킨다.
- 닿지 않는 칸(지금 배치에서 a~c열 등)이 들어가는 수는 거절. 시작할 때 닿는 칸 지도 출력, `닿는 칸`으로 다시 보기
- 잡힌 기물: 가르친 책상 위 자리에 4 cm 간격으로 로봇이 놓음 (못 가면 사람이 치우라고 안내)
- 기본값(`wood30/square_centers.json`): 집게 벌림 0.45, 닫음 0.0, 집는 높이 기준점 −6 mm, 집게 여닫는 시간 1초(`--grip-time`)
- 명령: `위치 e2` (팔을 그 칸 기물 머리 위로 보내 위치 확인), `되돌리기`, `보정`, `학습`, `닿는 칸`
- 잡기 말: `흑 나이트로 흰 폰 잡아`, `폰을 나이트로 잡아`, `흰 폰 잡아` 처럼 칸 이름 없이도 됨
- 카메라 없이: `--camera none` → 수마다 "제대로 옮겨졌나요?"를 사람에게 물어봄
- 시험 중 기능: `--locate` (카메라로 기물 실제 위치를 찾아 그 위치로 집기, 아직 정확도 부족해서 기본 끔)
