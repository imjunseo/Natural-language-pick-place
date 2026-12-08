#!/usr/bin/env bash
# Reuse the vendor launch already validated on the user's OMX workspace.
set -eo pipefail
CHESS_PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
CHESS_OMX_WORKSPACE="${CHESS_OMX_WS:-$HOME/omx_ws}"
if [[ ! -f /opt/ros/jazzy/setup.bash || ! -f "$CHESS_OMX_WORKSPACE/install/setup.bash" ]]; then
    echo 'ROS Jazzy 또는 omx_ws/install/setup.bash가 없습니다. CHESS_OMX_WS로 워크스페이스를 지정할 수 있습니다.' >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$CHESS_OMX_WORKSPACE/install/setup.bash"
cd "$CHESS_PROJECT_ROOT"
CHESS_PREP_ARGS=()
CHESS_CAMERA=true
CHESS_FULL_BOARD=false
CHESS_GRASP_TEST=false
CHESS_CONTACT_DIAGNOSTICS=false
CHESS_EFFORT_LIMIT=''
CHESS_FEATURE_TEST=''
CHESS_HEADLESS=false
while [[ "$#" -gt 0 ]]; do
    CHESS_OPTION="$1"
    case "$CHESS_OPTION" in
        --feature-test)
            if [[ "$#" -lt 2 ]]; then echo '--feature-test 이름을 지정하세요.' >&2; exit 1; fi
            CHESS_FEATURE_TEST="$2"
            CHESS_FULL_BOARD=true
            CHESS_CONTACT_DIAGNOSTICS=true
            CHESS_PREP_ARGS+=(--full-board-test --feature-test "$2")
            shift ;;
        --pawn-capture-test) CHESS_FULL_BOARD=true; CHESS_CONTACT_DIAGNOSTICS=true; CHESS_PREP_ARGS+=(--full-board-test --pawn-capture-test) ;;
        --full-board-test) CHESS_FULL_BOARD=true; CHESS_PREP_ARGS+=(--full-board-test) ;;
        --two-pawn-test) CHESS_GRASP_TEST=true; CHESS_PREP_ARGS+=(--two-pawn-test) ;;
        --headless) CHESS_HEADLESS=true ;;
        --no-camera) CHESS_CAMERA=false; CHESS_PREP_ARGS+=(--no-camera) ;;
        --grasp-test) CHESS_GRASP_TEST=true ;;
        --contact-diagnostics) CHESS_CONTACT_DIAGNOSTICS=true ;;
        --gripper-effort-limit)
            if [[ "$#" -lt 2 ]]; then echo '--gripper-effort-limit 값이 필요합니다.' >&2; exit 1; fi
            CHESS_EFFORT_LIMIT="$2"; shift ;;
        *) echo '사용법: bash sim/start_robot.sh [--no-camera] [--headless] [--full-board-test | --pawn-capture-test | --feature-test 이름] [--two-pawn-test] [--grasp-test [--contact-diagnostics] [--gripper-effort-limit 0.06]]' >&2; exit 1 ;;
    esac
    shift
done
if "$CHESS_FULL_BOARD" && "$CHESS_GRASP_TEST"; then
    echo '전체 보드 시험과 파지 시험을 함께 지정할 수 없습니다.' >&2; exit 2
fi
if "$CHESS_FULL_BOARD"; then CHESS_EFFORT_LIMIT="${CHESS_EFFORT_LIMIT:-0.15}"; fi
if "$CHESS_HEADLESS" && [[ -z "$CHESS_EFFORT_LIMIT" ]]; then
    echo '--headless는 전체 보드 또는 토크 상한을 지정한 파지 시험에서 지원합니다.' >&2; exit 2
fi
if [[ -n "$CHESS_EFFORT_LIMIT" ]] && ! "$CHESS_GRASP_TEST" && ! "$CHESS_FULL_BOARD"; then
    echo '토크 상한 비교는 --grasp-test 장면 전용입니다.' >&2; exit 1
fi
if "$CHESS_CONTACT_DIAGNOSTICS" && ! "$CHESS_GRASP_TEST" && ! "$CHESS_FULL_BOARD"; then
    echo '--contact-diagnostics에는 --grasp-test가 필요합니다.' >&2
    exit 1
fi
if "$CHESS_GRASP_TEST"; then CHESS_PREP_ARGS+=(--grasp-test); fi
if "$CHESS_CONTACT_DIAGNOSTICS"; then CHESS_PREP_ARGS+=(--contact-diagnostics); fi
CHESS_WORLD_PYTHON=python3
if [[ -n "$CHESS_FEATURE_TEST" ]]; then
    CHESS_WORLD_PYTHON="${CHESS_VENV:-$HOME/chess_robot_venv}/bin/python"
    if [[ ! -x "$CHESS_WORLD_PYTHON" ]]; then
        echo '체스 프로젝트 가상환경이 없습니다. CHESS_VENV로 경로를 지정할 수 있습니다.' >&2
        exit 1
    fi
fi
CHESS_WORLD_STEM="$("$CHESS_WORLD_PYTHON" -m chess_robot.prepare_robot_world --print-stem "${CHESS_PREP_ARGS[@]}")"
if [[ "$CHESS_WORLD_STEM" == *[[:space:]]* ]]; then
    echo 'vendor gz_args가 공백 포함 경로를 지원하지 않습니다. 공백 없는 경로에서 실행하세요.' >&2
    exit 1
fi
if "$CHESS_CAMERA"; then echo 'OMX-AI, 체스판, 가상 카메라를 시작합니다.'; else echo 'OMX-AI와 체스판을 시작합니다. 가상 카메라가 꺼져 있습니다.'; fi
if [[ -n "$CHESS_FEATURE_TEST" ]]; then
    printf 'M-210 기능 시험 %s을 시작합니다.\n' "$CHESS_FEATURE_TEST"
elif "$CHESS_FULL_BOARD"; then
    echo 'M-210 보드 전체 배치: 32개 기물 위 접근 시험을 시작합니다.'
elif "$CHESS_GRASP_TEST"; then
    echo '접촉 시험: 선택한 폰만 보드에 배치합니다.'
else
    echo '현재 말은 정적 모델이며 실제 접촉 파지는 다음 단계입니다.'
fi
if [[ -n "$CHESS_EFFORT_LIMIT" ]]; then
    exec ros2 launch "$CHESS_PROJECT_ROOT/sim/original_limited_robot.launch.py" "world:=$CHESS_WORLD_STEM.sdf" "gripper_effort_limit:=$CHESS_EFFORT_LIMIT" "headless:=$CHESS_HEADLESS"
fi
exec ros2 launch open_manipulator_bringup omx_f_follower_ai_gazebo.launch.py "world:=$CHESS_WORLD_STEM"

