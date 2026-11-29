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
if [[ "$#" -gt 1 || ( "$#" -eq 1 && "$1" != '--grasp-test' ) ]]; then
    echo '사용법: bash sim/start_robot.sh [--grasp-test]' >&2
    exit 1
fi
if [[ "${1:-}" == '--grasp-test' ]]; then
    CHESS_PREP_ARGS+=(--grasp-test)
fi
CHESS_WORLD_STEM="$(python3 -m chess_robot.prepare_robot_world --print-stem "${CHESS_PREP_ARGS[@]}")"
if [[ "$CHESS_WORLD_STEM" == *[[:space:]]* ]]; then
    echo 'vendor gz_args가 공백 포함 경로를 지원하지 않습니다. 공백 없는 경로에서 실행하세요.' >&2
    exit 1
fi
echo 'OMX-AI + 체스판 + 가상 카메라를 함께 시작합니다. 기존 Gazebo는 먼저 종료하세요.'
if [[ "${1:-}" == '--grasp-test' ]]; then
    echo '접촉 시험: e2 폰 하나만 동적 모델입니다. 주변 말과의 간섭을 분리해 시험합니다.'
else
    echo '현재 말은 정적 모델이며 실제 접촉 파지는 다음 단계입니다.'
fi
exec ros2 launch open_manipulator_bringup omx_f_follower_ai_gazebo.launch.py "world:=$CHESS_WORLD_STEM"
