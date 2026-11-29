#!/usr/bin/env bash
# Original-mesh contact instrumentation with fixed comparison conditions.
set -eo pipefail
CHESS_PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
CHESS_OMX_WORKSPACE="${CHESS_OMX_WS:-$HOME/omx_ws}"
if [[ "$#" -ne 0 ]]; then
    echo '사용법: bash sim/probe_grasp_contacts.sh (조건 고정 진단)' >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
source "$CHESS_OMX_WORKSPACE/install/setup.bash"
source "$HOME/chess_robot_venv/bin/activate"
cd "$CHESS_PROJECT_ROOT"
python3 -m py_compile chess_robot/original_contacts.py chess_robot/object_feedback.py chess_robot/prepare_robot_world.py chess_robot/grasp_probe.py
python3 -m unittest discover -s tests -q
echo '원본 메시 접촉 진단: 파지17.5mm / 닫기0.10rad / 상승 최소2초 / 종료TCP75mm / 최종상승2분할'
exec python3 -m chess_robot.grasp_probe --contact-diagnostics --close-angle 0.10 --lift-min-seconds 2 --stop-height 0.075 --grasp-height 0.0175 --safe-final-lift --execute

