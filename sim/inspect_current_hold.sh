#!/usr/bin/env bash
set -eo pipefail
CHESS_PROJECT_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
CHESS_OMX_WORKSPACE="${CHESS_OMX_WS:-$HOME/omx_ws}"
source /opt/ros/jazzy/setup.bash
source "$CHESS_OMX_WORKSPACE/install/setup.bash"
source "$HOME/chess_robot_venv/bin/activate"
cd "$CHESS_PROJECT_ROOT"
exec python3 -m chess_robot.hold_inspect --seconds 5

