#!/usr/bin/env bash
# Transport the currently held pawn.  Requires the contact-diagnostic grasp scene.
# ROS Jazzy setup can read optional variables which are not exported yet.
# Enable strict unset-variable checking only after its environment is loaded.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/omx_ws/install/setup.bash"
source "$HOME/chess_robot_venv/bin/activate"
set -u
cd "$(dirname "$0")/.."
exec python3 -m chess_robot.carry_current --from-square e2 --to-square e4
