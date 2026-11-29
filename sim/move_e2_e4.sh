#!/usr/bin/env bash
# Run the three verified physical stages in the isolated e2 pawn scene.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/omx_ws/install/setup.bash"
source "$HOME/chess_robot_venv/bin/activate"
set -u
cd "$(dirname "$0")/.."
mkdir -p runs
exec 9>runs/move_e2_e4.lock
if ! flock -n 9; then
    echo '이미 e2 → e4 동작을 실행 중입니다.' >&2
    exit 1
fi

run_stage() {
    local stage="$1" exit_code
    shift
    printf '\n%s\n' "$stage"
    "$@" && return 0
    exit_code=$?
    printf '%s 단계 실패 (종료 코드 %s)\n' "$stage" "$exit_code" >&2
    exit "$exit_code"
}

run_stage '1/3 e2 파지·상승' python3 -m chess_robot.grasp_probe --execute \
    --close-angle 0.10 --grasp-height 0.0175 --lift-min-seconds 2 \
    --stop-height 0.075 --safe-final-lift --contact-diagnostics --align-grip-with-transport
run_stage '2/3 e4 운반' python3 -m chess_robot.carry_current --from-square e2 --to-square e4
run_stage '3/3 e4 내려놓기' python3 -m chess_robot.place_current
printf '\ne2 → e4 이동 완료. 결과는 runs/place_current.json에 저장됐습니다.\n'
