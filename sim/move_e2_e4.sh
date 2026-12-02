#!/usr/bin/env bash
# Run the three verified physical stages in the isolated e2 pawn scene.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source "$HOME/omx_ws/install/setup.bash"
source "$HOME/chess_robot_venv/bin/activate"
set -u
cd "$(dirname "$0")/.."
destination="${1:-e4}"
case "$destination" in e3|e4|d3|d5) ;; *) echo '목적지는 e3, e4, d3 또는 d5여야 합니다.' >&2; exit 2 ;; esac
source_square=e2
entity=white_pawn_e2
if [[ "$destination" == d3 ]]; then
    source_square=d4
    entity=black_pawn_d4
fi
place_options=()
board_options=()
capture=false
if (( $# )); then shift; fi
while (( $# )); do
    case "$1" in
        --pawn-capture-test) capture=true; shift ;;
        --full-board-test) board_options+=(--full-board-test); shift ;;
        --camera-clear) place_options+=(--camera-clear); shift ;;
        --from-square)
            if [[ "$destination" != e4 || "${2:-}" != e3 ]]; then
                echo '추가 출발 칸은 e3 → e4 이동에만 사용할 수 있습니다.' >&2
                exit 2
            fi
            source_square=e3
            shift 2 ;;
        *) echo '지원하지 않는 옵션입니다.' >&2; exit 2 ;;
    esac
done
if "$capture"; then
    if (( ! ${#board_options[@]} )) || [[ "$destination" != d5 ]]; then
        echo '폰 포획 시험에는 --full-board-test와 목적지 d5가 필요합니다.' >&2
        exit 2
    fi
elif [[ "$destination" == d5 ]] || { (( ${#board_options[@]} )) && [[ "$source_square:$destination" != e2:e4 ]]; }; then
    echo '전체 배치 이동 시험은 e2 → e4 전용입니다.' >&2; exit 2
fi
mkdir -p runs
exec 9>runs/move_e2_e4.lock
if ! flock -n 9; then
    echo '이미 e2 폰 동작을 실행 중입니다.' >&2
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

stop_height=0.075
transport_speed=1.25
if (( ${#board_options[@]} )); then
    # Clear the taller pieces on the compact board before lateral motion.
    stop_height=0.090
    transport_speed=6
fi
transfer_pawn() {
    local source_square="$1" destination="$2" entity="$3" segments=2
    shift 3
    if (( ${#board_options[@]} )) || [[ "$source_square" != e2 || "$destination" != e4 ]]; then segments=1; fi
    run_stage "1/3 $source_square 파지·상승" python3 -m chess_robot.grasp_probe --execute --source "$source_square" \
        --close-angle 0.10 --grasp-height 0.0175 --approach-min-seconds 1.5 --lift-min-seconds 2 \
        --stop-height "$stop_height" --safe-final-lift --contact-diagnostics --align-grip-with-transport --quick-checks "${board_options[@]}"
    run_stage "2/3 $destination 운반" python3 -m chess_robot.carry_current --entity "$entity" --from-square "$source_square" --to-square "$destination" --segments "$segments" --speed-mm-s "$transport_speed" --quick-checks "${board_options[@]}"
    run_stage "3/3 $destination 내려놓기" python3 -m chess_robot.place_current --entity "$entity" --to-square "$destination" --quick-checks "${board_options[@]}" "$@"
    printf '\n%s → %s 이동 완료.\n' "$source_square" "$destination"
}
if "$capture"; then
    transfer_pawn d5 capture_bin black_pawn_d5
    transfer_pawn e4 d5 white_pawn_e4 "${place_options[@]}"
else
    transfer_pawn "$source_square" "$destination" "$entity" "${place_options[@]}"
fi
