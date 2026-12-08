#!/usr/bin/env bash
set -eo pipefail
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cd "$here/../.."
dry_run=0
if [[ "${1:-}" == --dry-run ]]; then
    dry_run=1
    shift
fi
if (($# < 3 || $# > 4)) || [[ "$1" != smoke && "$1" != lap ]]; then
    printf 'Usage: %s [--dry-run] {smoke|lap} SEED OBSTACLE_COUNT [NEW_OUTPUT_DIRECTORY]\n' "$0" >&2
    exit 2
fi
if [[ ! "$2" =~ ^[+-]?[0-9]+$ ]]; then
    printf 'Seed must be an integer.\n' >&2
    exit 2
fi
case "$3" in
    1) obstacles=one_obstacle ;;
    2) obstacles=two_obstacles ;;
    3) obstacles=three_obstacles ;;
    *) printf 'Obstacle count must be 1, 2 or 3.\n' >&2; exit 2 ;;
esac
source scripts/bridge_env.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-61}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
if (($# == 4)); then
    output=$(realpath -m -- "$4")
    if [[ "$output" != "$MUSHR_OUTPUT_DIR/"* ]]; then
        printf 'Run directory must be below %s\n' "$MUSHR_OUTPUT_DIR" >&2
        exit 2
    fi
    if [[ -e "$output" || -L "$output" ]]; then
        printf 'Run directory already exists: %s\n' "$output" >&2
        exit 2
    fi
    if ((!dry_run)); then
        mkdir -p -- "$(dirname -- "$output")"
        mkdir -- "$output"
    fi
else
    if [[ "$1" == lap ]]; then
        name="full_circuit_$obstacles"
        if [[ "$2" != 11 ]]; then
            name+="_seed$2"
        fi
    else
        name="smoke_${obstacles}_seed$2"
    fi
    if ((!dry_run)); then
        mkdir -p -- "$MUSHR_OUTPUT_DIR"
    fi
    output="$MUSHR_OUTPUT_DIR/$name"
    number=1
    while :; do
        if [[ ! -e "$output" && ! -L "$output" ]]; then
            if ((dry_run)) || mkdir -- "$output"; then
                break
            fi
            [[ -e "$output" || -L "$output" ]] || exit 1
        fi
        ((number+=1))
        printf -v output '%s/%s_%02d' "$MUSHR_OUTPUT_DIR" "$name" "$number"
    done
fi
if ((dry_run)); then
    printf '%s\n' "$output"
    exit
fi
printf 'Run output: %s\n' "$output"
export ROS_LOG_DIR="$output/ros_logs"
recording="$output/simulation_recording"
bag="$output/ros2_recording"
"$here/bag.sh" record "$bag" >"$output/bag_record.log" 2>&1 &
recorder=$!
stop_recording() {
    if kill -0 "$recorder" 2>/dev/null; then
        kill -TERM "$recorder"
    fi
    wait "$recorder"
}
trap stop_recording EXIT
for ((attempt=0; attempt<90; attempt++)); do
    if grep -Eqi 'Listening for topics|waiting for.*/clock' "$output/bag_record.log"; then
        break
    fi
    kill -0 "$recorder"
    sleep 1
done
if ! grep -Eqi 'Listening for topics|waiting for.*/clock' "$output/bag_record.log"; then
    printf 'Bag recorder did not become ready. See %s\n' "$output/bag_record.log" >&2
    exit 1
fi
"$MUSHR_SIM_PYTHON" scripts/milestone_g/evaluate_mission.py "$1" --seed "$2" --obstacles "$3" --require-recorder --output "$recording" \
    >"$output/evaluation.log" 2>&1
stop_recording
trap - EXIT
printf '%s\n' simulation_recording >"$output/recording_path.txt"
"$here/bag.sh" info "$bag" >"$output/bag_info.txt"
printf 'Mission recording: %s\n' "$recording"
