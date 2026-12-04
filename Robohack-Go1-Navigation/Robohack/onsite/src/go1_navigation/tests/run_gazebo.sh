#!/usr/bin/env bash
# Run this from a Linux host with Docker and the public simulator image.
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd -P)
: "${SIM_ROOT:?Set SIM_ROOT to the pinned go1-simulator-public checkout}"
sim_image=${SIM_IMAGE:-registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0}
nav_image=${NAV_IMAGE:-go1-onsite-nav:local}
width=${COURSE_WIDTH:-1.0}
profile=${1:-short}
wall_seconds=${TEST_WALL_SECONDS:-900}
if [[ ! $wall_seconds =~ ^[1-9][0-9]{0,4}$ ]]; then
    echo 'TEST_WALL_SECONDS must be an integer from 1 to 99999' >&2
    exit 2
fi
domain=151
sim="robohack-go1-sim-$$"
nav="robohack-go1-nav-$$"
dds="$SIM_ROOT/user_data/ros2_custom_config_setup/cyclonedds_local.xml"

case "$width" in
    1.0) finish_y=0.0 ;;
    2.0) finish_y=0.35 ;;
    *) echo 'COURSE_WIDTH must be 1.0 or 2.0' >&2; exit 2 ;;
esac
case "$profile" in
    short) goal_x=1.2; goal_y=0.0; sim_seconds=90; default_cameras=false ;;
    full) goal_x=22.7; goal_y=$finish_y; sim_seconds=360; default_cameras=true ;;
    *) echo 'Usage: run_gazebo.sh [short|full]' >&2; exit 2 ;;
esac
cameras=${TEST_CAMERAS:-$default_cameras}
if [[ $cameras != true && $cameras != false ]]; then
    echo 'TEST_CAMERAS must be true or false' >&2
    exit 2
fi
if [[ ! -f $dds ]]; then
    echo "Missing public simulator DDS config: $dds" >&2
    exit 2
fi

logs=$(mktemp -d "${TMPDIR:-/tmp}/go1-gazebo.XXXXXX")
echo "Test logs: $logs"
sim_id=
nav_id=
cleanup() {
    if [[ -n $nav_id ]]; then
        docker logs "$nav_id" > "$logs/navigation.log" 2>&1 || true
        docker stop --timeout 5 "$nav_id" >/dev/null || true
    fi
    if [[ -n $sim_id ]]; then
        docker logs "$sim_id" > "$logs/gazebo.log" 2>&1 || true
        docker stop --timeout 5 "$sim_id" >/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

shared=(-e "ROS_DOMAIN_ID=$domain" -e CYCLONEDDS_URI=file:///tmp/go1-dds.xml
        -v "$dds:/tmp/go1-dds.xml:ro")
route=()
if [[ -n ${SURVEY_CSV:-} ]]; then
    if [[ ! -f $SURVEY_CSV ]]; then
        echo "Missing survey CSV: $SURVEY_CSV" >&2
        exit 2
    fi
    route=(-v "$(realpath "$SURVEY_CSV"):/tmp/survey.csv:ro")
fi
contact_mounts=()
contact_args=()
if [[ ${CONTACT_JOURNAL:-0} == 1 ]]; then
    docker run --rm --pull never --network none --platform linux/amd64 \
        -v "$root/T5:/src:ro" -v "$logs:/out" --entrypoint bash "$sim_image" /src/contact_overlay.sh
    world="course_w${width/./}"
    world_dir=/home/ros/go1_ws/install/go1_simulation/share/go1_simulation/worlds
    contact_mounts=(-v "$logs/libt5_contact_observer.so:/t5-observer/libt5_contact_observer.so:ro"
                    -v "$logs/$world.world:$world_dir/$world.world:ro")
    contact_args=(--contact-log /tmp/t5-contact-steps.tsv)
fi
sim_id=$(docker run --rm --pull never -d --name "$sim" --network none --shm-size 2g \
    --platform linux/amd64 "${shared[@]}" -e GO1_DDS_LOCAL=1 \
    -v "$root/T5:/tmp/t5-judge:ro" "${contact_mounts[@]}" "$sim_image" \
    ros2 launch go1_simulation scenario.launch.py scenario:=course width:="$width" \
    gui:=false lockstep:=true cameras:="$cameras" rgbd_camera:="$cameras" auto_goal:=false)

launch_args=(mode:=course)
if [[ ${#route[@]} -gt 0 ]]; then
    launch_args+=(survey_route:=/tmp/survey.csv)
fi
nav_id=$(docker run --rm --pull never -d --name "$nav" --network "container:$sim" \
    --platform linux/amd64 "${shared[@]}" "${route[@]}" "$nav_image" "${launch_args[@]}")

docker exec "$sim_id" bash -c 'source /etc/go1_sim_env.sh
    exec python3 /tmp/t5-judge/evaluate.py "$@"' _ --width "$width" \
    --until-action-end --require-standing --goal "$goal_x" "$goal_y" 0 \
    --max-sim-seconds "$sim_seconds" --max-wall-seconds "$wall_seconds" \
    "${contact_args[@]}" > "$logs/result.jsonl" 2> "$logs/evaluator.log" &
observer=$!
for ((second=0; second<180; second++)); do
    if grep -q '"event": "ready"' "$logs/result.jsonl"; then break; fi
    if ! kill -0 "$observer" 2>/dev/null; then break; fi
    sleep 1
done
if ! grep -q '"event": "ready"' "$logs/result.jsonl"; then
    echo 'Evaluator did not report readiness; inspect navigation.log and evaluator.log' >&2
    exit 1
fi

goal="{pose: {header: {frame_id: map}, pose: {position: {x: $goal_x, y: $goal_y}, orientation: {w: 1.0}}}}"
timeout "$((wall_seconds + 30))" docker exec "$nav_id" bash -c 'source /opt/ros/humble/setup.bash
    exec ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "$1"' _ "$goal" +    2>&1 | tee "$logs/action.txt"
wait "$observer"
grep '"event": "summary"' "$logs/result.jsonl"
if [[ ${#contact_args[@]} -gt 0 ]]; then
    docker cp "$sim_id:/tmp/t5-contact-steps.tsv" "$logs/contacts.tsv"
fi
python3 - "$logs/result.jsonl" <<'PY'
import json
import sys

with open(sys.argv[1], encoding='utf-8') as stream:
    results = [message for line in stream if (message := json.loads(line))['event'] == 'summary']
summary = results[-1]
# action_msgs/msg/GoalStatus.STATUS_SUCCEEDED is 4.
sys.exit(0 if summary.get('goal_reached') and summary.get('action_status') == 4 else 1)
PY
