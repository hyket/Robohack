#!/usr/bin/env bash
# Run the local T4 evaluator after starting Simulator and Participant.
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$here/../.." && pwd)
sim_root=${SIM_ROOT:-$repo/output/simulator/go1-simulator-public-3473f086fd8a111592b4b9d822500c79f20c811a}
image=${PART_IMAGE:?Set PART_IMAGE to the image used for the T4 trial}
output=${T4_RESULTS_DIR:-$here/results}
mkdir -p -- "$output"
output=$(cd -- "$output" && pwd)
dds_xml="$sim_root/user_data/ros2_custom_config_setup/cyclonedds_local.xml"

exec docker run --rm --pull never --platform linux/amd64 --network host --ipc host \
    --cap-drop ALL --security-opt no-new-privileges --user "$(id -u):$(id -g)" \
    -e HOME=/tmp -e ROS_LOG_DIR=/tmp/ros_logs -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-151}" \
    -e CYCLONEDDS_URI=file:///tmp/cyclonedds.xml \
    -v "$dds_xml:/tmp/cyclonedds.xml:ro" -v "$here:/work:ro" -v "$output:/results" \
    --entrypoint bash "$image" \
    -ec 'source /opt/ros/humble/setup.bash; exec python3 /work/record_trial.py --drive --output /results "$@"' _ "$@"
