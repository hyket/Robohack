#!/bin/bash
set -eo pipefail

if [ "$#" -eq 1 ] && [ "$1" = ping ]; then
    self_trained_rl=false
    if [ -f /opt/t3/checkpoints/settings.sh ]; then
        source /opt/t3/checkpoints/settings.sh
    fi
    printf '{"protocol_version":"1.0","supported_tasks":["T3","T4","T5"],"self_trained_rl":%s,"preferred_speed_mps":0.6}\n' \
        "$self_trained_rl"
    exit 0
fi

task=${1:-}
case "$task" in
    T3|T4|T5) shift ;;
    *)
        printf '%s\n' 'Usage: /entrypoint.sh ping|T3|T4|T5' >&2
        exit 2
        ;;
esac

source /opt/ros/humble/setup.bash
case "$task" in
    T3)
        source /opt/unitree/local_setup.bash
        source /opt/t3/checkpoints/settings.sh
        exec python3 /opt/t3/participant.py "$@"
        ;;
    T4)
        exec python3 /opt/t4/node.py "$@"
        ;;
    T5)
        source /opt/t5_plugins/local_setup.bash
        exec ros2 launch /opt/t5/t5.launch.py "$@"
        ;;
esac
