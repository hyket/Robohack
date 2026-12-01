#!/usr/bin/env bash
set -euo pipefail

usage() { printf 'Usage: bash T3/build_final.sh [last-two|ridge|v0|stock] [IMAGE_TAG]\n'; }
die() { printf 'T3 build_final: %s\n' "$*" >&2; exit 1; }

variant=${1:-last-two}
trained=true
case "$variant" in
    -h|--help) usage; exit 0 ;;
    last-two) default_tag=t3:latest ;;
    ridge|v0) default_tag=t3:$variant ;;
    stock) default_tag=t3:stock; trained=false ;;
    *) usage >&2; exit 2 ;;
esac
if (( $# > 2 )); then
    usage >&2
    exit 2
fi

image=${2:-$default_tag}
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
docker buildx build --platform linux/amd64 --load -t "$image" \
    --build-arg "T3_VARIANT=$variant" "$repo"
image_details=$(docker image inspect --format '{{.Os}}/{{.Architecture}} {{.Config.User}}' "$image")
[[ "$image_details" == 'linux/amd64 participant' ]] || die "unexpected image platform or user: $image_details"

expected=$(printf '{"protocol_version":"1.0","supported_tasks":["T3","T4","T5"],"self_trained_rl":%s,"preferred_speed_mps":0.6}' "$trained")
SECONDS=0
ping=$(docker run --rm --pull never --platform linux/amd64 --network none \
    --cap-drop ALL --security-opt no-new-privileges --entrypoint /entrypoint.sh "$image" ping)
(( SECONDS <= 10 )) || die 'offline ping exceeded 10 seconds'
[[ "$ping" == "$expected" ]] || die "unexpected offline ping response: $ping"
printf '%s\nImage ready: %s\n' "$ping" "$image"
