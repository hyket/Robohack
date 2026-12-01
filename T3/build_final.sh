#!/usr/bin/env bash
# Build the T3 final image from a distilled checkpoint committed in T3/checkpoints.
# Unlike build_trained.sh (PPO run dirs), distillation has no actor-critic .pt
# artifacts: the NPZ is the deliverable, verified against a pinned SHA-256.
set -euo pipefail

usage() { printf 'Usage: bash T3/build_final.sh [ridge|last-two] [IMAGE_TAG]\n'; }
die() { printf 'T3 build_final: %s\n' "$*" >&2; exit 1; }

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
    usage
    exit 0
fi

variant=${1:-last-two}
case "$variant" in
    last-two)
        weights=T3/checkpoints/v6-last-two-8.npz
        sha=52bbd083ff93672d11fd2bd9ed8d2fb9d9bd77041f738181203446d2648dee19
        boost=0.10
        default_tag=go1-participant:t3-final-last-two-8
        ;;
    ridge)
        weights=T3/checkpoints/v6-ridge-1.npz
        sha=6787a6030e3f0feb0ddb13a7ce72b5bcead526cfce6ed559dd392cc78548b054
        boost=0.06
        default_tag=go1-participant:t3-final-ridge-1
        ;;
    *)
        usage >&2
        exit 2
        ;;
esac
image=${2:-$default_tag}

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cd -- "$repo"
[[ -s "$weights" ]] || die "missing weights: $weights"
if command -v sha256sum >/dev/null; then
    actual=$(sha256sum "$weights" | cut -d' ' -f1)
else
    actual=$(shasum -a 256 "$weights" | cut -d' ' -f1)
fi
[[ "$actual" == "$sha" ]] || die "weights SHA-256 mismatch: $actual != $sha"

context=$(mktemp -d "${TMPDIR:-/tmp}/robohack-t3-final.XXXXXX")
trap 'rm -rf -- "$context"' EXIT
checkpoints="$context/T3/checkpoints"
mkdir -p -- "$context/T2/t2_checked" "$checkpoints"
cp -- "$weights" "$checkpoints/walk_these_ways.npz"

python3 - "$repo/T3/checkpoints/walk_these_ways.npz" "$checkpoints/walk_these_ways.npz" <<'PY'
import sys
from zipfile import BadZipFile, ZipFile

try:
    with ZipFile(sys.argv[1]) as baseline, ZipFile(sys.argv[2]) as trained:
        names = trained.namelist()
        if sorted(names) != sorted(baseline.namelist()):
            raise SystemExit("T3 build_final: distilled NPZ has unexpected weight entries")
        if all(trained.read(name) == baseline.read(name) for name in names):
            raise SystemExit("T3 build_final: distilled NPZ equals the stock Walk These Ways weights")
        if trained.testzip() is not None:
            raise SystemExit("T3 build_final: corrupt weight entry")
except BadZipFile as error:
    raise SystemExit(f"T3 build_final: invalid NPZ checkpoint: {error}") from error
PY

cp -- "$repo/Dockerfile" "$repo/.dockerignore" "$context/"
# Champion tuning measured on the pinned simulator (see T3/EXPERIMENT_LOG.md,
# night-1 distillation + confirm sections). The public launcher forwards only
# ODOM_SOURCE/NAV_MODE, so image ENV is the only reliable tuning surface.
printf '\nENV T3_FORWARD_BOOST_MPS=%s T3_START_RAMP_S=0.65 T3_LATERAL_BIAS_MPS=0 T3_HEADING_GAIN=2.4\n' "$boost" >> "$context/Dockerfile"
cp -R -- "$repo/T2/t2_checked/"{model,vendor,NOTICE-go1-MIT.txt,requirements.lock,safety_block.py,collision_guard.py,t2_collision_pairs.csv} \
    "$context/T2/t2_checked/"
cp -- "$repo/T3/"{policy.py,controller.py,participant.py} "$context/T3/"
cp -- "$repo/T3/checkpoints/LICENSE-walk-these-ways.txt" "$checkpoints/"

{
    printf '# Происхождение весов T3 (финальный образ)\n\n'
    printf 'Чемпион дистилляции: `%s` (SHA-256 `%s`), получен обучением с учителем\n' "$(basename "$weights")" "$sha"
    printf '(v0-ppo-control-200 + проверенный тюнинг контроллера) в публичном MuJoCo.\n'
    printf 'Базовая походка: Walk These Ways, [лицензия MIT](LICENSE-walk-these-ways.txt).\n\n'
    printf '## Тюнинг образа\n\n```text\nT3_FORWARD_BOOST_MPS=%s\nT3_START_RAMP_S=0.65\nT3_LATERAL_BIAS_MPS=0\nT3_HEADING_GAIN=2.4\n```\n\n' "$boost"
    printf 'Подбор и приёмка: T3/EXPERIMENT_LOG.md, секции дистилляции и confirm.\n'
} > "$checkpoints/README.md"

sed 's/"self_trained_rl":false/"self_trained_rl":true/' "$repo/entrypoint.sh" > "$context/entrypoint.sh"
baseline_ping=$(bash "$repo/entrypoint.sh" ping)
trained_ping=${baseline_ping/\"self_trained_rl\":false/\"self_trained_rl\":true}
[[ "$trained_ping" != "$baseline_ping" && "$(bash "$context/entrypoint.sh" ping)" == "$trained_ping" ]] ||
    die 'could not set self_trained_rl to true in the staged ping response'

docker buildx build --platform linux/amd64 --load -t "$image" "$context"
image_details=$(docker image inspect --format '{{.Os}}/{{.Architecture}} {{.Config.User}}' "$image")
[[ "$image_details" == 'linux/amd64 participant' ]] || die "unexpected image platform or user: $image_details"
SECONDS=0
ping=$(docker run --rm --pull never --platform linux/amd64 --network none \
    --cap-drop ALL --security-opt no-new-privileges --entrypoint /entrypoint.sh "$image" ping)
((SECONDS <= 10)) || die 'offline ping exceeded 10 seconds'
[[ "$ping" == "$trained_ping" ]] || die "unexpected offline ping response: $ping"
printf '%s\n' "$ping"
printf 'Image ready: %s\n' "$image"
