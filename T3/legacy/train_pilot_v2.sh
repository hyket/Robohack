#!/usr/bin/env bash
# T3 pilot v2: course-frame speed tracking fine-tune of Walk These Ways.
#
# Goal (owner-approved): measured forward speed tracks the commanded speed over
# 0.1-0.6 m/s with small lateral drift on base conditions, WITHOUT manual
# controller tuning (no T3_FORWARD_BOOST_MPS / T3_START_RAMP_S / T3_LATERAL_BIAS_MPS).
#
# Two paired runs from the same starting checkpoint, seeds 42 and 43:
#   * course-tracking penalty along the INITIAL course (WTW_COURSE_TRACKING_WEIGHT=1),
#     upstream body-frame tracking bonus explicitly set to 0 (not silently disabled),
#   * straightness penalty 0.25 from iteration 0 (weight proven in the 28/29 Nov A/B),
#   * hard accumulated reference-KL gate at 0.05: stops the WHOLE run and saves the
#     checkpoint + kl-stop.json when the policy drifts too far from the anchor,
#   * per-update target_kl 0.02 kept as the inner optimizer guard.
#
# LR 5e-5: the Nov 28 A/B (EXPERIMENT_LOG.md) ran both arms at 5e-5 and produced
# the working v0-ppo-control-200 checkpoint; pilot v1's 2.5e-5 moved the speed
# error too little in 100 updates, while the earliest pilots' 1e-4 was dropped
# in favour of the slower rate. 5e-5 sits in the approved 2.5e-5..5e-5 band and
# the hard reference-KL gate bounds the total drift regardless of rate.
#
# Usage (WSL Ubuntu 20.04, RTX 3060, prepared Isaac Gym cache):
#   bash T3/legacy/train_pilot_v2.sh [--checkpoint PATH] [--iterations N] [--envs N] [extra train.sh flags]
# Default checkpoint: v0-ppo-control-200 (SHA-256 verified), same as pilot v1.
# Training itself requires CUDA and cannot run on a CPU-only machine.
set -euo pipefail

t3_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$t3_dir/../.." && pwd)

checkpoint=
iterations=400
envs=1024
extra=()
while (($#)); do
    case "$1" in
        --checkpoint|--iterations|--envs)
            (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || { printf 'missing value for %s\n' "$1" >&2; exit 2; }
            case "$1" in
                --checkpoint) checkpoint=$2 ;;
                --iterations) iterations=$2 ;;
                --envs) envs=$2 ;;
            esac
            shift 2
            ;;
        *) extra+=("$1"); shift ;;
    esac
done
[[ "$iterations" =~ ^[1-9][0-9]*$ && "$envs" =~ ^[1-9][0-9]*$ ]] || {
    printf 'iterations and envs must be positive integers\n' >&2; exit 2; }

if [[ -z "$checkpoint" ]]; then
    checkpoint="$repo/output/t3-training/straightness-20261128T231629Z-0hrWvA/control/run-20261128T232804Z-9jnWXS/checkpoints/ac_weights_000200.pt"
    if ! test -s "$checkpoint"; then
        checkpoint="$repo/ac_weights_000200.pt"
    fi
fi
test -s "$checkpoint" || { printf 'starting checkpoint not found: %s\nPass --checkpoint PATH to ac_weights_000200.pt (v0-ppo-control-200).\n' "$checkpoint" >&2; exit 2; }
printf '%s  %s\n' 1bc773028d8f62a3dadb8587380c48216d98fb9773c50b5b9cf48707a3d6b5ac "$checkpoint" |
    sha256sum -c - || { printf 'checkpoint SHA-256 mismatch; expected v0-ppo-control-200\n' >&2; exit 2; }

batch="$repo/output/t3-training/pilot-v2-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p -- "$batch"
export WANDB_RUN_GROUP="${WANDB_RUN_GROUP:-${batch##*/}}"

for seed in 42 43; do
    printf '\n=== pilot v2, seed %s, %s iterations, commands 0.1-0.6 m/s ===\n' "$seed" "$iterations"
    WANDB_NAME="${batch##*/}-seed$seed" bash "$t3_dir/train.sh" \
        --checkpoint "$checkpoint" \
        --iterations "$iterations" --envs "$envs" --seed "$seed" \
        --learning-rate 5e-5 \
        --forward-speed-range 0.1 0.6 \
        --course-tracking-weight 1 --body-tracking-weight 0 \
        --straightness-weight 0.25 \
        --reference-kl-max 0.05 \
        --target-kl 0.02 \
        --eval-every 100 --eval-envs 16 --early-stopping-rounds 2 \
        --output "$batch/seed$seed" "${extra[@]}"
done

printf '\nPilot v2 batch: %s\n' "$batch"
printf 'On the evaluation host, prepare the simulator and build the v0 baseline with --no-shaping (see T3/legacy/EXPERIMENTS.md, pilot v2).\n'
printf 'Next: bash T3/legacy/evaluate_night.sh %q --ppo-checkout "$ppo_repo" --pilot-v2 --baseline-image go1-participant:v0-ppo-control-200-no-shaping --launcher "$SIM_ROOT/run_local.py" --sim-image "$SIM_IMAGE" --rank-by cross-track --speed 0.6 --count 10 --min-successes 10 --max-median-time 9\n' "$batch"
printf 'Then repeat the paired MuJoCo/ROS series at 0.1 / 0.2 / 0.4 / 0.6 m/s vs v0 (see T3/legacy/EXPERIMENTS.md, pilot v2).\n'
