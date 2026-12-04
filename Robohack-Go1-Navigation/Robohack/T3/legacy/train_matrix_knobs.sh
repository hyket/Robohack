#!/usr/bin/env bash
# T3 knob-matrix swarm: short fine-tunes of Walk These Ways from v0, each changing
# ONE conservative knob of the pilot-v2 recipe (post-clip course penalty kept as-is).
# Purpose: isolate which single factor drives the it2-6 gait degradation found in
# pilot v2 (adaptation LR 1e-4, missing body-tracking bonus, command-range shock,
# entropy, KL thresholds). The reward DESIGN variants live in train_matrix_design.sh.
#
# Every variant: seed 42 (K10 also 43), hard reference-KL gate, numbered checkpoint
# saved EVERY iteration, isolated Isaac eval every 5. Default 12 PPO iterations.
#
# Usage (WSL Ubuntu 20.04 / RTX 3060, prepared Isaac Gym cache, v0 .pt checkpoint):
#   bash T3/legacy/train_matrix_knobs.sh --checkpoint PATH/ac_weights_000200.pt \
#        [--variants K1,K2,...] [--iterations N] [--envs N] [--isaac-gym PATH] \
#        [--cache PATH] [--output PATH] [--wandb] [--dry-run] [extra train.sh flags]
set -euo pipefail

t3_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$t3_dir/../.." && pwd)

variants="K1,K2,K3,K4,K5,K6,K7,K8,K9,K10,K11,K12"
iterations=12
envs=1024
checkpoint=
isaac=
cache=
output=
wandb=false
dry_run=false
extra=()

usage() {
    cat <<'EOF'
Usage: bash T3/legacy/train_matrix_knobs.sh [options]

  --checkpoint PT     starting v0 ac_weights checkpoint (REQUIRED; SHA-256 verified
                      against v0-ppo-control-200, same anchor as pilot v2)
  --variants LIST     comma-separated subset of K1..K12 (default all twelve)
  --iterations N      PPO iterations per run, 10-15 band (default 12)
  --envs N            parallel environments (default 1024)
  --isaac-gym PATH    Isaac Gym Preview 4 archive/dir, passed to train.sh if uncached
  --cache PATH        dependency cache (default train.sh ~/.cache/robohack-t3)
  --output PATH       batch parent dir (default output/t3-training/matrix-knobs-<ts>)
  --wandb             record an offline W&B run per variant/seed
  --dry-run           print the resolved train.sh command per run without training
  -h, --help          this help

Variants (base = pilot v2: course 1 post-clip, body 0, straightness 0.25, LR 5e-5,
target_kl 0.02, commands 0.1-0.6; each changes ONE knob unless noted):
  K1   adaptation LR 1e-5 (10x slower supervised step; main drift suspect)
  K2   adaptation LR 0 (frozen supervised step; isolates PPO-only drift)
  K3   body-tracking weight 1 (restore upstream bonus incl. lateral damping)
  K4   straightness 0.1 (weaker lateral/heading penalty)
  K5   straightness 0 (no lateral/heading penalty at all)
  K6   policy LR 1e-5 (5x smaller PPO steps)
  K7   course weight 0.5 (halve the post-clip penalty)
  K8   hard reference-KL gate 0.02 (tighter per-update gate)
  K9   target_kl 0.01 (tighter per-minibatch adaptive stop)
  K10  v0 baseline: no training reward change, seeds 42 AND 43 (control)
  K11  command curriculum 0.4-0.6 first 5 iters then 0.1-0.6 (range shock fix)
  K12  entropy_coef 0.003 (less exploration noise for fine-tune)
EOF
}
die() { printf 'T3 knobs: %s\n' "$*" >&2; exit 1; }

while (($#)); do
    case "$1" in
        --variants|--iterations|--envs|--checkpoint|--isaac-gym|--cache|--output)
            (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || die "missing value for $1"
            case "$1" in
                --variants) variants=$2 ;;
                --iterations) iterations=$2 ;;
                --envs) envs=$2 ;;
                --checkpoint) checkpoint=$2 ;;
                --isaac-gym) isaac=$2 ;;
                --cache) cache=$2 ;;
                --output) output=$2 ;;
            esac
            shift 2 ;;
        --wandb) wandb=true; shift ;;
        --dry-run) dry_run=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) extra+=("$1"); shift ;;
    esac
done

[[ "$iterations" =~ ^[1-9][0-9]*$ && "$envs" =~ ^[1-9][0-9]*$ ]] || die 'iterations and envs must be positive integers'
((iterations >= 10 && iterations <= 15)) || die '--iterations must be in the 10-15 band for the knob matrix'
[[ -n "$checkpoint" ]] || die 'pass --checkpoint PATH to the v0 ac_weights_000200.pt (v0-ppo-control-200)'
[[ -s "$checkpoint" ]] || die "checkpoint not found: $checkpoint"
checkpoint=$(realpath -- "$checkpoint")
printf '%s  %s\n' 1bc773028d8f62a3dadb8587380c48216d98fb9773c50b5b9cf48707a3d6b5ac "$checkpoint" |
    sha256sum -c - >/dev/null || die 'checkpoint SHA-256 mismatch; expected v0-ppo-control-200'

IFS=',' read -r -a requested <<< "$variants"
selected=()
for v in "${requested[@]}"; do
    v=${v^^}
    case "$v" in
        K1|K2|K3|K4|K5|K6|K7|K8|K9|K10|K11|K12) selected+=("$v") ;;
        *) die "unknown variant $v (expected K1..K12)" ;;
    esac
done
((${#selected[@]})) || die 'no variants selected'

# No manual controller shaping: the matrix must run with the stock controller env.
unset T3_FORWARD_BOOST_MPS T3_START_RAMP_S T3_LATERAL_BIAS_MPS

if [[ -z "$output" ]]; then
    output="$repo/output/t3-training/matrix-knobs-$(date -u +%Y%m%dT%H%M%SZ)"
fi
mkdir -p -- "$output"
output=$(cd -- "$output" && pwd)
export WANDB_RUN_GROUP="${WANDB_RUN_GROUP:-${output##*/}}"

# Per-variant single-knob overrides on top of the pilot-v2 base recipe.
variant_args() {
    case "$1" in
        K1)  printf '%s\n' --adaptation-lr 1e-5 ;;
        K2)  printf '%s\n' --adaptation-lr 0 ;;
        K3)  printf '%s\n' --body-tracking-weight 1 ;;
        K4)  printf '%s\n' --straightness-weight 0.1 ;;
        K5)  printf '%s\n' --straightness-weight 0 ;;
        K6)  printf '%s\n' --learning-rate 1e-5 ;;
        K7)  printf '%s\n' --course-tracking-weight 0.5 ;;
        K8)  printf '%s\n' --reference-kl-max 0.02 ;;
        K9)  printf '%s\n' --target-kl 0.01 ;;
        K10) printf '%s\n' --course-tracking-weight 1 ;;
        K11) printf '%s\n' --command-curriculum-iters 5 --command-curriculum-min 0.4 ;;
        K12) printf '%s\n' --entropy-coef 0.003 ;;
    esac
}

variant_desc() {
    case "$1" in
        K1)  echo 'adaptation LR 1e-5 (10x slower supervised step)' ;;
        K2)  echo 'adaptation LR 0 (frozen supervised step)' ;;
        K3)  echo 'body-tracking weight 1 (restore upstream bonus + lateral damping)' ;;
        K4)  echo 'straightness 0.1 (weaker lateral/heading penalty)' ;;
        K5)  echo 'straightness 0 (no lateral/heading penalty)' ;;
        K6)  echo 'policy LR 1e-5 (5x smaller PPO steps)' ;;
        K7)  echo 'course weight 0.5 (halve post-clip penalty)' ;;
        K8)  echo 'hard reference-KL gate 0.02 (tighter per-update)' ;;
        K9)  echo 'target_kl 0.01 (tighter per-minibatch stop)' ;;
        K10) echo 'v0 baseline control (pilot-v2 recipe, seeds 42+43)' ;;
        K11) echo 'command curriculum 0.4-0.6 first 5 iters then 0.1-0.6' ;;
        K12) echo 'entropy_coef 0.003 (less exploration noise)' ;;
    esac
}

variant_seeds() {
    case "$1" in
        K10) printf '%s\n' 42 43 ;;
        *)   printf '%s\n' 42 ;;
    esac
}

printf 'Knob-matrix batch: %s\n' "$output"
printf 'Variants: %s | iterations %s | envs %s | KL gate 0.05 | eval every 5 | save every iter\n' \
    "${selected[*]}" "$iterations" "$envs"
printf 'Starting checkpoint: %s\n' "$checkpoint"

completed=0
failed=0
for v in "${selected[@]}"; do
    mapfile -t vargs < <(variant_args "$v")
    mapfile -t seeds < <(variant_seeds "$v")
    for seed in "${seeds[@]}"; do
        label="$v-seed$seed"
        run_output="$output/$v/seed$seed"
        common=(--checkpoint "$checkpoint" --iterations "$iterations" --envs "$envs" --seed "$seed"
                --learning-rate 5e-5 --target-kl 0.02 --forward-speed-range 0.1 0.6
                --reference-kl-max 0.05 --course-tracking-weight 1 --body-tracking-weight 0
                --straightness-weight 0.25 --eval-every 5 --eval-envs 16 --early-stopping-rounds 0
                --save-interval 1 --output "$run_output")
        [[ -z "$isaac" ]] || common+=(--isaac-gym "$isaac")
        [[ -z "$cache" ]] || common+=(--cache "$cache")
        "$wandb" && common+=(--wandb)
        args=("${common[@]}" "${vargs[@]}" "${extra[@]}")

        printf '\n=== %s | %s ===\n' "$label" "$(variant_desc "$v")"
        if "$dry_run"; then
            printf 'DRY-RUN: bash %s/train.sh' "$t3_dir"
            printf ' %q' "${args[@]}"
            printf '\n'
            continue
        fi
        mkdir -p -- "$run_output"
        {
            printf 'variant=%s\nseed=%s\ndescription=%s\n' "$v" "$seed" "$(variant_desc "$v")"
            printf 'iterations=%s\nenvs=%s\nreference_kl_max=0.05\neval_every=5\nsave_interval=1\n' "$iterations" "$envs"
            printf 'checkpoint=%s\n' "$checkpoint"
        } > "$run_output/matrix-experiment.txt"
        set +e
        WANDB_NAME="${output##*/}-$label" bash "$t3_dir/train.sh" "${args[@]}" </dev/null \
            2>&1 | tee "$run_output/matrix.log"
        status=${PIPESTATUS[0]}
        set -e
        if ((status == 0)); then
            completed=$((completed + 1))
            printf 'Ready: %s\n' "$run_output"
        else
            failed=$((failed + 1))
            printf '%s stopped with exit %s (see %s/matrix.log). Continuing.\n' "$label" "$status" "$run_output" >&2
        fi
    done
done

if "$dry_run"; then
    printf '\nDry run complete: %s variants.\n' "${#selected[@]}"
    exit 0
fi
printf '\nKnob-matrix batch done: %s complete, %s failed. Results: %s\n' "$completed" "$failed" "$output"
printf 'Next: bash T3/legacy/screen_matrix.py --batch %s (MuJoCo screening at it2/it4/final).\n' "$output"
((failed == 0)) || exit 1
