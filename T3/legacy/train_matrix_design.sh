#!/usr/bin/env bash
# T3 design-matrix swarm: short fine-tunes of Walk These Ways from v0, each with a
# DIFFERENT reward design (not just re-weighted pilot v2). Pilot v2 degraded because
# its course penalty was subtracted AFTER the Ji22 exp-clipping (rew_buf.sub_ after
# rew_buf_pos*exp(rew_buf_neg/sigma_rew_neg)), so a nominal weight-1 penalty acted
# ~20x stronger than the bounded positive walking terms and crushed the gait while
# train RMSE kept falling. These variants move the course/straightness terms to the
# other side of the clip, restore a positive bonus, or isolate the adaptation module.
#
# Every variant: seeds 42 AND 43, hard reference-KL gate 0.05, isolated Isaac eval
# every 5 iterations, a numbered checkpoint saved EVERY iteration. Default 12 PPO
# iterations (10-15 band). Each run gets its own output subdir + experiment.txt.
#
# Usage (WSL Ubuntu 20.04 / RTX 3060, prepared Isaac Gym cache, v0 .pt checkpoint):
#   bash T3/legacy/train_matrix_design.sh --checkpoint PATH/ac_weights_000200.pt \
#        [--variants D1,D2,...] [--iterations N] [--envs N] [--isaac-gym PATH] \
#        [--cache PATH] [--output PATH] [--wandb] [--dry-run] [extra train.sh flags]
#
# D10 (residual head over a frozen actor) is intentionally NOT run: actor_body is a
# monolithic nn.Sequential MLP with no residual branch, so adding one would require
# invasive changes to actor_critic.py, checkpoint load/export and the TorchScript
# paths — against the minimal-change mandate. See T3/EXPERIMENTS.md (design matrix).
set -euo pipefail

t3_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$t3_dir/../.." && pwd)

variants="D1,D2,D3,D4,D5,D6,D7,D8,D9"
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
Usage: bash T3/legacy/train_matrix_design.sh [options]

  --checkpoint PT     starting v0 ac_weights checkpoint (REQUIRED; SHA-256 verified
                      against v0-ppo-control-200, same anchor as pilot v2)
  --variants LIST     comma-separated subset of D1..D9 (default all nine; D10 skipped)
  --iterations N      PPO iterations per run, 10-15 band (default 12)
  --envs N            parallel environments (default 1024)
  --isaac-gym PATH    Isaac Gym Preview 4 archive/dir, passed to train.sh if uncached
  --cache PATH        dependency cache (default train.sh ~/.cache/robohack-t3)
  --output PATH       batch parent dir (default output/t3-training/matrix-design-<ts>)
  --wandb             record an offline W&B run per variant/seed
  --dry-run           print the resolved train.sh command per run without training
  -h, --help          this help

Variants (each runs seeds 42 and 43, KL gate 0.05, eval every 5, save every iter):
  D1  course penalty PRE-clip + only_positive_rewards (upstream base clip at 0)
  D2  course as POSITIVE exp(-e^2/sigma) bonus, body tracking 0
  D3  D2 + straightness as a negative reward-scale term PRE-clip
  D4  full upstream body tracking (1.0) + course bonus 0.3 as an ADD-ON
  D5  D2 reward + command curriculum: 0.4-0.6 for first 5 iters, then 0.1-0.6
  D6  D2 reward + FROZEN adaptation module (adaptation LR 0)
  D7  D2 reward + soft reference-KL anchor 0.01 alongside the hard 0.05 gate
  D8  D2 reward + tighter per-update target_kl 0.01, LR 2.5e-5, adaptation 1e-5
  D9  D2 reward with wider sigma 0.5 + straightness 0.1 (post-clip)
EOF
}
die() { printf 'T3 matrix: %s\n' "$*" >&2; exit 1; }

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
((iterations >= 10 && iterations <= 15)) || die '--iterations must be in the 10-15 band for the design matrix'
[[ -n "$checkpoint" ]] || die 'pass --checkpoint PATH to the v0 ac_weights_000200.pt (v0-ppo-control-200)'
[[ -s "$checkpoint" ]] || die "checkpoint not found: $checkpoint"
checkpoint=$(realpath -- "$checkpoint")
printf '%s  %s\n' 1bc773028d8f62a3dadb8587380c48216d98fb9773c50b5b9cf48707a3d6b5ac "$checkpoint" |
    sha256sum -c - >/dev/null || die 'checkpoint SHA-256 mismatch; expected v0-ppo-control-200'

# Resolve and validate the variant subset (D10 is documented as skipped, not runnable).
IFS=',' read -r -a requested <<< "$variants"
selected=()
for v in "${requested[@]}"; do
    v=${v^^}
    case "$v" in
        D1|D2|D3|D4|D5|D6|D7|D8|D9) selected+=("$v") ;;
        D10) printf 'T3 matrix: D10 skipped — actor_body is a monolithic MLP, no residual branch; see EXPERIMENTS.md\n' >&2 ;;
        *) die "unknown variant $v (expected D1..D9; D10 is skipped by design)" ;;
    esac
done
((${#selected[@]})) || die 'no runnable variants selected'

# No manual controller shaping: the matrix must run with the stock controller env.
unset T3_FORWARD_BOOST_MPS T3_START_RAMP_S T3_LATERAL_BIAS_MPS

if [[ -z "$output" ]]; then
    output="$repo/output/t3-training/matrix-design-$(date -u +%Y%m%dT%H%M%SZ)"
fi
mkdir -p -- "$output"
output=$(cd -- "$output" && pwd)
export WANDB_RUN_GROUP="${WANDB_RUN_GROUP:-${output##*/}}"

# Per-variant reward design. Common to all: commands 0.1-0.6, hard KL gate 0.05,
# per-update target_kl 0.02 (D8 overrides), eval every 5, save every iteration,
# policy LR 5e-5 (D8 overrides), adaptation LR 1e-4 (D6/D8 override).
variant_args() {
    case "$1" in
        D1) printf '%s\n' --course-reward-mode pre_clip --only-positive-rewards \
                --course-tracking-weight 1 --body-tracking-weight 0 --straightness-weight 0 ;;
        D2) printf '%s\n' --course-reward-mode bonus \
                --course-tracking-weight 1 --body-tracking-weight 0 --straightness-weight 0 ;;
        D3) printf '%s\n' --course-reward-mode bonus --straightness-pre-clip \
                --course-tracking-weight 1 --body-tracking-weight 0 --straightness-weight 0.25 ;;
        D4) printf '%s\n' --course-reward-mode bonus \
                --course-tracking-weight 0.3 --body-tracking-weight 1 --straightness-weight 0 ;;
        D5) printf '%s\n' --course-reward-mode bonus --command-curriculum-iters 5 --command-curriculum-min 0.4 \
                --course-tracking-weight 1 --body-tracking-weight 0 --straightness-weight 0 ;;
        D6) printf '%s\n' --course-reward-mode bonus --adaptation-lr 0 \
                --course-tracking-weight 1 --body-tracking-weight 0 --straightness-weight 0 ;;
        D7) printf '%s\n' --course-reward-mode bonus --reference-kl-weight 0.01 \
                --course-tracking-weight 1 --body-tracking-weight 0 --straightness-weight 0 ;;
        D8) printf '%s\n' --course-reward-mode bonus --target-kl 0.01 --learning-rate 2.5e-5 --adaptation-lr 1e-5 \
                --course-tracking-weight 1 --body-tracking-weight 0 --straightness-weight 0 ;;
        D9) printf '%s\n' --course-reward-mode bonus --course-tracking-sigma 0.5 \
                --course-tracking-weight 1 --body-tracking-weight 0 --straightness-weight 0.1 ;;
    esac
}

variant_desc() {
    case "$1" in
        D1) echo 'course penalty PRE-clip + only_positive_rewards (upstream base clip at 0)' ;;
        D2) echo 'course POSITIVE exp(-e^2/sigma) bonus, body tracking 0' ;;
        D3) echo 'D2 + straightness negative reward-scale term PRE-clip (0.25)' ;;
        D4) echo 'full upstream body tracking 1.0 + course bonus 0.3 add-on' ;;
        D5) echo 'D2 + command curriculum 0.4-0.6 first 5 iters then 0.1-0.6' ;;
        D6) echo 'D2 + frozen adaptation module (adaptation LR 0)' ;;
        D7) echo 'D2 + soft reference-KL anchor 0.01 alongside hard 0.05 gate' ;;
        D8) echo 'D2 + target_kl 0.01, policy LR 2.5e-5, adaptation LR 1e-5' ;;
        D9) echo 'D2 wider sigma 0.5 + straightness 0.1 post-clip' ;;
    esac
}

printf 'Design-matrix batch: %s\n' "$output"
printf 'Variants: %s | iterations %s | envs %s | seeds 42,43 | KL gate 0.05 | eval every 5 | save every iter\n' \
    "${selected[*]}" "$iterations" "$envs"
printf 'Starting checkpoint: %s\n' "$checkpoint"

completed=0
failed=0
for v in "${selected[@]}"; do
    mapfile -t vargs < <(variant_args "$v")
    for seed in 42 43; do
        label="$v-seed$seed"
        run_output="$output/$v/seed$seed"
        common=(--checkpoint "$checkpoint" --iterations "$iterations" --envs "$envs" --seed "$seed"
                --learning-rate 5e-5 --target-kl 0.02 --forward-speed-range 0.1 0.6
                --reference-kl-max 0.05 --eval-every 5 --eval-envs 16 --early-stopping-rounds 0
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
        # pipefail would let tee mask train.sh's exit status; capture PIPESTATUS[0].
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
    printf '\nDry run complete: %s variants x 2 seeds.\n' "${#selected[@]}"
    exit 0
fi
printf '\nDesign-matrix batch done: %s complete, %s failed. Results: %s\n' "$completed" "$failed" "$output"
printf 'Next: paired MuJoCo/ROS series at 0.1/0.2/0.4/0.6 m/s vs v0 per variant (see T3/legacy/EXPERIMENTS.md).\n'
((failed == 0)) || exit 1
