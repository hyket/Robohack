#!/usr/bin/env bash
# T3 swarm orchestrator: run both variant matrices (knobs K1-K12 + designs D1-D9),
# then screen every survivor's early/final checkpoints in native MuJoCo and print
# one ranked table. Survivors = variants that do NOT degrade the gait by it4 and
# track the commanded speed better than v0. Train RMSE is deliberately ignored.
#
# Usage (WSL Ubuntu 20.04 / RTX 3060, prepared Isaac Gym cache, v0 .pt checkpoint):
#   bash T3/legacy/run_matrix.sh --checkpoint PATH/ac_weights_000200.pt \
#        [--matrix knobs|design|both] [--iterations N] [--envs N] \
#        [--isaac-gym PATH] [--cache PATH] [--output PATH] \
#        [--screen-python PATH] [--skip-screen] [--wandb] [--dry-run]
#
# --screen-python: interpreter with torch for .pt->.npz conversion (default python3).
# Screening itself needs only numpy + mujoco (any python3 with those installed).
set -euo pipefail

t3_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$t3_dir/../.." && pwd)

matrix=both
iterations=12
envs=1024
checkpoint=
isaac=
cache=
output=
screen_python="${SCREEN_PYTHON:-python3}"
skip_screen=false
wandb=false
dry_run=false
extra=()

usage() {
    cat <<'EOF'
Usage: bash T3/legacy/run_matrix.sh --checkpoint PT [options]

  --checkpoint PT     v0 ac_weights_000200.pt (REQUIRED, SHA-256 verified)
  --matrix WHICH      knobs | design | both (default both)
  --iterations N      PPO iterations per variant, 10-15 band (default 12)
  --envs N            parallel environments (default 1024)
  --isaac-gym PATH    Isaac Gym archive/dir for train.sh
  --cache PATH        dependency cache
  --output PATH       batch parent dir (default output/t3-training/swarm-<ts>)
  --screen-python P   torch-enabled interpreter for checkpoint conversion
  --skip-screen       train only, screen later with T3/legacy/screen_matrix.py --runs
  --wandb             offline W&B per run
  --dry-run           print resolved commands, train nothing
  -h, --help          this help
EOF
}
die() { printf 'T3 swarm: %s\n' "$*" >&2; exit 1; }

while (($#)); do
    case "$1" in
        --checkpoint|--matrix|--iterations|--envs|--isaac-gym|--cache|--output|--screen-python)
            (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || die "missing value for $1"
            case "$1" in
                --checkpoint) checkpoint=$2 ;;
                --matrix) matrix=$2 ;;
                --iterations) iterations=$2 ;;
                --envs) envs=$2 ;;
                --isaac-gym) isaac=$2 ;;
                --cache) cache=$2 ;;
                --output) output=$2 ;;
                --screen-python) screen_python=$2 ;;
            esac
            shift 2 ;;
        --skip-screen) skip_screen=true; shift ;;
        --wandb) wandb=true; shift ;;
        --dry-run) dry_run=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) extra+=("$1"); shift ;;
    esac
done

[[ "$matrix" == knobs || "$matrix" == design || "$matrix" == both ]] || die '--matrix must be knobs, design or both'
[[ -n "$checkpoint" ]] || die 'pass --checkpoint PATH to v0 ac_weights_000200.pt'
[[ -s "$checkpoint" ]] || die "checkpoint not found: $checkpoint"

if [[ -z "$output" ]]; then
    output="$repo/output/t3-training/swarm-$(date -u +%Y%m%dT%H%M%SZ)"
fi
mkdir -p -- "$output"
output=$(cd -- "$output" && pwd)

common=(--checkpoint "$checkpoint" --iterations "$iterations" --envs "$envs" --output "$output")
[[ -z "$isaac" ]] || common+=(--isaac-gym "$isaac")
[[ -z "$cache" ]] || common+=(--cache "$cache")
"$wandb" && common+=(--wandb)
"$dry_run" && common+=(--dry-run)

run_batch() {
    local script=$1 label=$2
    printf '\n########## %s ##########\n' "$label"
    bash "$t3_dir/$script" "${common[@]}" "${extra[@]}"
}

train_failed=0
if [[ "$matrix" == knobs || "$matrix" == both ]]; then
    run_batch train_matrix_knobs.sh "KNOB MATRIX K1-K12" || train_failed=1
fi
if [[ "$matrix" == design || "$matrix" == both ]]; then
    run_batch train_matrix_design.sh "DESIGN MATRIX D1-D9" || train_failed=1
fi

if "$dry_run"; then
    printf '\nDry run complete.\n'
    exit 0
fi
if "$skip_screen"; then
    printf '\nTraining done (failed batches: %s). Screen later:\n' "$train_failed"
    printf '  python3 T3/legacy/screen_matrix.py --runs %s/*/seed*/run-* --iterations 2 4 6 10 --json %s/screen.json\n' "$output" "$output"
    exit "$train_failed"
fi

# Collect every run dir that produced checkpoints and screen it2/it4/final.
mapfile -t run_dirs < <(find "$output" -type d -name 'run-*' -path '*/seed*' | sort)
if ((${#run_dirs[@]} == 0)); then
    die 'no run directories with checkpoints found under '"$output"
fi
printf '\n########## MuJoCo SCREENING (%s runs) ##########\n' "${#run_dirs[@]}"
SCREEN_PYTHON="$screen_python" python3 "$t3_dir/screen_matrix.py" \
    --runs "${run_dirs[@]}" --iterations 2 4 "$iterations" \
    --json "$output/screen.json" || train_failed=1

printf '\nSwarm done. Full results: %s/screen.json\n' "$output"
printf 'Survivors ranked above; continue the best with T3/train.sh --checkpoint <its ac_weights_last.pt>.\n'
exit "$train_failed"
