#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf 'Usage: bash T3/legacy/train_straight.sh [--wandb | --wandb-online] [--no-validation] [ITERATIONS [STRAIGHTNESS_WEIGHT]]\n'
    printf 'Overnight: bash T3/legacy/train_straight.sh [--wandb | --wandb-online] --night-hours HOURS [--from-batch DIR] [ITERATIONS [STRAIGHTNESS_WEIGHT]]\n'
    printf 'Defaults: up to 400 iterations per arm, straightness weight 0.5.\n'
    printf 'Use --no-validation to skip Isaac Gym validation and select a policy in MuJoCo.\n'
}

logging=
validation=true
night_hours=
first_batch=
while (($#)); do
    case "$1" in
        -h|--help) usage; exit 0 ;;
        --wandb|--wandb-online)
            if [[ -n "$logging" ]]; then
                usage >&2
                exit 2
            fi
            logging=$1
            ;;
        --no-validation) validation=false ;;
        --night-hours|--from-batch)
            (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || { usage >&2; exit 2; }
            case "$1" in
                --night-hours) night_hours=$2 ;;
                --from-batch) first_batch=$2 ;;
            esac
            shift
            ;;
        *) break ;;
    esac
    shift
done
repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
iterations=${1:-400}
weight=${2:-0.5}
if (($# > 2)) || [[ ! "$iterations" =~ ^[1-9][0-9]*$ ]]; then
    usage >&2
    exit 2
fi
if [[ -n "$night_hours" ]]; then
    [[ "$night_hours" =~ ^[1-9][0-9]*$ ]] && "$validation" || {
        printf 'Overnight branching requires a positive --night-hours and Isaac validation.\n' >&2
        exit 2
    }
    command -v timeout >/dev/null || { printf 'Overnight mode requires GNU timeout.\n' >&2; exit 1; }
    if [[ -n "$first_batch" ]]; then
        first_batch=$(cd -- "$first_batch" && pwd) || exit 2
    fi
elif [[ -n "$first_batch" ]]; then
    printf '%s\n' '--from-batch requires --night-hours' >&2
    exit 2
fi
command -v python3.8 >/dev/null || { printf 'Install Python 3.8 first (see T3/TRAINING.md).\n' >&2; exit 1; }
if ! python3.8 -c 'import math, sys; w = float(sys.argv[1]); sys.exit(not (math.isfinite(w) and w > 0))' "$weight" 2>/dev/null; then
    printf 'Straightness weight must be positive and finite.\n' >&2
    exit 2
fi

output="$repo/output/t3-training"
mkdir -p -- "$output"
batch=$(mktemp -d "$output/straightness-$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
common=(--envs 1024 --forward-speed-range 0.6 0.6)
if "$validation"; then
    common+=(--eval-every 100 --eval-envs 16 --early-stopping-rounds 2)
fi
common+=(--target-kl 0.02)
if [[ -n "$logging" ]]; then
    common+=("$logging")
fi
export WANDB_RUN_GROUP="${WANDB_RUN_GROUP:-${batch##*/}}"

choose_continuation() {
    python3.8 - "$1" "$batch/decision.json" <<'PY'
import json
import math
import re
import sys
from pathlib import Path

source, decision_path = map(Path, sys.argv[1:])


def read_results(arm):
    summaries = sorted((source / arm).glob('run-*/validation-summary.json'))
    if not summaries:
        return []
    ledger = summaries[-1].parent / 'validation.jsonl'
    rows = []
    for line in ledger.read_text().splitlines():
        row = json.loads(line)
        name = row['checkpoint']
        if not re.fullmatch(r'ac_weights_\d{6,}\.pt', name):
            continue
        path = ledger.parent / 'checkpoints' / name
        metrics = [row[key] for key in ('median_time_to_3m_s', 'median_max_cross_track_m', 'worst_max_cross_track_m')]
        successes = row['success_count']
        measured = all(isinstance(metric, (int, float)) and math.isfinite(metric) and metric >= 0
                       for metric in metrics)
        if path.is_file() and path.stat().st_size and (successes == 0 or measured):
            rows.append(dict(arm=arm, checkpoint=str(path), iteration=row['iteration'],
                             successes=successes, time=metrics[0], drift=metrics[1], worst=metrics[2]))
    return rows


def rank(row):
    return (-row['successes'], row['drift'], row['time'])


def preserves_gait(row, reference):
    return (row['successes'] >= reference['successes'] and row['time'] <= 1.10 * reference['time']
            and row['worst'] <= reference['worst'])


decision = dict(source=str(source), benchmark='isolated Isaac Gym', branch='insufficient_results')
try:
    arms = {name: read_results(name) for name in ('straightness', 'control')}
    baselines = {name: next((row for row in rows if row['iteration'] == 0), None) for name, rows in arms.items()}
    if (all(row and row['successes'] > 0 for row in baselines.values())
            and all(any(row['iteration'] > 0 for row in rows) for rows in arms.values())):
        stock = baselines['straightness']
        safe = {name: [row for row in rows if row['iteration'] > 0 and preserves_gait(row, baselines[name])]
                for name, rows in arms.items()}
        control = min([baselines['control']] + safe['control'], key=rank)
        strong = [row for row in safe['straightness'] if preserves_gait(row, control)
                  and row['drift'] < stock['drift'] and row['drift'] < control['drift']
                  and row['drift'] <= 0.90 * min(stock['drift'], control['drift'])]
        trained = safe['straightness'] + safe['control']
        selected = min(strong or trained or [stock], key=rank)
        decision.update(branch='strong' if strong else 'conservative', start=selected, stock=stock, control=control)
except (OSError, KeyError, TypeError, ValueError) as error:
    decision['error'] = str(error)

decision_path.write_text(json.dumps(decision, indent=2) + '\n')
print(decision['branch'])
if 'start' in decision:
    print(decision['start']['checkpoint'])
PY
}

run_night() {
    local deadline=$((SECONDS + night_hours * 3600)) slots_left=4
    local checkpoint decision branch weak ramp patience completed=0
    local next_iterations=$((iterations * 3))

    run_stage() {
        local label=$1 steps=$2
        local cap left limit
        shift 2
        left=$((deadline - SECONDS - 15))
        cap=$((steps * 4 + 480))
        limit=$((left / slots_left - 15))
        slots_left=$((slots_left - 1))
        if ((limit > cap)); then limit=$cap; fi
        if ((limit < 60)); then
            printf 'Time budget exhausted before %s.\n' "$label"
            return 1
        fi
        printf '\n%s | up to %s iterations | time limit %ss\n' "$label" "$steps" "$limit"
        WANDB_NAME="${batch##*/}-$label" timeout --signal=INT --kill-after=15s "${limit}s" \
            bash "$repo/T3/legacy/train.sh" "${common[@]}" --iterations "$steps" --output "$batch/$label" "$@" || {
                printf '%s stopped before export.\n' "$label" >&2
                return 1
            }
    }

    run_continuation() {
        local label=$1
        shift
        if run_stage "$label" "$next_iterations" --seed 43 --learning-rate 2.5e-5 \
                --checkpoint "$checkpoint" "$@"; then
            completed=$((completed + 1))
        fi
    }

    printf 'Night results: %s\n' "$batch"
    if [[ -z "$first_batch" ]]; then
        run_stage straightness "$iterations" --seed 42 --learning-rate 5e-5 --straightness-weight "$weight" ||
            printf 'Straightness arm failed. Recording the control before making a decision.\n'
        run_stage control "$iterations" --seed 42 --learning-rate 5e-5 --straightness-weight 0 ||
            printf 'Control arm failed.\n'
        first_batch=$batch
    else
        slots_left=2
    fi

    decision=$(choose_continuation "$first_batch")
    branch=${decision%%$'\n'*}
    printf '\nIsaac decision: %s. Details: %s/decision.json\n' "$branch" "$batch"
    if [[ "$branch" == insufficient_results ]]; then
        printf 'Both first-stage arms need a baseline with a successful episode and a completed trained evaluation.\n' >&2
        return 1
    fi
    checkpoint=${decision#*$'\n'}
    printf 'Both continuations start from: %s\n' "$checkpoint"
    if [[ "$branch" == strong ]]; then
        run_continuation continuation --straightness-weight "$weight"
        run_continuation continuation-anchored --straightness-weight "$weight" --reference-kl-weight 0.02
    else
        weak=$(python3.8 -c 'import sys; print(float(sys.argv[1]) / 2)' "$weight")
        ramp=$((iterations / 2))
        if ((ramp < 1)); then ramp=1; fi
        patience=$(((ramp + 99) / 100 + 2))
        local gentle=(--early-stopping-rounds "$patience" --straightness-weight "$weak" --reference-kl-weight 0.02)
        run_continuation gentle-anchored "${gentle[@]}"
        run_continuation gentle-curriculum "${gentle[@]}" --straightness-ramp "$ramp"
    fi
    printf '\nNight queue finished. Continuations exported: %s/2. Results: %s\n' "$completed" "$batch"
    ((completed > 0))
}

(
    if [[ -n "$night_hours" ]]; then
        run_night
        exit "$?"
    fi
    common+=(--iterations "$iterations" --learning-rate 5e-5 --seed 42)
    printf 'A/B results: %s\n' "$batch"
    printf 'Both runs start from published Walk These Ways weights.\n'
    if ! "$validation"; then
        printf 'Isaac Gym validation is disabled. Select a policy in MuJoCo.\n'
    fi
    printf '\nStraightness arm, reward weight %s\n' "$weight"
    WANDB_NAME="${batch##*/}-straightness" bash "$repo/T3/legacy/train.sh" "${common[@]}" \
        --straightness-weight "$weight" --output "$batch/straightness" &&
    printf '\nControl arm, reward weight 0\n' &&
    WANDB_NAME="${batch##*/}-control" bash "$repo/T3/legacy/train.sh" "${common[@]}" \
        --straightness-weight 0 --output "$batch/control" &&
    printf '\nBoth runs exported. Results: %s\n' "$batch"
) | tee "$batch/batch.log"
