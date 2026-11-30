#!/usr/bin/env bash
# T3 night 1: distillation swarm (GPU) + validated-tuning check of v0 (CPU).
# One command, no manual steps. Run from anywhere:
#   bash T3_gpt/run_night1.sh
#
# Requirements:
#   - MuJoCo 3.3.7 + pinned public simulator next to T3 (same env that ran the matrix);
#     if collect/screen must use a different interpreter than training, set T3_NATIVE_PYTHON.
#   - PyTorch with CUDA for training (run.sh honours T3_GPT_PYTHON).
#   - T3_gpt/data/v0-ppo-control-200.npz, OR the weights reachable at
#     output/t3-training/model-catalog/weights/, OR pass the path as $1.
#
# Stages (each failure is recorded, the rest still runs):
#   data       collect paired demonstrations (skipped if dataset already exists)
#   train      10 distillation variants x 8 epochs on GPU
#   rank       native MuJoCo screen, relaxed veto (ranking signal, not acceptance)
#   finalists  top-3 by mean fixed RMSE (regardless of veto) -> strict --confirm screen
#   validated  v0 under battle tuning (boost/ramp/bias defaults) fixed + profile
#   archive    zip of all JSON/logs + separate weights zip; paths printed at the end
set -uo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$here/.." && pwd)
cd -- "$repo"

die() { printf 'night1: %s\n' "$*" >&2; exit 1; }
[[ -f T3_gpt/train.py && -f T3_gpt/screen.py && -f T3_gpt/collect.py ]] || die 'run from a repo checkout with T3_gpt/'

# Native-MuJoCo interpreter (collect + screen + stress). Training uses run.sh's own logic.
native_python=${T3_NATIVE_PYTHON:-${T3_GPT_PYTHON:-python3}}
command -v "$native_python" >/dev/null || [[ -x "$native_python" ]] || die "native python not found: $native_python"

# Baseline weights: explicit arg > suite data dir > model catalog.
baseline=${1:-}
if [[ -z "$baseline" ]]; then
    for path in T3_gpt/data/v0-ppo-control-200.npz \
                output/t3-training/model-catalog/weights/v0-ppo-control-200.npz; do
        if [[ -s "$path" ]]; then baseline="$path"; break; fi
    done
fi
[[ -n "$baseline" && -s "$baseline" ]] || die 'v0-ppo-control-200.npz not found; pass its path as the first argument'
mkdir -p T3_gpt/data
if [[ "$(realpath "$baseline")" != "$(realpath T3_gpt/data/v0-ppo-control-200.npz 2>/dev/null || echo none)" ]]; then
    cp -n -- "$baseline" T3_gpt/data/v0-ppo-control-200.npz
fi
baseline=T3_gpt/data/v0-ppo-control-200.npz

batch="output/t3-training/t3-night1-$(date -u +%Y%m%dT%H%M%SZ)"
mkdir -p "$batch"
batch=$(cd -- "$batch" && pwd)
log="$batch/run.log"
printf 'Results: %s\nCommit: %s\nStart (UTC): %s\n' \
    "$batch" "$(git rev-parse --short HEAD 2>/dev/null || echo unknown)" "$(date -u +%FT%TZ)" | tee "$log"
if command -v nvidia-smi >/dev/null; then nvidia-smi -L | tee -a "$log" || :; fi

run_stage() {
    local stage="$1"; shift
    printf '\n=== %s | %s UTC ===\n' "$stage" "$(date -u +%T)" | tee -a "$log"
    if "$@" </dev/null 2>&1 | tee -a "$log"; then
        printf '%s=0\n' "$stage" | tee -a "$log" "$batch/status.txt"
        return 0
    else
        local codes=("${PIPESTATUS[@]}")
        printf '%s=%s\n' "$stage" "${codes[0]}" | tee -a "$log" "$batch/status.txt"
        return 1
    fi
}

failed=0

# 1. Demonstrations (CPU, native MuJoCo). Skipped when the bundled dataset exists.
if [[ -s T3_gpt/data/demonstrations.npz ]]; then
    printf '\n=== data | skipped: T3_gpt/data/demonstrations.npz already present ===\n' | tee -a "$log"
else
    run_stage data "$native_python" T3_gpt/collect.py \
        --weights "$baseline" --output T3_gpt/data/demonstrations.npz --workers 4 || failed=1
fi

# 2. Distillation training (GPU). All 10 variants, 8 epochs.
train_dir="$batch/gpt"
if [[ -s T3_gpt/data/demonstrations.npz ]]; then
    run_stage train bash T3_gpt/run.sh --output "$train_dir" || failed=1
else
    printf 'train=skipped (no dataset)\n' | tee -a "$log" "$batch/status.txt"; failed=1
fi

# 3. Ranking screen: relaxed veto so the swarm gives signal instead of rejecting all.
rank_dir="$batch/screen-rank"
if compgen -G "$train_dir/*.npz" >/dev/null; then
    run_stage rank "$native_python" T3_gpt/screen.py \
        --baseline "$baseline" --candidates "$train_dir" --output "$rank_dir" \
        --speed-tolerance 0.01 --lateral-tolerance 0.01 --minimum-improvement 0.003 || failed=1

    # 4. Finalists: top-3 by mean fixed RMSE (veto-independent), strict confirm screen.
    finalists="$batch/finalists"
    mkdir -p "$finalists"
    "$native_python" - "$rank_dir/summary.json" "$train_dir" "$finalists" <<'PY' 2>&1 | tee -a "$log"
import json, shutil, sys
from pathlib import Path
summary, train_dir, out = map(Path, sys.argv[1:4])
report = json.loads(summary.read_text())
scored = [(m, c) for m, c in report['candidates'].items()
          if isinstance(c.get('mean_fixed_rmse_mps'), (int, float))]
scored.sort(key=lambda item: (item[1]['mean_fixed_rmse_mps'], item[0]))
for model, cand in scored[:3]:
    src = train_dir / f'{model}.npz'
    if src.is_file():
        shutil.copy2(src, out / src.name)
        print(f"finalist {model}: mean_fixed_rmse={cand['mean_fixed_rmse_mps']:.5f} "
              f"eligible={cand.get('eligible')}")
PY
    if compgen -G "$finalists/*.npz" >/dev/null; then
        run_stage finalists "$native_python" T3_gpt/screen.py \
            --baseline "$baseline" --candidates "$finalists" \
            --output "$batch/screen-confirm" --confirm || failed=1
    else
        printf 'finalists=skipped (no scored candidates)\n' | tee -a "$log" "$batch/status.txt"
    fi
else
    printf 'rank=skipped (no trained weights)\n' | tee -a "$log" "$batch/status.txt"; failed=1
fi

# 5. v0 under battle tuning (controller defaults 0.24/0.65/+0.06): the missing baseline
#    for judging matrix candidates later. Fixed covers 0.2/0.4/0.6 + profile.
run_stage validated-fixed "$native_python" T3/stress_native.py \
    --weights "$baseline" --speed-test fixed --tuning validated \
    --output "$batch/v0-validated-fixed" || failed=1
run_stage validated-profile "$native_python" T3/stress_native.py \
    --weights "$baseline" --speed-test profile --tuning validated \
    --output "$batch/v0-validated-profile" || failed=1

printf '\nEnd (UTC): %s\n' "$(date -u +%FT%TZ)" | tee -a "$log"

# 6. Archive: text artefacts in one zip, unique NPZ weights in another.
"$native_python" - "$batch" <<'PY' | tee -a "$log"
import hashlib, sys
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

batch = Path(sys.argv[1])
archive = batch.with_suffix('.zip')
weights_archive = batch.with_name(f'{batch.name}-weights.zip')
text_suffixes = {'.log', '.json', '.jsonl', '.txt', '.csv', '.tsv'}
weights = {}
with ZipFile(archive, 'x', compression=ZIP_DEFLATED, compresslevel=3) as bundle, \
     ZipFile(weights_archive, 'x', compression=ZIP_DEFLATED, compresslevel=3) as exports:
    for path in sorted(batch.rglob('*')):
        if not path.is_file():
            continue
        name = str(Path(batch.name) / path.relative_to(batch))
        if path.suffix in text_suffixes:
            bundle.write(path, name)
        elif path.suffix == '.npz':
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest not in weights:
                weights[digest] = name
                exports.write(path, name)
print(f'Archive to send: {archive}')
if weights:
    print(f'Weights for MuJoCo: {weights_archive}')
else:
    weights_archive.unlink()
PY
exit "$failed"