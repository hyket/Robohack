#!/usr/bin/env bash
# T3 night 1: distillation swarm (GPU) + validated-tuning check of v0 (CPU).
# One command, no manual steps. Run from the repo root:
#   bash T3/training/run_night1.sh
#
# Self-bootstrapping:
#   - native venv (numpy + mujoco 3.3.7) at ~/.cache/robohack-t3/native-venv
#   - train venv (torch CUDA + numpy) at ~/.cache/robohack-t3/venv (run.sh default)
#   - pinned public simulator cloned to output/simulator/ when missing
# Override interpreters with T3_NATIVE_PYTHON / T3_GPT_PYTHON if you already have envs.
#
# Baseline weights: T3/training/data/v0-ppo-control-200.npz (shipped in the repo),
# or output/t3-training/model-catalog/weights/, or pass a path as $1.
#
# Stages (each failure is recorded, the rest still runs):
#   data       collect paired demonstrations (skipped if dataset already exists)
#   train      10 distillation variants x 8 epochs on CUDA or CPU
#   rank       native MuJoCo screen, relaxed veto (ranking signal, not acceptance)
#   finalists  top-3 by mean fixed RMSE (regardless of veto) -> strict --confirm screen
#   validated  v0 under battle tuning (boost/ramp/bias defaults) fixed + profile
#   archive    zip of all JSON/logs + separate weights zip; paths printed at the end
set -uo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(cd -- "$here/../.." && pwd)
cd -- "$repo"

die() { printf 'night1: %s\n' "$*" >&2; exit 1; }
[[ -f T3/training/train.py && -f T3/training/screen.py && -f T3/training/collect.py ]] || die 'run from a repo checkout with T3/training/'

cache_root="${XDG_CACHE_HOME:-$HOME/.cache}/robohack-t3"

# --- pick a python for new venvs: newest in the 3.9..3.12 window.
# Floor: mujoco 3.3.7 wheels start at cp39. Ceiling: torch cu124 wheels
# stop at cp313 and numpy 2.1.3 at cp313; conda-forge base may be 3.14.
pick_python() {
    local best='' best_ver='' cand ver
    for cand in python3.12 python3.11 python3.10 python3.9 python3; do
        command -v "$cand" >/dev/null 2>&1 || continue
        ver=$("$cand" -c 'import sys; print("%d%02d" % sys.version_info[:2])' 2>/dev/null) || continue
        [[ "$ver" -ge 309 && "$ver" -le 312 ]] || continue
        if [[ -z "$best_ver" || "$ver" -gt "$best_ver" ]]; then best="$cand"; best_ver="$ver"; fi
    done
    printf '%s' "$best"
}

venv_python=$(pick_python)
if [[ -z "$venv_python" ]]; then
    # No system python >= 3.9 (e.g. Ubuntu 20.04 focal, deadsnakes dropped it).
    # Bootstrap a private one via Miniforge into the cache; no sudo needed.
    mf_root="$cache_root/miniforge3"
    if [[ ! -x "$mf_root/bin/python" ]]; then
        printf 'night1: no python >= 3.9; bootstrapping Miniforge into %s\n' "$mf_root"
        mf_installer="$cache_root/miniforge-installer.sh"
        mkdir -p "$cache_root"
        curl -fsSL 'https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-x86_64.sh' -o "$mf_installer" \
            || die 'Miniforge download failed; check network'
        bash "$mf_installer" -b -p "$mf_root" || die 'Miniforge install failed'
        rm -f -- "$mf_installer"
    fi
    if ! "$mf_root/bin/python" -c 'import sys; assert (3,9) <= sys.version_info[:2] <= (3,12)' 2>/dev/null; then
        "$mf_root/bin/conda" install -y -q 'python=3.11' || die 'conda python=3.11 install failed'
    fi
    export PATH="$mf_root/bin:$PATH"
    venv_python=$(pick_python)
fi
[[ -n "$venv_python" ]] || die 'no python >= 3.9 available and Miniforge bootstrap failed; install python3.11 manually'
printf 'night1: venv base python: %s (%s)\n' "$venv_python" "$("$venv_python" --version 2>&1)"

# --- ensure a venv has the given importable modules; create venv + pip install if needed.
# usage: ensure_env <venv_dir> <out_var> <module> [pip spec...]
ensure_env() {
    local venv="$1" outvar="$2" module="$3"; shift 3
    local py="$venv/bin/python"
    if [[ -x "$py" ]]; then
        local ver
        ver=$("$py" -c 'import sys; print("%d%02d" % sys.version_info[:2])' 2>/dev/null || echo 0)
        if [[ "$ver" -lt 309 || "$ver" -gt 312 ]]; then
            printf 'night1: venv %s python outside 3.9..3.12, recreating\n' "$venv"
            rm -rf -- "$venv"
            py="$venv/bin/python"
        fi
    fi
    if [[ ! -x "$py" ]]; then
        printf 'night1: creating venv %s\n' "$venv"
        "$venv_python" -m venv "$venv" || die "cannot create venv $venv (venv module missing? sudo apt install ${venv_python}-venv)"
    fi
    if ! "$py" -c "import $module" >/dev/null 2>&1; then
        printf 'night1: installing into %s: %s\n' "$venv" "$*"
        "$py" -m pip install --disable-pip-version-check --quiet "$@" \
            || die "pip install failed in $venv; check network or set the *_PYTHON override"
        "$py" -c "import $module" || die "module $module still missing in $venv after install"
    fi
    printf -v "$outvar" '%s' "$py"
}

# --- native interpreter: numpy + mujoco 3.3.7 (collect, screen, stress).
# numpy pin depends on the venv python: 1.26.4 wheels stop at cp312.
base_ver=$("$venv_python" -c 'import sys; print("%d%02d" % sys.version_info[:2])')
if [[ "$base_ver" -ge 313 ]]; then numpy_pin='numpy==2.1.3'; else numpy_pin='numpy==1.26.4'; fi
if [[ -n "${T3_NATIVE_PYTHON:-}" ]]; then
    native_python="$T3_NATIVE_PYTHON"
    "$native_python" -c 'import numpy, mujoco' || die 'T3_NATIVE_PYTHON lacks numpy/mujoco'
else
    ensure_env "$cache_root/native-venv" native_python mujoco "$numpy_pin" 'mujoco==3.3.7'
fi

# --- training interpreter: numpy + torch (CUDA on the 3060).
if [[ -n "${T3_GPT_PYTHON:-}" ]]; then
    train_python="$T3_GPT_PYTHON"
    "$train_python" -c 'import numpy, torch' || die 'T3_GPT_PYTHON lacks numpy/torch'
else
    ensure_env "$cache_root/venv" train_python numpy "$numpy_pin"
    if ! "$train_python" -c 'import torch' >/dev/null 2>&1; then
        printf 'night1: installing torch CUDA build (big download, few minutes)\n'
        "$train_python" -m pip install --disable-pip-version-check --quiet torch \
            --index-url https://download.pytorch.org/whl/cu124 \
            || die 'torch install failed; install torch manually or set T3_GPT_PYTHON'
    fi
fi
export T3_GPT_PYTHON="$train_python"
printf 'night1: native=%s train=%s\n' "$native_python" "$train_python" | tee /dev/stderr
device=$("$train_python" - <<'PY'
import sys
import torch
cuda_available = torch.cuda.is_available()
print(f'night1: torch {torch.__version__} cuda_available={cuda_available}', file=sys.stderr)
print('cuda' if cuda_available else 'cpu')
PY
) || die 'could not select a PyTorch device'
printf 'night1: training device=%s\n' "$device"

# --- pinned public simulator (scene.xml + bridge), cloned when missing.
sim_name='go1-simulator-public-3473f086fd8a111592b4b9d822500c79f20c811a'
sim_dir="output/simulator/$sim_name"
if [[ ! -f "$sim_dir/models/mujoco/unitree_go1/scene.xml" && ! -f "T3/$sim_name/models/mujoco/unitree_go1/scene.xml" ]]; then
    printf 'night1: fetching pinned simulator into %s\n' "$sim_dir"
    mkdir -p output/simulator
    git clone --quiet https://github.com/Urika000/go1-simulator-public.git "$sim_dir" \
        || die 'simulator clone failed; unpack it manually into output/simulator/'
    git -C "$sim_dir" checkout --quiet 3473f086fd8a111592b4b9d822500c79f20c811a \
        || die 'simulator pinned commit checkout failed'
fi
[[ -f "$sim_dir/models/mujoco/unitree_go1/scene.xml" || -f "T3/$sim_name/models/mujoco/unitree_go1/scene.xml" ]] \
    || die 'simulator scene.xml not found'

# Baseline weights: explicit arg > suite data dir > model catalog.
baseline=${1:-}
if [[ -z "$baseline" ]]; then
    for path in T3/training/data/v0-ppo-control-200.npz \
                output/t3-training/model-catalog/weights/v0-ppo-control-200.npz; do
        if [[ -s "$path" ]]; then baseline="$path"; break; fi
    done
fi
[[ -n "$baseline" && -s "$baseline" ]] || die 'v0-ppo-control-200.npz not found; pass its path as the first argument'
mkdir -p T3/training/data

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
if [[ -s T3/training/data/demonstrations.npz ]]; then
    printf '\n=== data | skipped: T3/training/data/demonstrations.npz already present ===\n' | tee -a "$log"
else
    run_stage data "$native_python" T3/training/collect.py \
        --weights "$baseline" --output T3/training/data/demonstrations.npz --workers 4 || failed=1
fi

# 2. Distillation training. All 10 variants, 8 epochs.
train_dir="$batch/gpt"
if [[ -s T3/training/data/demonstrations.npz ]]; then
    run_stage train bash T3/training/run.sh --weights "$baseline" --output "$train_dir" --device "$device" || failed=1
else
    printf 'train=skipped (no dataset)\n' | tee -a "$log" "$batch/status.txt"; failed=1
fi

# 3. Ranking screen: relaxed veto so the swarm gives signal instead of rejecting all.
rank_dir="$batch/screen-rank"
if compgen -G "$train_dir/*.npz" >/dev/null; then
    run_stage rank "$native_python" T3/training/screen.py \
        --baseline "$baseline" --candidates "$train_dir" --output "$rank_dir" \
        --speed-tolerance 0.01 --lateral-tolerance 0.01 --minimum-improvement 0.003 || failed=1

    # 4. Finalists: top-3 by mean fixed RMSE (veto-independent), strict confirm screen.
    finalists="$batch/finalists"
    mkdir -p "$finalists"
    if ! "$native_python" - "$rank_dir/summary.json" "$train_dir" "$finalists" <<'PY' 2>&1 | tee -a "$log"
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
    then
        failed=1
    fi
    finalist_outcome=not_evaluated
    if compgen -G "$finalists/*.npz" >/dev/null; then
        confirm_summary="$batch/screen-confirm/summary.json"
        run_stage finalists "$native_python" T3/training/screen.py \
            --baseline "$baseline" --candidates "$finalists" \
            --output "$batch/screen-confirm" --confirm || failed=1
        if [[ -s "$confirm_summary" ]]; then
            if ! finalist_outcome=$("$native_python" -c \
                'import json, sys; print(json.load(open(sys.argv[1]))["selection_status"])' "$confirm_summary"); then
                finalist_outcome=not_evaluated
                failed=1
            fi
        fi
    else
        printf 'finalists=skipped (no scored candidates)\n' | tee -a "$log" "$batch/status.txt"
    fi
    printf 'finalists_outcome=%s\n' "$finalist_outcome" | tee -a "$log" "$batch/status.txt"
else
    printf 'rank=skipped (no trained weights)\n' | tee -a "$log" "$batch/status.txt"; failed=1
    printf 'finalists_outcome=not_evaluated\n' | tee -a "$log" "$batch/status.txt"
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
