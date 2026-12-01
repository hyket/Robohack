#!/usr/bin/env bash
# Night 2: validated-tuning screening of night1 finalists.
#   bash T3_gpt/run_night2.sh
# Reuses the native venv + simulator bootstrap from run_night1.sh.
# Requires the night1 weights zip next to the repo or in output/t3-training/.
set -uo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
repo_root=$PWD

weights='T3_gpt/data/v0-ppo-control-200.npz'
[[ -f "$weights" ]] || { echo 'night2: v0 weights missing; git pull first'; exit 1; }

cache_root="${XDG_CACHE_HOME:-$HOME/.cache}/robohack-t3"

# --- python: same discovery as night1 (system 3.9..3.12 or Miniforge).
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
    mf_root="$cache_root/miniforge3"
    [[ -x "$mf_root/bin/python" ]] || { echo 'night2: run run_night1.sh first (it installs Miniforge)'; exit 1; }
    export PATH="$mf_root/bin:$PATH"
    venv_python="$mf_root/bin/python"
fi
native_python="$cache_root/native-venv/bin/python"
"$native_python" -c 'import numpy, mujoco' || { echo 'night2: native venv missing; run run_night1.sh first'; exit 1; }

# --- simulator: same pinned revision as night1 (demo.simulator_directory).
sim_root="$repo_root/output/simulator/go1-simulator-public-3473f086fd8a111592b4b9d822500c79f20c811a"
[[ -f "$sim_root/models/mujoco/unitree_go1/scene.xml" ]] || { echo 'night2: simulator missing; run run_night1.sh first'; exit 1; }

# --- locate finalists: newest night1 weights zip.
finalists_dir="$cache_root/night2-finalists"
mkdir -p "$finalists_dir"
zip=$(ls -t output/t3-training/t3-night1-*-weights.zip 2>/dev/null | head -1 || true)
[[ -n "$zip" ]] || { echo 'night2: no t3-night1-*-weights.zip in output/t3-training/'; exit 1; }
echo "night2: weights zip: $zip"
"$native_python" - "$zip" "$finalists_dir" <<'PY'
import sys
from pathlib import Path
from zipfile import ZipFile
zpath, outdir = sys.argv[1], Path(sys.argv[2])
keep = {'v6-ridge-1.npz', 'v6-last-two-8.npz', 'v6-anchor-replay-8.npz'}
with ZipFile(zpath) as z:
    for n in z.namelist():
        base = n.rsplit('/', 1)[-1]
        if base in keep:
            (outdir / base).write_bytes(z.read(n))
            print('extracted', base)
found = {p.name for p in outdir.glob('*.npz')}
missing = keep - found
if missing:
    raise SystemExit(f'night2: weights zip lacks {sorted(missing)}')
PY

stamp=$(date -u +%Y%m%dT%H%M%SZ)
results="output/t3-training/t3-night2-$stamp"
mkdir -p "$results"
status_file="$results/status.txt"
: > "$status_file"

run_stage() {
    local name="$1"; shift
    echo "=== $name | $(date -u +%H:%M:%S) UTC ==="
    if "$@" > "$results/$name.log" 2>&1; then
        echo "$name=0" >> "$status_file"
    else
        local code=$?
        echo "$name=$code" >> "$status_file"
        echo "night2: $name failed ($code), see $results/$name.log"
    fi
    tail -3 "$results/$name.log" || true
}

# --- validated-tuning screen: the config the finals actually run.
# Stock tuning already decided night1; this answers "does it survive boost+ramp+bias".
run_stage validated-screen env T3_SCREEN_TUNING=validated "$native_python" T3_gpt/screen.py \
    --baseline "$weights" --candidates "$finalists_dir" \
    --output "$results/validated-screen" --confirm --workers 3

# --- validated stress of the two leaders: fixed runs all six speeds in one call.
for w in v6-ridge-1 v6-last-two-8; do
    run_stage "$w-fixed" "$native_python" T3/stress_native.py \
        --weights "$finalists_dir/$w.npz" --speed-test fixed \
        --tuning validated --output "$results/$w/fixed"
    run_stage "$w-profile" "$native_python" T3/stress_native.py \
        --weights "$finalists_dir/$w.npz" --speed-test profile \
        --tuning validated --output "$results/$w/profile"
done

echo
echo '=== status ==='
cat "$status_file"
archive="output/t3-training/t3-night2-$stamp.zip"
"$native_python" - "$results" "$archive" <<'PY'
import sys
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED
root, archive = Path(sys.argv[1]), sys.argv[2]
with ZipFile(archive, 'w', ZIP_DEFLATED) as z:
    for p in sorted(root.rglob('*')):
        if p.is_file():
            z.write(p, p.relative_to(root.parent))
print('Archive to send:', archive)
PY