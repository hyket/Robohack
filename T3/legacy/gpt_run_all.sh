#!/usr/bin/env bash
set -euo pipefail

# This script can be placed in Robohack or in Robohack/T3_gpt.
here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
if [[ -f "$here/T3/legacy/run_matrix.sh" ]]; then
    repo="$here"
else
    repo=$(cd -- "$here/.." && pwd)
fi
cd -- "$repo"

die() { printf 'T3 batch: %s\n' "$*" >&2; exit 1; }
[[ -f T3/legacy/run_matrix.sh ]] || die 'update branch T3 to get T3/legacy/run_matrix.sh'
[[ -f T3_gpt/run.sh && -f T3_gpt/train.py ]] || die 'extract the T3_gpt Windows bundle next to T3'
[[ -s T3_gpt/data/demonstrations.npz && -s T3_gpt/data/v0-ppo-control-200.npz ]] ||
    die 'extract both NPZ files from the T3_gpt Windows bundle'
command -v python3 >/dev/null || die 'python3 is required to archive the results'

checkpoint=${1:-}
if [[ -z "$checkpoint" ]]; then
    for path in v0-ppo-control-200.pt ac_weights_000200.pt output/t3-training/v0-ppo-control-200.pt; do
        if [[ -s "$path" ]]; then
            checkpoint="$path"
            break
        fi
    done
fi
[[ -s "$checkpoint" ]] || die 'put v0-ppo-control-200.pt in the Robohack directory or pass its path'
printf '%s  %s\n' 1bc773028d8f62a3dadb8587380c48216d98fb9773c50b5b9cf48707a3d6b5ac "$checkpoint" |
    sha256sum -c - || die 'checkpoint hash differs from v0-ppo-control-200'

mkdir -p output/t3-training
batch=$(mktemp -d "$repo/output/t3-training/t3-all-$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
log="$batch/run.log"
printf 'Results: %s\nCommit: %s\nStart (UTC): %s\n' \
    "$batch" "$(git rev-parse --short HEAD)" "$(date -u +%FT%TZ)" | tee "$log"
if command -v nvidia-smi >/dev/null; then
    nvidia-smi -L | tee -a "$log" || :
fi

run_stage() {
    local stage="$1"
    local -a codes
    shift
    printf '\n=== %s | %s UTC ===\n' "$stage" "$(date -u +%T)" | tee -a "$log"
    if "$@" </dev/null 2>&1 | tee -a "$log"; then
        printf '%s=0\n' "$stage" | tee -a "$log" "$batch/status.txt"
    else
        codes=("${PIPESTATUS[@]}")
        printf '%s=%s tee=%s\n' "$stage" "${codes[0]}" "${codes[1]}" | tee -a "$log" "$batch/status.txt"
        return 1
    fi
}

failed=0
run_stage T3_gpt bash T3_gpt/run.sh --output "$batch/gpt" || failed=1
run_stage PPO bash T3/legacy/run_matrix.sh --checkpoint "$checkpoint" --matrix both --iterations 12 \
    --envs 1024 --output "$batch/ppo" --skip-screen --verbose || failed=1

printf '\nEnd (UTC): %s\n' "$(date -u +%FT%TZ)" | tee -a "$log"
python3 - "$batch" <<'PY' | tee -a "$log"
import hashlib
from pathlib import Path
import sys
from zipfile import ZIP_DEFLATED, ZipFile

batch = Path(sys.argv[1])
archive = batch.with_suffix(".zip")
temporary = archive.with_suffix(".zip.part")
weights_archive = batch.with_name(f"{batch.name}-weights.zip")
weights_temporary = weights_archive.with_suffix(".zip.part")
text_suffixes = {".log", ".json", ".jsonl", ".txt", ".patch", ".sha256", ".csv", ".tsv"}
weights = {}
checkpoint_index = []

with ZipFile(temporary, "x", compression=ZIP_DEFLATED, compresslevel=3) as bundle, \
     ZipFile(weights_temporary, "x", compression=ZIP_DEFLATED, compresslevel=3) as exports:
    for path in sorted(batch.rglob("*")):
        if not path.is_file():
            continue
        relative = path.relative_to(batch)
        name = str(Path(batch.name) / relative)
        if path.suffix in text_suffixes:
            bundle.write(path, name)
        elif path.suffix == ".npz":
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest not in weights:
                weights[digest] = str(relative)
                exports.write(path, name)
            checkpoint_index.append((str(relative), weights[digest]))
        elif path.suffix == ".pt":
            checkpoint_index.append((str(relative), "retained on training machine"))
    bundle.writestr(f"{batch.name}/checkpoints.tsv", "checkpoint\tlocation\n" +
                    "".join(f"{path}\t{location}\n" for path, location in checkpoint_index))
temporary.replace(archive)
print(f"Archive to send: {archive}")
if weights:
    weights_temporary.replace(weights_archive)
    print(f"Weights for MuJoCo: {weights_archive}")
else:
    weights_temporary.unlink()
PY
exit "$failed"
