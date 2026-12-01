#!/usr/bin/env bash
set -euo pipefail

suite=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
cached_python="${XDG_CACHE_HOME:-$HOME/.cache}/robohack-t3/venv/bin/python"
python=${T3_GPT_PYTHON:-$cached_python}
if [[ ! -x "$python" && -z "${T3_GPT_PYTHON:-}" ]]; then
    python=python3
fi
results="$suite/results/$(date -u +%Y%m%dT%H%M%SZ)-$$"
exec "$python" -u "$suite/train.py" \
    --weights "$suite/data/v0-ppo-control-200.npz" \
    --dataset "$suite/data/demonstrations.npz" \
    --output "$results" "$@"
