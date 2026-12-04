#!/usr/bin/env bash
set -euo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
revision=0e7236bdc81ce855cbe3d70345a7899452bdeb1c
source_url=https://github.com/Improbable-AI/walk-these-ways.git
patch="$repo/T3/legacy/training/walk-these-ways.patch"
constraints="$repo/T3/legacy/training/constraints.txt"
cache="${XDG_CACHE_HOME:-$HOME/.cache}/robohack-t3"
output=
launcher_args=("$@")
isaac_input=
checkpoint=
iterations=2
envs=1024
seed=42
learning_rate=1e-4
target_kl=0
straightness_weight=0
straightness_ramp=0
reference_kl_weight=0
reference_kl_max=0
course_tracking_weight=0
body_tracking_weight=1
course_reward_mode=post_clip
course_tracking_sigma=0.25
straightness_pre_clip=0
only_positive_rewards=0
adaptation_lr=1e-4
disable_jit_fusion=0
entropy_coef=0.01
command_curriculum_iters=0
command_curriculum_min=0.4
save_interval=100
forward_speed_min=0.1
forward_speed_max=0.6
eval_every=0
early_stopping_rounds=0
eval_envs=16
eval_timeout=180
wandb_mode=disabled
prepare_only=false
verbose=false

usage() {
    cat <<'EOF'
Usage: bash T3/legacy/train.sh [options]

  --isaac-gym PATH    NVIDIA Isaac Gym Preview 4 tar.gz or extracted isaacgym directory
                      (needed once per cache directory)
  --iterations N      PPO iterations (default 2)
  --envs N            parallel environments (default 1024)
  --seed N            experiment seed (default 42)
  --learning-rate LR  policy PPO learning rate (default 1e-4)
  --target-kl VALUE   stop a PPO round above this measured KL (default 0, disabled)
  --straightness-weight W
                      weight of the lateral and heading penalty (default 0)
  --straightness-ramp N
                      ramp the penalty from zero over N PPO iterations (default 0)
  --reference-kl-weight W
                      regularize against the starting policy (default 0)
  --reference-kl-max V
                      stop the whole run once accumulated reference KL exceeds
                      this value; rejected weights are kept for audit, the export
                      rolls back to the last valid checkpoint, kl-stop.json records
                      both paths (default 0, disabled)
  --course-tracking-weight W
                      per-step speed-along-course tracking penalty weight,
                      same units as the upstream tracking bonus (default 0)
  --body-tracking-weight W
                      scale of the upstream body-frame tracking_lin_vel bonus
                      (default 1; set 0 when course tracking replaces it)
  --course-reward-mode MODE
                      where the course term acts (default post_clip):
                        post_clip  pilot v2: subtract penalty AFTER Ji22 clipping
                        pre_clip   D1: negative reward-scale term BEFORE clipping
                        bonus      D2/D4/D6: positive exp(-e^2/sigma) bonus
                        off        no course term
  --course-tracking-sigma S
                      exp shape scale of the course term in (m/s)^2 (default 0.25)
  --straightness-pre-clip
                      D3: register straightness as a negative reward-scale term
                      before clipping instead of subtracting it post-hoc
  --only-positive-rewards
                      D1: clip the total reward at zero (upstream base) instead of
                      the Ji22 exp-compression; penalties then act at nominal weight
  --adaptation-lr LR  adaptation-module supervised LR (default 1e-4; 0 freezes it)
  --disable-jit-fusion
                      disable TorchScript GPU fusion if CUDA 11.3 NVRTC rejects
                      the GPU architecture (for --checkpoint none)
  --entropy-coef C    PPO entropy bonus coefficient (default 0.01; lower for fine-tune)
  --command-curriculum-iters N
                      D5: sample commands from [MIN, MAX] for the first N
                      iterations, then the full range (default 0, disabled)
  --command-curriculum-min V
                      D5: warmup minimum forward command in m/s (default 0.4)
  --save-interval N   save a numbered checkpoint every N iterations (default 100;
                      with --eval-every, checkpoints are also saved every eval)
  --forward-speed-range MIN MAX
                      forward commands in m/s (default 0.1 0.6; fixed for scratch)
  --eval-every N      run isolated Isaac evaluation every N iterations (default 0, disabled)
  --early-stopping-rounds N
                      stop after N evaluations without improvement (default 0, disabled)
  --eval-envs N       environments used for policy evaluation (default 16)
  --eval-timeout N    time limit in seconds per evaluation (default 180)
  --wandb             also record an offline Weights & Biases run
  --wandb-online      sync to WANDB_ENTITY/WANDB_PROJECT, optionally set WANDB_RUN_GROUP
  --checkpoint PATH   initial ac_weights checkpoint (default original Walk These Ways)
  --checkpoint none   train the onsite policy from random weights; no legacy
                      validation or reference KL, checkpoints every 100 iterations
  --cache PATH        dependency cache (default ~/.cache/robohack-t3)
  --output PATH       experiment parent (default output/t3-training or, with
                      --checkpoint none, output/t3-training/onsite-scratch)
  --prepare-only      install and verify dependencies without running PPO
  --verbose           stream the full training log instead of one progress line
EOF
}

die() { printf 'T3 training: %s\n' "$*" >&2; exit 1; }

while (($#)); do
    case "$1" in
        --isaac-gym|--iterations|--envs|--seed|--learning-rate|--target-kl|--straightness-weight|--straightness-ramp|--reference-kl-weight|--reference-kl-max|--course-tracking-weight|--body-tracking-weight|--course-reward-mode|--course-tracking-sigma|--adaptation-lr|--entropy-coef|--command-curriculum-iters|--command-curriculum-min|--save-interval|--eval-every|--early-stopping-rounds|--eval-envs|--eval-timeout|--checkpoint|--cache|--output)
            (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || die "missing value for $1"
            case "$1" in
                --isaac-gym) isaac_input=$2 ;;
                --iterations) iterations=$2 ;;
                --envs) envs=$2 ;;
                --seed) seed=$2 ;;
                --learning-rate) learning_rate=$2 ;;
                --target-kl) target_kl=$2 ;;
                --straightness-weight) straightness_weight=$2 ;;
                --straightness-ramp) straightness_ramp=$2 ;;
                --reference-kl-weight) reference_kl_weight=$2 ;;
                --reference-kl-max) reference_kl_max=$2 ;;
                --course-tracking-weight) course_tracking_weight=$2 ;;
                --body-tracking-weight) body_tracking_weight=$2 ;;
                --course-reward-mode) course_reward_mode=$2 ;;
                --course-tracking-sigma) course_tracking_sigma=$2 ;;
                --adaptation-lr) adaptation_lr=$2 ;;
                --entropy-coef) entropy_coef=$2 ;;
                --command-curriculum-iters) command_curriculum_iters=$2 ;;
                --command-curriculum-min) command_curriculum_min=$2 ;;
                --save-interval) save_interval=$2 ;;
                --eval-every) eval_every=$2 ;;
                --early-stopping-rounds) early_stopping_rounds=$2 ;;
                --eval-envs) eval_envs=$2 ;;
                --eval-timeout) eval_timeout=$2 ;;
                --checkpoint) checkpoint=$2 ;;
                --cache) cache=$2 ;;
                --output) output=$2 ;;
            esac
            shift 2
            ;;
        --forward-speed-range)
            (($# >= 3)) && [[ -n "$2" && -n "$3" && "$2" != --* && "$3" != --* ]] || die "expected MIN MAX for $1"
            forward_speed_min=$2
            forward_speed_max=$3
            shift 3
            ;;
        --straightness-pre-clip) straightness_pre_clip=1; shift ;;
        --only-positive-rewards) only_positive_rewards=1; shift ;;
        --disable-jit-fusion) disable_jit_fusion=1; shift ;;
        --prepare-only) prepare_only=true; shift ;;
        --wandb)
            [[ "$wandb_mode" != online ]] || die '--wandb and --wandb-online are mutually exclusive'
            wandb_mode=offline
            shift
            ;;
        --wandb-online)
            [[ "$wandb_mode" != offline ]] || die '--wandb and --wandb-online are mutually exclusive'
            wandb_mode=online
            shift
            ;;
        --verbose) verbose=true; shift ;;
        -h|--help) usage; exit 0 ;;
        *) die "unknown option $1 (see --help)" ;;
    esac
done

[[ "$envs" =~ ^[1-9][0-9]*$ && "$iterations" =~ ^[1-9][0-9]*$ ]] || die 'iterations and envs must be positive integers'
[[ "$seed" =~ ^[0-9]+$ ]] || die 'seed must be a non-negative integer'
[[ "$eval_every" =~ ^(0|[1-9][0-9]*)$ ]] || die '--eval-every must be a non-negative integer'
[[ "$straightness_ramp" =~ ^(0|[1-9][0-9]*)$ ]] || die '--straightness-ramp must be a non-negative integer'
[[ "$early_stopping_rounds" =~ ^(0|[1-9][0-9]*)$ ]] || die '--early-stopping-rounds must be a non-negative integer'
[[ "$command_curriculum_iters" =~ ^(0|[1-9][0-9]*)$ ]] || die '--command-curriculum-iters must be a non-negative integer'
[[ "$save_interval" =~ ^[1-9][0-9]*$ ]] || die '--save-interval must be a positive integer'
[[ "$course_reward_mode" == post_clip || "$course_reward_mode" == pre_clip || "$course_reward_mode" == bonus || "$course_reward_mode" == off ]] || \
    die '--course-reward-mode must be post_clip, pre_clip, bonus or off'
[[ "$eval_envs" =~ ^[1-9][0-9]*$ ]] || die '--eval-envs must be a positive integer'
[[ "$eval_timeout" =~ ^[1-9][0-9]*$ ]] || die '--eval-timeout must be a positive integer'

if [[ "$checkpoint" == none ]]; then
    training_profile=onsite-scratch
    output=${output:-"$repo/output/t3-training/onsite-scratch"}
    unset WTW_INIT_WEIGHTS
    export WTW_TRAIN_PROFILE="$training_profile"
    [[ "$eval_every" == 0 && "$early_stopping_rounds" == 0 ]] || \
        die '--checkpoint none requires --eval-every 0 and --early-stopping-rounds 0'
    [[ "$save_interval" == 100 ]] || die '--checkpoint none requires --save-interval 100'
    [[ "$command_curriculum_iters" == 0 ]] || die '--checkpoint none requires --command-curriculum-iters 0'
else
    [[ "$disable_jit_fusion" == 0 ]] || die '--disable-jit-fusion requires --checkpoint none'
    training_profile=legacy
    output=${output:-"$repo/output/t3-training"}
    unset WTW_TRAIN_PROFILE
fi
[[ "$early_stopping_rounds" == 0 || "$eval_every" != 0 ]] || die '--early-stopping-rounds requires a positive --eval-every'

wandb_entity=
wandb_project=
wandb_group=
if [[ "$wandb_mode" != disabled ]]; then
    wandb_entity=${WANDB_ENTITY:-}
    wandb_project=robohack-t3
    wandb_group=${WANDB_RUN_GROUP:-}
    if [[ "$wandb_mode" == online ]]; then
        wandb_project=${WANDB_PROJECT:-}
        [[ "$prepare_only" == true || ( "$wandb_entity" =~ [^[:space:]] && "$wandb_project" =~ [^[:space:]] ) ]] || \
            die '--wandb-online requires WANDB_ENTITY and WANDB_PROJECT'
    fi
    for value in "$wandb_entity" "$wandb_project" "$wandb_group"; do
        [[ "$value" != *$'\n'* && "$value" != *$'\r'* ]] || \
            die 'WANDB_ENTITY, WANDB_PROJECT and WANDB_RUN_GROUP must be single-line values'
    done
fi

[[ "$(uname -s)" == Linux && "$(uname -m)" == x86_64 ]] || die 'run on x86-64 Linux (Ubuntu 20.04 or WSL 2)'
command -v python3.8 >/dev/null || die 'install python3.8 and python3.8-venv first (see T3/legacy/TRAINING.md)'
[[ "$training_profile" == onsite-scratch || -z "$checkpoint" || -s "$checkpoint" ]] || die "checkpoint not found: $checkpoint"
python3.8 -c 'import math, sys; lr = float(sys.argv[1]); sys.exit(not (math.isfinite(lr) and lr > 0))' \
    "$learning_rate" 2>/dev/null || die 'learning rate must be a positive finite number'
python3.8 -c 'import math, sys; kl = float(sys.argv[1]); sys.exit(not (math.isfinite(kl) and kl >= 0))' \
    "$target_kl" 2>/dev/null || die '--target-kl must be a non-negative finite number'
python3.8 -c 'import math, sys; w = float(sys.argv[1]); sys.exit(not (math.isfinite(w) and w >= 0))' \
    "$straightness_weight" 2>/dev/null || die 'straightness weight must be a non-negative finite number'
python3.8 -c 'import math, sys; w = float(sys.argv[1]); sys.exit(not (math.isfinite(w) and w >= 0))' \
    "$reference_kl_weight" 2>/dev/null || die 'reference KL weight must be a non-negative finite number'
python3.8 -c 'import math, sys; v = float(sys.argv[1]); sys.exit(not (math.isfinite(v) and v >= 0))' \
    "$reference_kl_max" 2>/dev/null || die '--reference-kl-max must be a non-negative finite number'
python3.8 -c 'import math, sys; w = float(sys.argv[1]); sys.exit(not (math.isfinite(w) and w >= 0))' \
    "$course_tracking_weight" 2>/dev/null || die '--course-tracking-weight must be a non-negative finite number'
python3.8 -c 'import math, sys; w = float(sys.argv[1]); sys.exit(not (math.isfinite(w) and w >= 0))' \
    "$body_tracking_weight" 2>/dev/null || die '--body-tracking-weight must be a non-negative finite number'
python3.8 -c 'import math, sys; s = float(sys.argv[1]); sys.exit(not (math.isfinite(s) and s > 0))' \
    "$course_tracking_sigma" 2>/dev/null || die '--course-tracking-sigma must be a positive finite number'
python3.8 -c 'import math, sys; lr = float(sys.argv[1]); sys.exit(not (math.isfinite(lr) and lr >= 0))' \
    "$adaptation_lr" 2>/dev/null || die '--adaptation-lr must be a non-negative finite number (0 freezes the module)'
python3.8 -c 'import math, sys; c = float(sys.argv[1]); sys.exit(not (math.isfinite(c) and c >= 0))' \
    "$entropy_coef" 2>/dev/null || die '--entropy-coef must be a non-negative finite number'
python3.8 -c 'import sys; v, lo, hi = map(float, sys.argv[1:]); sys.exit(not (lo <= v <= hi))' \
    "$command_curriculum_min" "$forward_speed_min" "$forward_speed_max" 2>/dev/null || \
    die '--command-curriculum-min must lie inside the forward speed range'
python3.8 -c 'import sys; lo, hi = map(float, sys.argv[1:]); sys.exit(not (0.1 <= lo <= hi <= 0.6))' \
    "$forward_speed_min" "$forward_speed_max" 2>/dev/null || die 'forward speed range must satisfy 0.1 <= MIN <= MAX <= 0.6 m/s'
if [[ "$training_profile" == onsite-scratch ]]; then
    python3.8 -c 'import sys; sys.exit(tuple(map(float, sys.argv[1:])) != (0.1, 0.6))' \
        "$forward_speed_min" "$forward_speed_max" || \
        die '--checkpoint none requires --forward-speed-range 0.1 0.6'
    python3.8 -c 'import sys; sys.exit(any(map(float, sys.argv[1:])))' \
        "$reference_kl_weight" "$reference_kl_max" || \
        die '--checkpoint none requires --reference-kl-weight 0 and --reference-kl-max 0'
    python3.8 -c 'import sys; sys.exit(any(map(float, sys.argv[1:])))' \
        "$straightness_weight" "$course_tracking_weight" || \
        die '--checkpoint none requires --straightness-weight 0 and --course-tracking-weight 0'
    python3.8 -c 'import sys; sys.exit(not all(map(float, sys.argv[1:])))' \
        "$adaptation_lr" "$body_tracking_weight" || \
        die '--checkpoint none requires positive --adaptation-lr and --body-tracking-weight'
fi

mkdir -p -- "$cache"
cache=$(cd -- "$cache" && pwd)
exec 9>"$cache/lock"
flock -n 9 || die "another training command is using $cache"
scratch=
trap 'if [[ -n "$scratch" ]]; then rm -rf -- "$scratch"; fi' EXIT

isaac_binding=python/isaacgym/_bindings/linux-x86_64/gym_38.so
if [[ -d "$isaac_input" ]]; then
    isaac=$(cd -- "$isaac_input" && pwd)
elif [[ -n "$isaac_input" ]]; then
    [[ -f "$isaac_input" ]] || die "Isaac Gym archive not found: $isaac_input"
    isaac="$cache/isaacgym"
    if [[ ! -f "$isaac/$isaac_binding" ]]; then
        scratch=$(mktemp -d "$cache/isaacgym.XXXXXX")
        tar -xzf "$isaac_input" -C "$scratch" --no-same-owner --no-same-permissions
        [[ -f "$scratch/isaacgym/$isaac_binding" ]] || die 'expected the official Isaac Gym Preview 4 archive'
        mv -T -- "$scratch/isaacgym" "$isaac"
        rm -rf -- "$scratch"
        scratch=
    fi
elif [[ -f "$cache/isaac-path" ]]; then
    read -r isaac < "$cache/isaac-path"
else
    die 'provide the Isaac Gym Preview 4 download using --isaac-gym PATH (see T3/legacy/TRAINING.md)'
fi
[[ -f "$isaac/$isaac_binding" ]] || die "Python 3.8 binding not found in $isaac"
printf '%s\n' "$isaac" > "$cache/isaac-path"

patch_checksum=$(sha256sum < "$patch")
if [[ "$training_profile" == onsite-scratch ]]; then
    upstream="$cache/onsite-scratch-source-${patch_checksum:0:16}"
    if [[ ! -d "$upstream" ]]; then
        # Fetch source and simulator assets without materializing the bundled weights.
        scratch=$(mktemp -d "$cache/source.XXXXXX")
        git -C "$scratch" init -q
        git -C "$scratch" remote add origin "$source_url"
        git -C "$scratch" config remote.origin.promisor true
        git -C "$scratch" config remote.origin.partialCloneFilter blob:none
        git -C "$scratch" -c protocol.version=2 fetch -q --depth 1 --filter=blob:none origin "$revision"
        git -C "$scratch" sparse-checkout init --cone
        git -C "$scratch" sparse-checkout set go1_gym go1_gym_learn resources scripts
        git -C "$scratch" checkout -q --detach FETCH_HEAD
        mv -T -- "$scratch" "$upstream"
        scratch=
    fi
    [[ ! -e "$upstream/runs" && ! -L "$upstream/runs" ]] || \
        die 'scratch source checkout contains upstream runs; use a fresh --cache directory'
else
    source_repository="$cache/walk-these-ways"
    if [[ ! -d "$source_repository" ]]; then
        scratch=$(mktemp -d "$cache/source.XXXXXX")
        git -C "$scratch" init -q
        git -C "$scratch" fetch -q --depth 1 "$source_url" "$revision"
        git -C "$scratch" checkout -q --detach FETCH_HEAD
        mv -T -- "$scratch" "$source_repository"
        scratch=
    fi
    [[ "$(git -C "$source_repository" rev-parse HEAD)" == "$revision" ]] || \
        die 'unexpected source revision; use a fresh --cache directory'
    upstream="$cache/source-${patch_checksum:0:16}"
    if [[ ! -d "$upstream" ]]; then
        git -C "$source_repository" worktree add --quiet --detach "$upstream" "$revision"
    fi
fi
[[ "$(git -C "$upstream" rev-parse HEAD)" == "$revision" ]] || die 'unexpected source revision; use a fresh --cache directory'
if git -C "$upstream" apply --index --check "$patch" 2>/dev/null; then
    git -C "$upstream" apply --index "$patch"
elif ! git -C "$upstream" apply --index --reverse --check "$patch" 2>/dev/null; then
    die 'training patch conflicts with the cached checkout; use a fresh --cache directory'
fi

if [[ "$training_profile" == legacy ]]; then
    if [[ -z "$checkpoint" ]]; then
        checkpoint="$upstream/runs/gait-conditioned-agility/pretrain-v0/train/025417.456545/checkpoints/ac_weights_last.pt"
        checksum=$(sha256sum < "$checkpoint")
        [[ "${checksum%% *}" == d1542b0b8c7b767753a286f1cbabe5b4dc86e67611fb95844e870b3c61f8869e ]] || \
            die 'the bundled upstream checkpoint failed SHA-256 verification'
    fi
    checkpoint=$(realpath -- "$checkpoint")
fi

python="$cache/venv/bin/python"
if [[ ! -x "$python" ]]; then
    python3.8 -m venv "$cache/venv" || die 'install python3.8-venv (see T3/TRAINING.md)'
fi
install_key=$({ printf '%s\n' "$upstream" "$isaac"; sha256sum "$constraints"; } | sha256sum)
if [[ ! -f "$cache/dependencies" || "$(cat "$cache/dependencies")" != "$install_key" ]]; then
    "$python" -m pip install 'pip==24.3.1' 'setuptools==69.5.1' wheel
    "$python" -m pip install -c "$constraints" torch torchvision -f https://download.pytorch.org/whl/cu113/torch_stable.html
    "$python" -m pip install -c "$constraints" -e "$isaac/python" -e "$upstream"
    "$python" -m pip check
    printf '%s\n' "$install_key" > "$cache/dependencies"
fi

wandb_enabled=0
wandb_offline=0
if [[ "$wandb_mode" != disabled ]]; then
    wandb_enabled=1
    if [[ "$wandb_mode" == offline ]]; then
        wandb_offline=1
    fi
    export WANDB_MODE="$wandb_mode" WANDB_ERROR_REPORTING=false
    export WANDB_ENTITY="$wandb_entity" WANDB_PROJECT="$wandb_project" WANDB_RUN_GROUP="$wandb_group"
    if ! "$python" -c 'from importlib.metadata import version; assert version("wandb") == "0.18.7"' 2>/dev/null; then
        "$python" -m pip install -c "$constraints" 'wandb==0.18.7'
        "$python" -m pip check
    fi
fi

if [[ -d /usr/lib/wsl/lib ]]; then
    export LD_LIBRARY_PATH="/usr/lib/wsl/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
if [[ "$training_profile" == onsite-scratch ]]; then
    python_libdir=$("$python" -c 'from sysconfig import get_config_var; print(get_config_var("LIBDIR") or "")')
    if [[ -n "$python_libdir" && -r "$python_libdir/libpython3.8.so.1.0" ]]; then
        export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$python_libdir"
    fi
fi
check_gpu() {
    "$python" - <<'PY'
import isaacgym
import torch
from ml_logger import logger

if not torch.cuda.is_available():
    raise SystemExit("PyTorch cannot see an NVIDIA GPU. Check the driver and nvidia-smi.")
print(f"PyTorch {torch.__version__}, CUDA {torch.version.cuda}, GPU {torch.cuda.get_device_name(0)}")
PY
}

if "$prepare_only"; then
    check_gpu
    printf 'Training dependencies ready in %s\n' "$cache"
    exit 0
fi
if [[ "$training_profile" == legacy ]]; then
    check_gpu
fi

mkdir -p -- "$output"
output=$(cd -- "$output" && pwd)
run_dir=$(mktemp -d "$output/run-$(date -u +%Y%m%dT%H%M%SZ)-XXXXXX")
printf 'Experiment directory: %s\n' "$run_dir"
{
    if [[ "$training_profile" == onsite-scratch ]]; then
        printf 'training_profile=%s\ninitialization=random\ninit_weights=None\n' "$training_profile"
        printf 'robohack_revision=%s\n' "$(git -C "$repo" rev-parse --verify HEAD 2>/dev/null || printf unavailable)"
        printf 'source_patch_sha256=%s\ncache=%s\nisaac_gym=%s\n' "${patch_checksum%% *}" "$cache" "$isaac"
        isaac_binding_checksum=$(sha256sum < "$isaac/$isaac_binding")
        printf 'isaac_binding_sha256=%s\npython_executable=%s\npython_version=%s\n' \
            "${isaac_binding_checksum%% *}" "$(command -v python3.8)" "$("$python" --version)"
        printf 'disable_jit_fusion=%s\n' "$disable_jit_fusion"
    fi
    printf 'upstream=%s\nrevision=%s\niterations=%s\nenvs=%s\nseed=%s\nlearning_rate=%s\n' \
        "$source_url" "$revision" "$iterations" "$envs" "$seed" "$learning_rate"
    printf 'wandb_offline=%s\nwandb_mode=%s\nwandb_entity=%s\nwandb_project=%s\nwandb_run_group=%s\n' \
        "$wandb_offline" "$wandb_mode" "$wandb_entity" "$wandb_project" "$wandb_group"
    printf 'straightness_weight=%s\nforward_speed_min_mps=%s\nforward_speed_max_mps=%s\n' \
        "$straightness_weight" "$forward_speed_min" "$forward_speed_max"
    printf 'straightness_ramp_iterations=%s\nreference_kl_weight=%s\n' "$straightness_ramp" "$reference_kl_weight"
    printf 'reference_kl_max=%s\ncourse_tracking_weight=%s\nbody_tracking_weight=%s\n' \
        "$reference_kl_max" "$course_tracking_weight" "$body_tracking_weight"
    printf 'course_reward_mode=%s\ncourse_tracking_sigma=%s\nstraightness_pre_clip=%s\nonly_positive_rewards=%s\n' \
        "$course_reward_mode" "$course_tracking_sigma" "$straightness_pre_clip" "$only_positive_rewards"
    printf 'adaptation_lr=%s\nentropy_coef=%s\ncommand_curriculum_iters=%s\ncommand_curriculum_min=%s\nsave_interval=%s\n' \
        "$adaptation_lr" "$entropy_coef" "$command_curriculum_iters" "$command_curriculum_min" "$save_interval"
    printf 'target_kl=%s\neval_every=%s\nearly_stopping_rounds=%s\neval_envs=%s\neval_timeout_seconds=%s\n' \
        "$target_kl" "$eval_every" "$early_stopping_rounds" "$eval_envs" "$eval_timeout"
} > "$run_dir/experiment.txt"
if [[ "$training_profile" == legacy ]]; then
    sha256sum "$checkpoint" > "$run_dir/initial-checkpoint.sha256"
    export WTW_INIT_WEIGHTS="$checkpoint"
fi
git -C "$upstream" diff --binary HEAD > "$run_dir/training.patch"
"$python" -m pip freeze > "$run_dir/dependencies.txt"
if [[ "$training_profile" == onsite-scratch ]]; then
    {
        printf '#!/usr/bin/env bash\ncd -- %q || exit\nexec bash %q' "$PWD" "$repo/T3/legacy/train.sh"
        printf ' %q' "${launcher_args[@]}"
        printf '\n'
    } > "$run_dir/launcher-command.sh"
    cp -- "$repo/T3/legacy/train.sh" "$run_dir/train.sh"
    cp -- "$constraints" "$run_dir/constraints.txt"
    (
        cd -- "$run_dir"
        sha256sum launcher-command.sh experiment.txt train.sh training.patch constraints.txt dependencies.txt > provenance.sha256
    )
    {
        if command -v nvidia-smi >/dev/null; then
            nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv || true
        fi
        check_gpu
    } 2>&1 | tee "$run_dir/hardware.txt"
fi

export WTW_RUN_DIR="$run_dir"
export WTW_ITERATIONS="$iterations" WTW_NUM_ENVS="$envs" WTW_SEED="$seed"
export WTW_LEARNING_RATE="$learning_rate" WTW_TARGET_KL="$target_kl"
export WTW_WANDB="$wandb_enabled" WTW_WANDB_MODE="$wandb_mode"
export WTW_EVAL_EVERY="$eval_every" WTW_EARLY_STOPPING_ROUNDS="$early_stopping_rounds" WTW_EVAL_ENVS="$eval_envs"
export WTW_EVAL_TIMEOUT_SECONDS="$eval_timeout"
export WTW_STRAIGHTNESS_WEIGHT="$straightness_weight"
export WTW_STRAIGHTNESS_RAMP_ITERS="$straightness_ramp" WTW_REFERENCE_KL_WEIGHT="$reference_kl_weight"
export WTW_REFERENCE_KL_MAX="$reference_kl_max"
export WTW_COURSE_TRACKING_WEIGHT="$course_tracking_weight" WTW_BODY_TRACKING_WEIGHT="$body_tracking_weight"
export WTW_COURSE_REWARD_MODE="$course_reward_mode" WTW_COURSE_TRACKING_SIGMA="$course_tracking_sigma"
export WTW_STRAIGHTNESS_PRE_CLIP="$straightness_pre_clip" WTW_ONLY_POSITIVE_REWARDS="$only_positive_rewards"
export WTW_ADAPTATION_LR="$adaptation_lr"
export WTW_DISABLE_JIT_FUSION="$disable_jit_fusion"
export WTW_ENTROPY_COEF="$entropy_coef"
export WTW_COMMAND_CURRICULUM_ITERS="$command_curriculum_iters" WTW_COMMAND_CURRICULUM_MIN="$command_curriculum_min"
export WTW_SAVE_INTERVAL="$save_interval"
export WTW_FORWARD_SPEED_MIN="$forward_speed_min" WTW_FORWARD_SPEED_MAX="$forward_speed_max"

run_trainer() {
    (cd -- "$upstream" && "$python" -u scripts/train.py) 2>&1 | tee "$run_dir/training.log"
}

show_progress() {
    # Match the per-iteration summary from report_iteration in the training patch.
    local pattern='^PPO ([0-9]+)/([0-9]+) \| ([0-9.]+)s/iter \| [0-9]+ env steps/s \| reward ([^ ]+) \| forward RMSE ([^ ]+) m/s( \| course RMSE [^ ]+ m/s)?( \| yaw RMSE [^ ]+ rad/s)?$'
    local line status='' width filled
    width=$(stty size <&2 2>/dev/null) || width=80
    width=${width##* }
    ((width > 1)) || width=80

    while IFS= read -r line; do
        if [[ "$line" =~ $pattern ]]; then
            filled=$((10 * BASH_REMATCH[1] / BASH_REMATCH[2]))
            printf -v status 'PPO [%.*s%.*s] %s/%s | %ss/iter | reward %s | RMSE %s m/s' \
                "$filled" '##########' "$((10 - filled))" '----------' \
                "${BASH_REMATCH[1]}" "${BASH_REMATCH[2]}" "${BASH_REMATCH[3]}" \
                "${BASH_REMATCH[4]}" "${BASH_REMATCH[5]}"
            # Leave the last terminal column free to avoid wrapping the progress line.
            printf '\r\033[K%.*s' "$((width - 1))" "$status" >&2
        elif [[ "$line" == 'T3 W&B: '* || "$line" == 'Isaac validation '* || "$line" == 'Reference KL gate '* ||
            "$line" == 'T3 PPO from scratch '* ]]; then
            printf '\r\033[K%s\n' "$line" >&2
            if [[ -n "$status" ]]; then
                printf '%.*s' "$((width - 1))" "$status" >&2
            fi
        fi
    done
    if [[ -n "$status" ]]; then
        printf '\n' >&2
    fi
}

if ! "$verbose" && [[ -t 2 && "${TERM:-dumb}" != dumb ]]; then
    printf 'Starting Isaac Gym. Full log: %s/training.log\n' "$run_dir"
    if run_trainer | show_progress; then
        printf 'Training complete. Exporting Participant weights.\n'
    else
        status=$?
        tail -n 20 -- "$run_dir/training.log" >&2
        exit "$status"
    fi
else
    run_trainer
fi

if [[ "$training_profile" == onsite-scratch ]]; then
    (
        cd -- "$run_dir"
        sha256sum --check --quiet --strict checkpoints.sha256
        {
            for ((iteration=0; iteration<iterations; iteration+=save_interval)); do
                printf 'checkpoints/ac_weights_%06d.pt\n' "$iteration"
            done
            printf 'checkpoints/ac_weights_%06d.pt\n' "$iterations"
        } | diff -u - <(awk '{print $2}' checkpoints.sha256) || \
            die "incomplete numbered checkpoint manifest: $run_dir/checkpoints.sha256"
    )
fi

if [[ -s "$run_dir/kl-stop.json" && ! -s "$run_dir/checkpoints/ac_weights_last.pt" ]]; then
    die "run stopped on the reference KL gate before any valid checkpoint: no weights to export. See $run_dir/kl-stop.json"
fi
for file in ac_weights_last.pt adaptation_module_latest.jit body_latest.jit; do
    [[ -s "$run_dir/checkpoints/$file" ]] || die "missing training output: $run_dir/checkpoints/$file"
done
if [[ -s "$run_dir/kl-stop.json" ]]; then
    printf 'T3 train: reference KL gate tripped; exporting the last VALID checkpoint (see %s/kl-stop.json)\n' "$run_dir" >&2
fi
(
    cd -- "$repo"
    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 "$python" -m T3.checkpoints.convert \
        "$run_dir/checkpoints" "$run_dir/walk_these_ways.npz"
)
(
    cd -- "$run_dir"
    sha256sum checkpoints/ac_weights_last.pt checkpoints/adaptation_module_latest.jit \
        checkpoints/body_latest.jit walk_these_ways.npz > trained-checkpoints.sha256
)
printf 'Participant weights: %s/walk_these_ways.npz\n' "$run_dir"
