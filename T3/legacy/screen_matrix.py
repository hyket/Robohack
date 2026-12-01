#!/usr/bin/env python3
"""Fast native-MuJoCo screening for the T3 variant matrix.

Per checkpoint: 3 episodes at command 0.6 m/s + 1 episode at 0.2 m/s
(deterministic, stock tuning, heading gain 2.4 — same as the judge).
PASS thresholds (v0 baseline: 7.026 s, 0.041 m, 0.428 m/s measured):
  median time-to-3m <= 7.5 s, worst peak drift <= 0.06 m, steady speed >= 0.40.
Verdicts: FAIL / PASS / IMPROVED, relative to the v0 baseline. Train RMSE is
deliberately ignored: it falls because of command-blind shift, not tracking.

.pt checkpoints are auto-converted to .npz next to the source (needs torch;
set SCREEN_PYTHON to an interpreter that has it). The screening itself runs
on numpy + mujoco only.
"""

import argparse
import json
import os
import re
import subprocess
import sys
import time
from pathlib import Path
from statistics import median

os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')
sys.dont_write_bytecode = True

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

# v0 baseline measured by the diagnosticians at command 0.6 (stock, gain 2.4).
V0_TIME_S = 7.026
V0_DRIFT_M = 0.041
V0_SPEED_MPS = 0.428
PASS_TIME_S = 7.5
PASS_DRIFT_M = 0.06
PASS_SPEED_MPS = 0.40
IMPROVED_SPEED_MPS = V0_SPEED_MPS + 0.03
# Screening is mandatory early: degradation shows up at it2-4 while KL < 0.05.
MANDATORY_EARLY_ITERATIONS = (2, 4)


def convert_weights(path, *, force=False):
    """Return a .npz checkpoint, auto-converting .pt/.jit inputs.

    The conversion subprocess needs torch; the screening process does not.
    Cache files live next to the source checkpoint so repeat screens are free.
    """
    path = Path(path)
    if path.suffix == '.npz':
        if not path.is_file():
            raise FileNotFoundError(f'checkpoint not found: {path}')
        return path
    if not path.is_file():
        raise FileNotFoundError(f'checkpoint not found: {path}')
    cached = path.with_suffix('.npz')
    if cached.is_file() and not force and cached.stat().st_mtime >= path.stat().st_mtime:
        return cached
    # The child needs the legacy directory and the repo root for T3 imports.
    code = (
        'import sys; sys.dont_write_bytecode = True; '
        f'sys.path[:0] = [{str(HERE)!r}, {str(HERE.parent.parent)!r}]; '
        'from screen_matrix import convert_checkpoint; '
        f'convert_checkpoint({str(path)!r}, {str(cached)!r})'
    )
    candidates = []
    if os.environ.get('SCREEN_PYTHON'):
        candidates.append(os.environ['SCREEN_PYTHON'])
    candidates.append(sys.executable)
    errors = []
    for interpreter in candidates:
        probe = subprocess.run([interpreter, '-c', 'import torch'], capture_output=True)
        if probe.returncode != 0:
            errors.append(f'{interpreter}: no torch')
            continue
        result = subprocess.run([interpreter, '-c', code], capture_output=True, text=True)
        if result.returncode == 0 and cached.is_file():
            return cached
        errors.append(f'{interpreter}: {result.stderr.strip()[-400:]}')
    raise RuntimeError(
        f'auto-conversion of {path} failed; no interpreter with torch succeeded '
        f'(set SCREEN_PYTHON). Tried: ' + '; '.join(errors))


def convert_checkpoint(pt_path, npz_path):
    """Convert one training .pt state_dict into the participant .npz format.

    Runs inside a torch-enabled interpreter (spawned by convert_weights).
    Reuses checkpoints.convert.extract/compare for the parity check.
    """
    import torch
    from T3.checkpoints.convert import compare

    torch.set_num_threads(1)
    state = torch.load(str(pt_path), map_location='cpu', weights_only=True)
    if isinstance(state, dict) and 'model_state_dict' in state:
        state = state['model_state_dict']
    layers = {'adaptation': [], 'body': []}
    for key, tensor in state.items():
        parts = key.split('.')
        if parts[0] not in ('adaptation_module', 'actor_body'):
            continue  # critic and noise std are not exported
        if parts[-1] not in ('weight', 'bias') or not parts[1].isdigit():
            continue
        name = 'adaptation' if parts[0] == 'adaptation_module' else 'body'
        layers[name].append((int(parts[1]), parts[-1], tensor))
    arrays = {}
    for name, entries in layers.items():
        entries.sort()
        indices = sorted({index for index, _, _ in entries})
        if indices != list(range(0, 2 * len(indices), 2)):
            raise ValueError(f'{pt_path}: unexpected {name} layer indices {indices}')
        for position, index in enumerate(indices):
            found = {kind: tensor for i, kind, tensor in entries if i == index}
            if 'weight' not in found or 'bias' not in found:
                raise ValueError(f'{pt_path}: missing weight/bias for {name} layer {position}')
            arrays[f'{name}_{position}_weight'] = found['weight'].numpy().astype('float32')
            arrays[f'{name}_{position}_bias'] = found['bias'].numpy().astype('float32')
    # Parity against an ELU nn.Sequential built from the same tensors,
    # reusing the official converter's check (numpy policy vs torch forward).
    modules = {}
    for name in ('adaptation', 'body'):
        sizes = [arrays[f'{name}_0_weight'].shape[1]]
        modules[name] = torch.nn.Sequential()
        position = 0
        while f'{name}_{position}_weight' in arrays:
            weight = torch.from_numpy(arrays[f'{name}_{position}_weight'])
            bias = torch.from_numpy(arrays[f'{name}_{position}_bias'])
            linear = torch.nn.Linear(weight.shape[1], weight.shape[0])
            with torch.no_grad():
                linear.weight.copy_(weight)
                linear.bias.copy_(bias)
            modules[name].append(linear)
            if f'{name}_{position + 1}_weight' in arrays:
                modules[name].append(torch.nn.ELU())
            position += 1
        modules[name].eval()
    compare(modules['adaptation'], modules['body'], arrays)
    tmp = Path(npz_path).with_suffix('.npz.tmp')
    with tmp.open('wb') as output:
        import numpy as np
        np.savez_compressed(output, **arrays)
    tmp.replace(npz_path)


def screen_weights(weights, *, gain=2.4, repeats=3, slow_speed=0.2, fast_speed=0.6):
    """Run the fast screen; returns the metrics/verdict dict for one checkpoint."""
    import stress_native
    from speed_report import FIXED_WINDOW, Trajectory, fixed_metrics
    from straight_metrics import episode_metrics

    weights = Path(weights)
    episodes = []
    started = time.monotonic()
    for index in range(repeats):
        trace = stress_native.run_scenario(
            {'id': f'screen-fast-{index + 1}', 'family': 'speed'},
            weights, gain, command_changes=((0.0, fast_speed),), tuning='stock')
        episodes.append(('fast', fixed_metrics(trace, Trajectory(trace['frames']))))
    trace = stress_native.run_scenario(
        {'id': 'screen-slow', 'family': 'speed'},
        weights, gain, command_changes=((0.0, slow_speed),), tuning='stock')
    episodes.append(('slow', fixed_metrics(trace, Trajectory(trace['frames']))))
    wall_s = time.monotonic() - started

    fast = [m for kind, m in episodes if kind == 'fast']
    slow = [m for kind, m in episodes if kind == 'slow'][0]
    successes = [m for m in fast if m['status'] == 'success' and m['time_to_3m_s'] is not None]
    # fixed_metrics returns None steady speed when the episode ended before the
    # fixed window; fall back to the mean speed over the scored run.
    steady_values = []
    for m in fast:
        if m.get('steady_mps') is not None:
            steady_values.append(m['steady_mps'])
    if not steady_values:
        steady_values = [m['forward_m'] / m['time_to_3m_s'] for m in successes if m['forward_m']]
    drifts = [m['max_abs_cross_track_m'] for m in fast if m['max_abs_cross_track_m'] is not None]
    time_value = median(m['time_to_3m_s'] for m in successes) if successes else None
    drift_value = max(drifts) if drifts else None
    speed_value = median(steady_values) if steady_values else None
    rmse_values = [m['rmse_mps'] for m in fast if m.get('rmse_mps') is not None]

    reasons = []
    if len(successes) != repeats:
        reasons.append(f'falls/timeouts {repeats - len(successes)}/{repeats}')
    if time_value is None or time_value > PASS_TIME_S:
        reasons.append(f'time {time_value if time_value is None else round(time_value, 3)}s > {PASS_TIME_S}s')
    if drift_value is None or drift_value > PASS_DRIFT_M:
        reasons.append(f'drift {drift_value if drift_value is None else round(drift_value, 3)}m > {PASS_DRIFT_M}m')
    if speed_value is None or speed_value < PASS_SPEED_MPS:
        reasons.append(f'speed {speed_value if speed_value is None else round(speed_value, 3)} < {PASS_SPEED_MPS}')
    verdict = 'FAIL' if reasons else 'PASS'
    if not reasons and speed_value is not None and speed_value >= IMPROVED_SPEED_MPS:
        verdict = 'IMPROVED'

    return {
        'weights': str(weights),
        'gain': gain,
        'episodes': repeats + 1,
        'fast_command_mps': fast_speed,
        'slow_command_mps': slow_speed,
        'successes': len(successes),
        'time_to_3m_s': time_value,
        'worst_drift_m': drift_value,
        'steady_mps': speed_value,
        'rmse_mps': median(rmse_values) if rmse_values else None,
        'slow_steady_mps': slow.get('steady_mps'),
        'slow_status': slow['status'],
        'verdict': verdict,
        'reasons': reasons,
        'wall_s': round(wall_s, 2),
        'per_episode': [
            {'kind': kind, 'status': m['status'], 'time_to_3m_s': m.get('time_to_3m_s'),
             'max_abs_cross_track_m': m.get('max_abs_cross_track_m'),
             'steady_mps': m.get('steady_mps'), 'rmse_mps': m.get('rmse_mps')}
            for kind, m in episodes
        ],
    }


def discover_checkpoints(run_dir, iterations):
    """Map completed-iteration numbers to checkpoint files.

    The training patch numbers checkpoints by completed iterations in both
    modes (validation on/off): iteration it saves ac_weights_{it:06d}.pt.
    """
    run_dir = Path(run_dir)
    checkpoints = run_dir / 'checkpoints'
    found = {}
    for it in iterations:
        candidate = checkpoints / f'ac_weights_{it:06d}.pt'
        if candidate.is_file():
            found[it] = candidate
            continue
        npz = run_dir / f'walk_these_ways_it{it}.npz'
        if npz.is_file():
            found[it] = npz
    final = run_dir / 'walk_these_ways.npz'
    if final.is_file():
        kl_stop = run_dir / 'kl-stop.json'
        validation = run_dir / 'validation-summary.json'
        if kl_stop.is_file():
            event = json.loads(kl_stop.read_text(encoding='utf-8'))
            selected = event.get('last_valid_checkpoint') or ''
            match = re.fullmatch(r'ac_weights_(\d+)\.pt', Path(selected).name)
            final_iteration = int(match[1]) if match else None
        elif validation.is_file():
            final_iteration = json.loads(validation.read_text(encoding='utf-8'))['selected_iteration']
        else:
            final_iteration = max((int(path.stem.rsplit('_', 1)[-1])
                                   for path in checkpoints.glob('ac_weights_*.pt')
                                   if re.fullmatch(r'ac_weights_\d+\.pt', path.name)), default=None)
        if final_iteration is not None:
            found[final_iteration] = final
        else:
            print(f'WARNING: {run_dir.name}: cannot identify the iteration of {final.name}', flush=True)
    return found


def fmt(value, digits=3):
    return '—' if value is None else f'{value:.{digits}f}'


def print_row(result, label):
    print(f"{label:<22} {fmt(result['time_to_3m_s']):>7} {fmt(result['worst_drift_m']):>7} "
          f"{fmt(result['steady_mps']):>7} {fmt(result['slow_steady_mps']):>7} "
          f"{result['verdict']:<8} {'; '.join(result['reasons'])}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('checkpoints', nargs='*', type=Path,
                        help='.npz or .pt checkpoint files (auto-converted)')
    parser.add_argument('--runs', nargs='*', type=Path, default=[],
                        help='run directories; screen the listed iterations and the final export')
    parser.add_argument('--iterations', type=int, nargs='+', default=[2, 4, 6, 10],
                        help='iteration checkpoints to screen inside --runs (default 2 4 6 10)')
    parser.add_argument('--gain', type=float, default=2.4,
                        help='heading gain; 2.4 = judge setting, 0 isolates the policy')
    parser.add_argument('--repeats', type=int, default=3, help='episodes at 0.6 m/s (default 3)')
    parser.add_argument('--label', default=None, help='label for a single checkpoint')
    parser.add_argument('--label-prefix', default=None,
                        help='variant id prefixed to --runs labels (orchestrator table)')
    parser.add_argument('--json', type=Path, default=None, help='write full results JSON here')
    parser.add_argument('--force-convert', action='store_true', help='re-convert even if cached .npz is fresh')
    args = parser.parse_args()
    if not args.checkpoints and not args.runs:
        parser.error('give checkpoint files and/or --runs directories')
    if args.repeats < 1:
        parser.error('--repeats must be positive')

    jobs = []  # (label, source path)
    for path in args.checkpoints:
        jobs.append((args.label or path.stem, path))
    for run_dir in args.runs:
        found = discover_checkpoints(run_dir, args.iterations)
        missing = [it for it in args.iterations if it not in found]
        if missing:
            print(f'WARNING: {run_dir.name}: missing checkpoints for iterations {missing} '
                  f'(save_interval must be 1-2)', flush=True)
        for it, checkpoint in sorted(found.items()):
            jobs.append((f'{run_dir.name}/it{it}', checkpoint))

    print(f"{'variant':<22} {'t3m,s':>7} {'drift,m':>7} {'v0.6':>7} {'v0.2':>7} {'verdict':<8} reasons", flush=True)
    results = []
    for label, source in jobs:
        try:
            weights = convert_weights(source, force=args.force_convert)
            result = screen_weights(weights, gain=args.gain, repeats=args.repeats)
        except Exception as error:  # keep the matrix running on one bad checkpoint
            result = {'weights': str(source), 'verdict': 'ERROR', 'reasons': [str(error)[:300]],
                      'time_to_3m_s': None, 'worst_drift_m': None, 'steady_mps': None,
                      'slow_steady_mps': None}
        result['label'] = label
        result['source'] = str(source)
        result['gain'] = args.gain
        results.append(result)
        print_row(result, label)

    early = [r for r in results if any(f'/it{it}' in r['label'] for it in MANDATORY_EARLY_ITERATIONS)]
    if args.runs and not early:
        print('WARNING: no it2/it4 checkpoints screened — early degradation would be missed', flush=True)

    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps({
            'baseline': {'time_s': V0_TIME_S, 'drift_m': V0_DRIFT_M, 'speed_mps': V0_SPEED_MPS},
            'thresholds': {'time_s': PASS_TIME_S, 'drift_m': PASS_DRIFT_M, 'speed_mps': PASS_SPEED_MPS},
            'gain': args.gain, 'results': results,
        }, indent=2, allow_nan=False) + '\n', encoding='utf-8')

    survivors = [r for r in results if r['verdict'] in ('PASS', 'IMPROVED')]
    survivors.sort(key=lambda r: (r['verdict'] != 'IMPROVED',
                                  -(r['steady_mps'] or 0), r['time_to_3m_s'] or 1e9))
    if survivors:
        print('\nSurvivors (ranked):')
        for rank, r in enumerate(survivors, 1):
            print(f"{rank}. {r['label']} [{r['verdict']}] t={fmt(r['time_to_3m_s'])}s "
                  f"drift={fmt(r['worst_drift_m'])}m v={fmt(r['steady_mps'])}")
    failed = sum(r['verdict'] == 'FAIL' for r in results)
    errors = sum(r['verdict'] == 'ERROR' for r in results)
    print(f'\n{len(survivors)} survived / {failed} failed / {errors} errors of {len(results)} screened')
    return 1 if errors else 0


if __name__ == '__main__':
    sys.exit(main())
