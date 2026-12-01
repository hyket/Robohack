#!/usr/bin/env python3
"""Screen demonstration-trained policies against one baseline in native MuJoCo."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
import json
import math
import os
from pathlib import Path
import re
from statistics import mean, median
import sys
from zipfile import BadZipFile


T3 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(T3))  # The existing native runner uses sibling imports.

from demo import SPEED_PROFILE, SPEED_PROFILE_DURATION_S, simulator_directory
from model_catalog import load_policy, sha256, tensor_sha256
from speed_report import Trajectory, fixed_metrics, profile_metrics
from straight_metrics import episode_metrics


MODEL_ID = re.compile(r'v[0-9]+-[a-z0-9]+(?:-[a-z0-9]+)*')
MODEL_FILE_IDS = {'B.R.U.T.npz': 'v6-last-two-8'}
HEADING_GAIN = 2.4
TUNING = os.environ.get('T3_SCREEN_TUNING', 'stock')
if TUNING not in ('stock', 'validated'):
    raise SystemExit('T3_SCREEN_TUNING must be stock or validated')
ABSOLUTE_BIAS_TARGET_MPS = 0.03
SCREEN_SPEEDS = (0.1, 0.2, 0.4, 0.6)
CONFIRM_SPEEDS = (0.1, 0.2, 0.3, 0.4, 0.5, 0.6)
# These terrain, stand and cadence combinations are held out from demonstrations.
SCREEN_CASES = (('screen-mixed', 0.72, 1.80, (10, 12, 10, 14)),)
CONFIRM_CASES = (
    ('confirm-low-friction', 0.57, 2.60, (12, 10, 10, 14)),
    ('confirm-short-stand', 0.68, 1.64, (10, 10, 12)),
    ('confirm-high-friction', 0.91, 3.06, (14, 10, 12, 10)),
)
FIXED_METRICS = ('rmse_mps', 'abs_bias_mps', 'max_abs_cross_track_m', 'time_to_3m_s')
PROFILE_METRICS = ('mean_phase_rmse_mps', 'max_abs_cross_track_m')
TUNING_FIELDS = ('heading_gain', 'tuning', 'forward_boost_mps', 'start_ramp_s', 'lateral_bias_mps')


def policy_hashes(path):
    return {'path': str(path), 'file_sha256': sha256(path),
            'tensor_sha256': tensor_sha256(load_policy(path))}


def measure(job):
    from stress_native import run_scenario

    weights, scenario, command, trace_path = job
    is_profile = command is None
    row = {'case': scenario['id'], 'test': 'profile' if is_profile else str(command)}
    changes = SPEED_PROFILE if is_profile else ((0.0, command),)
    try:
        trace = run_scenario(
            scenario, weights, HEADING_GAIN, command_changes=changes,
            profile_duration=SPEED_PROFILE_DURATION_S if is_profile else None, tuning=TUNING,
        )
        row.update(status=trace['result']['status'],
                   fall_condition=trace['result']['fall_condition'],
                   safety_rejections=trace['native']['safety_rejections'],
                   first_safety_rejection=trace['native']['first_safety_rejection'],
                   controller={name: trace['native'][name] for name in TUNING_FIELDS},
                   disturbances_verified=trace['disturbances']['verified'])
        if trace_path is not None:
            import gzip

            trace_path.parent.mkdir(parents=True, exist_ok=True)
            with gzip.open(trace_path, 'xt', compresslevel=1, encoding='utf-8') as output:
                json.dump(trace, output, separators=(',', ':'), allow_nan=False)
        if len(trace['frames']) < 2:
            if is_profile:
                return {**row, 'error': 'fewer than two pose samples'}
            return {**row, **episode_metrics(trace)}
        trajectory = Trajectory(trace['frames'])
        if is_profile:
            if any(not all(map(math.isfinite, frame[:8])) for frame in trace['frames']):
                raise ValueError('non-finite pose sample')
            row.update(profile_metrics(trace, trajectory))
            # The first phase is the warmup. Include the final zero-speed phase.
            errors = [phase['rmse_mps'] for phase in row['phases'][1:]]
            row['mean_phase_rmse_mps'] = (
                mean(errors) if len(errors) == len(SPEED_PROFILE) - 1 and None not in errors else None
            )
            row['success'] = row['status'] == 'complete' and row['mean_phase_rmse_mps'] is not None
        else:
            # fixed_metrics calls the shared episode_metrics for scoring/straightness.
            row.update(fixed_metrics(trace, trajectory))
            row['abs_bias_mps'] = None if row['bias_mps'] is None else abs(row['bias_mps'])
    except (OSError, KeyError, TypeError, ValueError, RuntimeError) as exc:
        row.update(status='error', success=False, error=f'{type(exc).__name__}: {exc}')
    return row


def evaluate(executor, path, cases, speeds, trace_dir):
    jobs = []
    for case in cases:
        for speed in (*speeds, None):
            test = 'profile' if speed is None else f'fixed-{speed}'
            trace = None if trace_dir is None else trace_dir / case['id'] / f'{test}.json.gz'
            jobs.append((path, case, speed, trace))
    return list(executor.map(measure, jobs) if executor is not None else map(measure, jobs))


def summarize(rows):
    groups = {}
    for row in rows:
        groups.setdefault(row['test'], []).append(row)
    by_test = {}
    for test, group in groups.items():
        metrics = PROFILE_METRICS if test == 'profile' else FIXED_METRICS
        stats = {'episodes': len(group), 'successes': sum(bool(row.get('success')) for row in group)}
        for metric in metrics:
            values = [row[metric] for row in group if row.get('success') and row.get(metric) is not None]
            stats[metric] = ({'mean': mean(values), 'median': median(values), 'worst': max(values)}
                             if len(values) == len(group) else None)
        by_test[test] = stats
    bins = [stats['rmse_mps'] for test, stats in by_test.items() if test != 'profile']
    complete = bins and all(item is not None for item in bins)
    return {
        'by_command': by_test,
        'mean_fixed_rmse_mps': mean(item['mean'] for item in bins) if complete else None,
        'worst_bin_mean_rmse_mps': max(item['mean'] for item in bins) if complete else None,
        'worst_fixed_episode_rmse_mps': max(item['worst'] for item in bins) if complete else None,
    }


def episode_vetoes(row):
    vetoes = []
    if not row.get('success'):
        vetoes.append(row.get('error') or row.get('failure') or row['status'])
    if not row.get('disturbances_verified'):
        vetoes.append('scenario friction or disturbance not verified')
    required = ('max_abs_cross_track_m', 'safety_rejections')
    required += ('mean_phase_rmse_mps',) if row['test'] == 'profile' else ('rmse_mps', 'abs_bias_mps', 'time_to_3m_s')
    for metric in required:
        value = row.get(metric)
        if value is None or not math.isfinite(value):
            vetoes.append(f'{metric} missing or non-finite')
    return vetoes


def compare(rows, baseline_rows, *, speed_tolerance, lateral_tolerance, minimum_improvement):
    """Require each matched command/condition to stay within its own baseline."""
    vetoes = []
    pairs = []
    safety_and_drift_met = True
    for row, baseline in zip(rows, baseline_rows, strict=True):
        label = {'case': row['case'], 'test': row['test']}
        if (row['case'], row['test']) != (baseline['case'], baseline['test']):
            raise ValueError(f'unmatched holdout episode {label}')
        candidate_problems, baseline_problems = episode_vetoes(row), episode_vetoes(baseline)
        vetoes.extend({**label, 'reason': reason} for reason in candidate_problems)
        vetoes.extend({**label, 'reason': f'baseline: {reason}'} for reason in baseline_problems)
        if candidate_problems or baseline_problems:
            safety_and_drift_met = False
            continue

        comparisons = [
            ('max_abs_cross_track_m', row['max_abs_cross_track_m'], baseline['max_abs_cross_track_m'],
             lateral_tolerance),
            ('safety_rejections', row['safety_rejections'], baseline['safety_rejections'], 0),
        ]
        if row['test'] == 'profile':
            for index, (phase, ref_phase) in enumerate(zip(row['phases'][1:], baseline['phases'][1:], strict=True), 1):
                comparisons.append((f'phase_{index}_rmse_mps', phase['rmse_mps'], ref_phase['rmse_mps'], speed_tolerance))
        else:
            for metric in ('rmse_mps', 'abs_bias_mps'):
                comparisons.append((metric, row[metric], baseline[metric], speed_tolerance))
        deltas = {}
        for metric, value, ref, tolerance in comparisons:
            delta = value - ref
            deltas[metric] = delta
            if delta > tolerance:
                vetoes.append({**label, 'reason': 'paired regression', 'metric': metric,
                               'candidate': value, 'baseline': ref, 'tolerance': tolerance})
                if metric in ('max_abs_cross_track_m', 'safety_rejections'):
                    safety_and_drift_met = False
        pairs.append({**label, 'candidate_minus_baseline': deltas})

    summary = summarize(rows)
    candidate_error = summary['mean_fixed_rmse_mps']
    baseline_error = summarize(baseline_rows)['mean_fixed_rmse_mps']
    improvement = None if candidate_error is None or baseline_error is None else baseline_error - candidate_error
    if improvement is None or improvement < minimum_improvement - 1e-12:
        vetoes.append({'reason': 'insufficient mean fixed-speed RMSE improvement',
                       'improvement_mps': improvement, 'minimum_mps': minimum_improvement})
    target = absolute_target(summary, safety_and_drift_met)
    return {**summary, 'eligible': not vetoes, 'improvement_mps': improvement,
            'absolute_target': target, 'paired_deltas': pairs, 'vetoes': vetoes}


def absolute_target(summary, safety_and_drift_met):
    outside_target = []
    for test, stats in summary['by_command'].items():
        if test == 'profile':
            continue
        bias = stats['abs_bias_mps']
        if bias is None or bias['median'] > ABSOLUTE_BIAS_TARGET_MPS:
            outside_target.append(test)
    return {'met': safety_and_drift_met and not outside_target,
            'max_median_absolute_bias_mps': ABSOLUTE_BIAS_TARGET_MPS,
            'safety_and_drift_met': safety_and_drift_met, 'commands_outside_target': outside_target}


def positive_int(value):
    result = int(value)
    if result < 1:
        raise argparse.ArgumentTypeError('must be a positive integer')
    return result


def nonnegative_float(value):
    result = float(value)
    if not math.isfinite(result) or result < 0.0:
        raise argparse.ArgumentTypeError('must be finite and nonnegative')
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', type=Path, required=True, help='shared v0-ppo-control-200 NPZ')
    parser.add_argument('--candidates', type=Path, required=True,
                        help='directory with top-level <model-id>.npz files or B.R.U.T.npz')
    parser.add_argument('--output', type=Path, required=True, help='new directory for summary.json and optional traces')
    parser.add_argument('--limit', type=positive_int, help='cap simulations to this many valid, distinct candidates in filename order')
    parser.add_argument('--workers', type=positive_int, default=min(4, os.cpu_count() or 1))
    parser.add_argument('--confirm', action='store_true', help='use three fresh conditions and include the 0.3 and 0.5 m/s bins')
    parser.add_argument('--keep-traces', action='store_true', help='write the native traces as gzip JSON')
    parser.add_argument('--speed-tolerance', type=nonnegative_float, default=1e-6,
                        help='maximum paired RMSE or absolute bias regression in m/s (default 1e-6)')
    parser.add_argument('--lateral-tolerance', type=nonnegative_float, default=1e-6,
                        help='maximum paired peak cross-track regression in m (default 1e-6)')
    parser.add_argument('--minimum-improvement', type=nonnegative_float, default=0.005,
                        help='required drop in mean per-command fixed RMSE in m/s (default 0.005)')
    args = parser.parse_args()
    if args.minimum_improvement <= 0.0:
        parser.error('--minimum-improvement must be positive')
    if not args.baseline.is_file() or not args.candidates.is_dir():
        parser.error('expected the baseline file and a candidates directory')
    if args.output.exists() and (not args.output.is_dir() or any(args.output.iterdir())):
        parser.error('the output directory must be new or empty')
    paths = sorted(path for path in args.candidates.glob('*.npz') if path.is_file())
    if not paths:
        parser.error('no top-level NPZ candidates found')

    for variable in ('OPENBLAS_NUM_THREADS', 'OMP_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
        os.environ.setdefault(variable, '1')
    scene = simulator_directory() / 'models/mujoco/unitree_go1/scene.xml'
    if not scene.is_file():
        parser.error(f'missing pinned simulator scene: {scene}')
    try:
        from stress_native import MUJOCO_VERSION, SIMULATOR_REVISION, mujoco
    except ImportError as exc:
        parser.error(f'native simulator dependencies unavailable: {exc}')
    if mujoco.__version__ != MUJOCO_VERSION:
        parser.error(f'expected MuJoCo {MUJOCO_VERSION}, found {mujoco.__version__}')

    baseline_path = args.baseline.resolve()
    invalid_policy = (BadZipFile, EOFError, OSError, KeyError, TypeError, ValueError)
    try:
        baseline = policy_hashes(baseline_path)
    except invalid_policy as exc:
        parser.error(f'invalid baseline: {exc}')
    baseline_id = MODEL_FILE_IDS.get(baseline_path.name, baseline_path.stem)
    seen = {baseline['tensor_sha256']: baseline_id}
    candidates = {}
    selected = []
    for path in paths:
        model = MODEL_FILE_IDS.get(path.name, path.stem)
        if model in candidates:
            parser.error(f'multiple candidate files for {model}')
        path = path.absolute()
        candidate = {'path': str(path), 'eligible': False, 'vetoes': []}
        candidates[model] = candidate
        if not MODEL_ID.fullmatch(model):
            candidate['vetoes'].append({'reason': 'invalid T3 model ID in filename'})
            continue
        try:
            candidate.update(policy_hashes(path))
        except invalid_policy as exc:
            candidate['vetoes'].append({'reason': f'invalid T3 policy: {exc}'})
            continue
        digest = candidate['tensor_sha256']
        if digest in seen:
            candidate['vetoes'].append({'reason': 'identical policy tensors', 'same_as': seen[digest]})
        elif args.limit is not None and len(selected) >= args.limit:
            candidate['vetoes'].append({'reason': 'not evaluated due to --limit'})
        else:
            selected.append((model, path))
            seen[digest] = model

    speeds = CONFIRM_SPEEDS if args.confirm else SCREEN_SPEEDS
    conditions = CONFIRM_CASES if args.confirm else SCREEN_CASES
    cases = [dict(id=case, family='gpt-holdout', sliding_friction=friction,
                  start_hold_s=hold, control_intervals_ms=cadence)
             for case, friction, hold, cadence in conditions]
    thresholds = dict(speed_tolerance=args.speed_tolerance, lateral_tolerance=args.lateral_tolerance,
                      minimum_improvement=args.minimum_improvement)
    args.output.mkdir(parents=True, exist_ok=True)
    traces = args.output.resolve() / 'traces' if args.keep_traces else None
    executor = ProcessPoolExecutor(max_workers=args.workers) if args.workers > 1 else nullcontext()
    with executor as pool:
        print(f'Evaluating baseline {baseline_id}', flush=True)
        baseline_rows = evaluate(pool, baseline_path, cases, speeds, traces / 'baseline' if traces else None)
        baseline.update(summarize(baseline_rows), episodes=baseline_rows)
        baseline['vetoes'] = [
            {'case': row['case'], 'test': row['test'], 'reason': reason}
            for row in baseline_rows for reason in episode_vetoes(row)
        ]
        baseline['absolute_target'] = absolute_target(baseline, not baseline['vetoes'])
        for model, path in selected:
            print(f'Evaluating {model}', flush=True)
            rows = evaluate(pool, path, cases, speeds, traces / model if traces else None)
            candidates[model].update(compare(rows, baseline_rows, **thresholds), episodes=rows)

    ranking = sorted((model for model in candidates if candidates[model]['eligible']),
                     key=lambda model: (candidates[model]['mean_fixed_rmse_mps'],
                                        candidates[model]['worst_bin_mean_rmse_mps'], model))
    tuning = next((row['controller'] for row in baseline_rows if 'controller' in row), {})
    report = {
        'stage': 'confirm' if args.confirm else 'screen', 'native_simulator_revision': SIMULATOR_REVISION,
        'mujoco_version': mujoco.__version__, 'imu_heading_gain': HEADING_GAIN, 'tuning': TUNING,
        'forward_boost_mps': tuning.get('forward_boost_mps'),
        'start_ramp_s': tuning.get('start_ramp_s'),
        'lateral_bias_mps': tuning.get('lateral_bias_mps'),
        'conditions': cases, 'fixed_commands_mps': speeds, 'speed_profile': SPEED_PROFILE,
        'speed_profile_duration_s': SPEED_PROFILE_DURATION_S,
        'thresholds': thresholds, 'baseline': baseline, 'candidates': candidates,
        'ranking': ranking, 'winner': ranking[0] if ranking else None,
        'selection_status': 'eligible_policy_found' if ranking else 'no_eligible_policy',
        'absolute_target_candidates': [model for model, candidate in candidates.items()
                                       if candidate.get('absolute_target', {}).get('met')],
    }
    destination = args.output / 'summary.json'
    with destination.open('x', encoding='utf-8') as output:
        json.dump(report, output, indent=2, allow_nan=False)
        output.write('\n')
    print(f'{destination} ({ranking[0] if ranking else "no eligible policy"})')


if __name__ == '__main__':
    main()
