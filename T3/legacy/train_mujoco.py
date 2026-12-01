#!/usr/bin/env python3
"""Fit bounded WTW gains or command calibration in native MuJoCo."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from hashlib import sha256 as sha256_digest
import json
from pathlib import Path
import platform
from shutil import copyfile
from statistics import mean
import sys
from tempfile import TemporaryDirectory

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from policy import COMMAND_SCALE, HISTORY_LENGTH, OBSERVATION_COUNT, WalkTheseWays
from speed_report import FIXED_WINDOW, SAMPLE_INTERVAL, VELOCITY_WINDOW, Trajectory, fixed_metrics
from stress_native import MUJOCO_VERSION, SCENE, SIMULATOR_REVISION, run_scenario


# WTW emits FL, FR, RL, RR. Share each gain between left and right.
OUTPUT_ROWS = {
    'front_thigh': (1, 4),
    'front_calf': (2, 5),
    'rear_thigh': (7, 10),
    'rear_calf': (8, 11),
}
WEIGHT_KEY = 'body_3_weight'
BIAS_KEY = 'body_3_bias'
COMMAND_PARAMETERS = ('low_speed', 'high_speed', 'yaw')
COMMAND_TENSORS = ('adaptation_0_weight', 'body_0_weight')
GAIN_LIMIT = 0.10
INITIAL_SIGMA = 0.045
MIN_SIGMA = 0.005
SIGMA_DECAY = 0.70
HEADING_GAIN = 2.4
CROSS_TRACK_SLACK_M = 0.02
CROSS_TRACK_WEIGHT = 0.5
CROSS_TRACK_GUARD_FLOOR_M = 0.20
CROSS_TRACK_GUARD_SLACK_M = 0.10
REGULARIZATION = 0.01

TRAINING_CASES = tuple(
    ({'id': f'train-{round(speed * 10):02d}-{variant}', **scenario}, speed)
    for speed in (0.4, 0.6)
    for variant, scenario in (
        ('nominal', {'family': 'nominal'}),
        ('friction', {'family': 'friction', 'sliding_friction': 0.65}),
    )
)
COMMAND_CASES = (({'id': 'train-02-nominal', 'family': 'nominal'}, 0.2), *TRAINING_CASES)


def sha256(path):
    return sha256_digest(path.read_bytes()).hexdigest()


def command_calibration(parameters):
    low, high, yaw = parameters
    low_delta, high_delta = 0.55 * low, 3.60 * high
    # Parameterize the corrections at 0.1 and 0.6 m/s. Both endpoints stay positive.
    gain = 1 + (high_delta - low_delta) / 0.5
    offset = low_delta - 0.1 * (gain - 1)
    return gain, offset, 1 + 8 * yaw


def calibrate_inputs(weights, parameters):
    gain, offset, yaw_gain = command_calibration(parameters)
    for name in COMMAND_TENSORS:
        # Exclude the body's two latent inputs. Each history frame starts with gravity,
        # then scaled vx, vy and yaw rate.
        history = weights[name][:, :HISTORY_LENGTH * OBSERVATION_COUNT]
        forward = history[:, 3::OBSERVATION_COUNT].copy()
        history[:, 3::OBSERVATION_COUNT] = gain * forward
        # Use -gravity_z as the intercept input: 1 for a level body, 0 for history padding.
        history[:, 2::OBSERVATION_COUNT] -= COMMAND_SCALE[0] * offset * forward
        history[:, 5::OBSERVATION_COUNT] *= yaw_gain


def write_policy(anchor, destination, parameters, *, fit_kind='gains', compress=False):
    if not any(parameters):
        copyfile(anchor, destination)
        return

    with np.load(anchor, allow_pickle=False) as archive:
        weights = dict(archive)
    if fit_kind == 'command':
        calibrate_inputs(weights, parameters)
    else:
        gains = np.ones(12, dtype=np.float32)
        for rows, parameter in zip(OUTPUT_ROWS.values(), parameters):
            gains[list(rows)] = 1 + parameter
        weights[WEIGHT_KEY] *= gains[:, np.newaxis]
        weights[BIAS_KEY] *= gains
    save = np.savez_compressed if compress else np.savez
    save(destination, **weights)


def evaluate(anchor, workdir, parameters, fit_kind):
    with TemporaryDirectory(dir=workdir) as directory:
        weights = Path(directory) / 'walk_these_ways.npz'
        write_policy(anchor, weights, parameters, fit_kind=fit_kind)
        episodes = []
        for scenario, speed in COMMAND_CASES if fit_kind == 'command' else TRAINING_CASES:
            trace = run_scenario(scenario, weights, HEADING_GAIN, command_changes=((0.0, speed),))
            episodes.append({
                'scenario_id': scenario['id'],
                'command_mps': speed,
                'disturbances': trace['disturbances'],
                'safety_rejections': trace['native']['safety_rejections'],
                **fixed_metrics(trace, Trajectory(trace['frames'])),
            })
    return episodes


def score(episodes, baseline, parameters):
    violations = []
    speed_errors = []
    drift_penalties = []
    for episode, original in zip(episodes, baseline):
        name = episode['scenario_id']
        if not (episode['success'] and episode['disturbances']['verified'] and episode['rmse_mps'] is not None):
            violations.append(f'{name}: incomplete rollout or unverified disturbance')
            continue
        speed_errors.append((abs(episode['bias_mps']) + episode['rmse_mps']) / 2)
        peak = episode['max_abs_cross_track_m']
        base_peak = original['max_abs_cross_track_m']
        drift_penalties.append(CROSS_TRACK_WEIGHT * max(0.0, peak - base_peak - CROSS_TRACK_SLACK_M))
        if peak > max(CROSS_TRACK_GUARD_FLOOR_M, base_peak + CROSS_TRACK_GUARD_SLACK_M):
            violations.append(f'{name}: cross-track guard exceeded')
        if episode['safety_rejections'] > original['safety_rejections']:
            violations.append(f'{name}: more Safety Block rejections than the anchor')

    regularization = REGULARIZATION * mean((value / GAIN_LIMIT) ** 2 for value in parameters)
    speed_error = mean(speed_errors) if speed_errors else None
    cross_track_penalty = mean(drift_penalties) if drift_penalties else None
    return {
        'loss': None if violations else speed_error + cross_track_penalty + regularization,
        'speed_error_mps': speed_error,
        'cross_track_penalty': cross_track_penalty,
        'regularization': regularization,
        'violations': violations,
    }


def save_report(path, report):
    pending = path.with_suffix('.tmp')
    pending.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    pending.replace(path)


def fit(args, anchor, workdir):
    checkpoint = args.output / 'walk_these_ways.npz'
    report_path = args.output / 'training.json'
    rng = np.random.default_rng(args.seed)
    cases = COMMAND_CASES if args.fit == 'command' else TRAINING_CASES
    parameters = COMMAND_PARAMETERS if args.fit == 'command' else tuple(OUTPUT_ROWS)
    origin = (0.0,) * len(parameters)
    seen = {origin}
    report = {
        'status': 'running',
        'starting_weights': {'path': str(args.weights), 'sha256': sha256(anchor)},
        'training_code_sha256': sha256(Path(__file__)),
        'environment': {
            'simulator_revision': SIMULATOR_REVISION,
            'mujoco_version': mujoco.__version__,
            'numpy_version': np.__version__,
            'python_version': platform.python_version(),
            'platform': platform.platform(),
            'heading_gain': HEADING_GAIN,
        },
        'search': {
            'method': 'seeded Gaussian search around the best eligible checkpoint',
            'fit': args.fit,
            'seed': args.seed,
            'generations': args.generations,
            'population': args.population,
            'workers': args.workers,
            'absolute_parameter_limit': GAIN_LIMIT,
            'initial_sigma': INITIAL_SIGMA,
            'minimum_sigma': MIN_SIGMA,
            'sigma_decay': SIGMA_DECAY,
            'parameters': parameters,
        },
        'objective': {
            'speed_loss': 'mean over cases of (absolute fixed-window bias + fixed-window speed RMSE) / 2',
            'fixed_window_from_first_pose_s': FIXED_WINDOW,
            'velocity_window_s': VELOCITY_WINDOW,
            'sample_interval_s': SAMPLE_INTERVAL,
            'cross_track_penalty': 'mean over cases of weight times max(0, peak drift - anchor peak drift - slack)',
            'cross_track_weight': CROSS_TRACK_WEIGHT,
            'cross_track_slack_m': CROSS_TRACK_SLACK_M,
            'cross_track_guard': 'peak drift <= max(floor, anchor peak drift + guard slack)',
            'cross_track_guard_floor_m': CROSS_TRACK_GUARD_FLOOR_M,
            'cross_track_guard_slack_m': CROSS_TRACK_GUARD_SLACK_M,
            'regularization': 'weight times mean squared parameter divided by squared parameter limit',
            'regularization_weight': REGULARIZATION,
            'required': '3 m success, verified disturbances, and no increase in Safety Block rejections',
        },
        'training_cases': [{'scenario': scenario, 'command_mps': speed} for scenario, speed in cases],
        'trials': [],
    }
    if args.fit == 'command':
        report['search']['scaled_tensors'] = COMMAND_TENSORS
    else:
        report['search']['parameter_output_rows'] = OUTPUT_ROWS
        report['search']['scaled_tensors'] = [WEIGHT_KEY, BIAS_KEY]
    baseline = evaluate(anchor, workdir, origin, args.fit)
    best = {'trial': 0, 'update': 0, 'parameters': origin, 'episodes': baseline,
            **score(baseline, baseline, origin)}
    report['trials'].append(best)
    save_report(report_path, report)
    if best['loss'] is None:
        raise RuntimeError('starting checkpoint did not complete the training suite; see training.json')
    print(f"Baseline loss: {best['loss']:.6f}", flush=True)

    pool = ProcessPoolExecutor(max_workers=args.workers) if args.workers > 1 else nullcontext()
    with pool as executor:
        for update in range(1, args.generations + 1):
            candidates = []
            sigma = max(MIN_SIGMA, INITIAL_SIGMA * SIGMA_DECAY ** (update - 1))
            center = best['parameters']
            while len(candidates) < args.population:
                proposal = rng.normal(center, sigma)
                point = tuple(np.clip(proposal, -GAIN_LIMIT, GAIN_LIMIT).tolist())
                if point not in seen:
                    candidates.append(point)
                    seen.add(point)
            if executor is None:
                evaluations = [evaluate(anchor, workdir, point, args.fit) for point in candidates]
            else:
                futures = [executor.submit(evaluate, anchor, workdir, point, args.fit) for point in candidates]
                evaluations = [future.result() for future in futures]
            for point, episodes in zip(candidates, evaluations):
                row = {'trial': len(report['trials']), 'update': update, 'parameters': point,
                       'episodes': episodes, **score(episodes, baseline, point)}
                report['trials'].append(row)
                if row['loss'] is not None and row['loss'] < best['loss']:
                    best = row
            save_report(report_path, report)
            print(f"Update {update}/{args.generations}: best trial {best['trial']}, loss {best['loss']:.6f}", flush=True)

    pending_checkpoint = workdir / 'selected.npz'
    write_policy(anchor, pending_checkpoint, best['parameters'], fit_kind=args.fit, compress=True)
    WalkTheseWays(pending_checkpoint)
    pending_checkpoint.replace(checkpoint)
    report['status'] = 'complete'
    report['checkpoint'] = {
        'path': checkpoint.name,
        'sha256': sha256(checkpoint),
        'trial': best['trial'],
        'update': best['update'],
        'parameters': dict(zip(parameters, best['parameters'])),
        'loss': best['loss'],
        'changed': best['trial'] != 0,
    }
    if args.fit == 'command':
        gain, offset, yaw_gain = command_calibration(best['parameters'])
        report['checkpoint']['command_calibration'] = {
            'forward_gain': gain, 'forward_offset_mps_at_level': offset, 'yaw_gain': yaw_gain,
        }
    save_report(report_path, report)
    print(f"Selected trial {best['trial']} at update {best['update']}: {checkpoint}", flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weights', type=Path, required=True, help='anchor WTW NPZ')
    parser.add_argument('--output', type=Path, required=True, help='new run directory')
    parser.add_argument('--fit', choices=('gains', 'command'), default='gains',
                        help='fit output gains or longitudinal and yaw input calibration')
    parser.add_argument('--seed', type=int, default=20261129)
    parser.add_argument('--generations', type=int, default=4, help='use 0 to smoke-test the anchor')
    parser.add_argument('--population', type=int, default=8, help='new candidate policies per generation')
    parser.add_argument('--workers', type=int, default=4)
    args = parser.parse_args()
    if args.seed < 0 or args.generations < 0 or args.population < 1 or args.workers < 1:
        parser.error('seed and generations must be nonnegative; population and workers must be positive')
    if mujoco.__version__ != MUJOCO_VERSION:
        parser.error(f'expected the public simulator’s MuJoCo {MUJOCO_VERSION}')
    if not SCENE.is_file():
        parser.error(f'missing pinned simulator scene: {SCENE}')
    WalkTheseWays(args.weights)
    args.output.mkdir(parents=True)
    with TemporaryDirectory(dir=args.output) as directory:
        workdir = Path(directory)
        anchor = Path(copyfile(args.weights, workdir / 'anchor.npz'))
        fit(args, anchor, workdir)


if __name__ == '__main__':
    main()
