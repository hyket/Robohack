#!/usr/bin/env python3
"""Collect paired T3 native MuJoCo demonstrations for policy distillation."""

import argparse
import hashlib
import json
import os
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

# Each worker runs a small policy at 50 Hz. One BLAS thread per process is enough.
for variable in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'VECLIB_MAXIMUM_THREADS'):
    os.environ.setdefault(variable, '1')

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'T3'))

import stress_native as native
from demo import SPEED_PROFILE, SPEED_PROFILE_DURATION_S, WARMUP_S
from policy import COMMAND_SCALE, HISTORY_LENGTH
from speed_report import FIXED_WINDOW, VELOCITY_WINDOW, Trajectory


WEIGHTS = ROOT / 'output/t3-training/model-catalog/weights/v0-ppo-control-200.npz'
SPEEDS = (0.1, 0.2, 0.4, 0.6)
HEADING_GAIN = 2.4
FIXED_DURATION_S = 8.0
TRANSITION_S = 1.0


@dataclass(frozen=True)
class Teacher:
    name: str
    forward: tuple
    lateral: tuple
    ramp_s: float = 0.0


ANCHOR = Teacher('v0-anchor', SPEEDS, (0., 0., 0., 0.))
TEACHERS = (
    Teacher('calibration', (0.035, 0.16, 0.55, 0.96), (0., 0., 0., 0.)),
    Teacher('moderate-ramp', (0.035, 0.16, 0.53, 0.84), (-0.03, -0.04, 0., 0.045), 0.65),
    Teacher('fast-ramp', (0.02, 0.145, 0.57, 0.94), (-0.055, -0.065, 0.015, 0.070), 0.65),
    Teacher('light-trim', (0.06, 0.175, 0.52, 0.79), (-0.025, -0.025, 0., 0.045), 0.40),
)
SCENARIOS = (
    {'id': 'nominal', 'family': 'distillation'},
    {'id': 'held', 'family': 'distillation', 'start_hold_s': 0.24, 'control_intervals_ms': [10, 12, 10, 14]},
)


def capture_policy(teacher, samples):
    class RecordingPolicy(native.WalkTheseWays):
        def reset(self):
            super().reset()
            self.external_commands = np.zeros((HISTORY_LENGTH, 3), dtype=np.float32)
            self.external_speed = None
            self.command_start_ns = None
            self.internal_vx = None

        def step(self, quaternion_wxyz, q, dq, velocity):
            vx, vy, yaw = velocity
            speed_index = SPEEDS.index(vx)
            target_vx = teacher.forward[speed_index]
            if vx != self.external_speed:
                self.external_speed = vx
                self.command_start_ns = self.stamp_ns
                self.start_vx = self.internal_vx if self.internal_vx is not None else min(0.2, target_vx)
            elapsed = (self.stamp_ns - self.command_start_ns) / native.NS_PER_S
            if teacher.ramp_s:
                blend = min(elapsed / teacher.ramp_s, 1.0)
                self.internal_vx = self.start_vx + blend * (target_vx - self.start_vx)
            else:
                self.internal_vx = target_vx
            target = super().step(
                quaternion_wxyz, q, dq, (self.internal_vx, vy + teacher.lateral[speed_index], yaw),
            )

            # The teacher retains its own inputs. The recorded copy represents
            # exactly the history a student would see on the same trajectory.
            self.external_commands[:-1] = self.external_commands[1:]
            command = np.asarray(velocity, dtype=np.float32) * COMMAND_SCALE[:3]
            self.external_commands[-1] = np.clip(command, -100, 100)
            history = self.history.copy()
            history[:, 3:6] = self.external_commands
            samples.append((
                self.stamp_ns / native.NS_PER_S, vx, elapsed < TRANSITION_S,
                history.ravel(), self.action.copy(),
            ))
            return target

    return RecordingPolicy


def tracking_metrics(trace, trajectory, fixed_speed):
    end = trajectory.times[-1]
    origin = WARMUP_S if fixed_speed is not None else SPEED_PROFILE[1][0]
    peak = None
    if end >= origin:
        origin_y = trajectory.position(origin, trajectory.lateral)
        peak = max(abs(y - origin_y) for t, y in zip(trajectory.times, trajectory.lateral) if t >= origin)

    changes = trace['command_changes']
    if fixed_speed is not None:
        ranges = [(FIXED_WINDOW[0], min(FIXED_WINDOW[1], end), fixed_speed)]
    else:
        ranges = [(start, stop, speed) for (start, speed), stop in zip(
            changes[1:], [stamp for stamp, _ in changes[2:]] + [end],
        )]

    all_errors = []
    phases = []
    for start, stop, command in ranges:
        achieved = [speed for _, speed in trajectory.speed_samples(start, stop)]
        if not achieved:
            continue
        errors = np.asarray(achieved) - command
        all_errors.extend(errors)
        phases.append({
            'command_mps': command, 'start_s': start, 'end_s': stop,
            'achieved_mps': float(np.mean(achieved)),
            'signed_error_mps': float(errors.mean()),
            'tracking_mae_mps': float(np.abs(errors).mean()),
        })

    errors = np.asarray(all_errors)
    return {
        'status': trace['result']['status'],
        'fall_condition': trace['result']['fall_condition'],
        'elapsed_sim_s': end,
        'peak_drift_m': peak,
        'signed_error_mps': float(errors.mean()) if len(errors) else None,
        'tracking_mae_mps': float(np.abs(errors).mean()) if len(errors) else None,
        'tracking_rmse_mps': float(np.sqrt(np.mean(errors ** 2))) if len(errors) else None,
        'safety_rejections': trace['native']['safety_rejections'],
        'disturbances_verified': trace['disturbances']['verified'],
        'phases': phases,
    }


def collect_episode(weights, scenario, fixed_speed, teacher, episode_id):
    samples = []

    class TimedController(native.Controller):
        def command(self, now_ns, observation, velocity):
            self.policy.stamp_ns = now_ns
            return super().command(now_ns, observation, velocity)

    changes = SPEED_PROFILE if fixed_speed is None else ((0.0, fixed_speed),)
    duration = SPEED_PROFILE_DURATION_S if fixed_speed is None else FIXED_DURATION_S
    with (
        patch.object(native, 'WalkTheseWays', capture_policy(teacher, samples)),
        patch.object(native, 'Controller', TimedController),
    ):
        trace = native.run_scenario(
            scenario, weights, HEADING_GAIN, command_changes=changes, profile_duration=duration, tuning='stock',
        )
    trajectory = Trajectory(trace['frames'])
    metrics = tracking_metrics(trace, trajectory, fixed_speed)
    if samples:
        stamps, speeds, transitions, histories, actions = zip(*samples)
        achieved = [trajectory.speed(max(0., stamp - VELOCITY_WINDOW), stamp) for stamp in stamps]
        data = {
            'history': np.stack(histories),
            'actions': np.stack(actions),
            'speed': np.asarray(speeds, dtype=np.float32),
            'episode': np.full(len(samples), episode_id, dtype=np.int32),
            'is_anchor': np.full(len(samples), teacher == ANCHOR, dtype=np.bool_),
            'is_transition': np.asarray(transitions, dtype=np.bool_),
            'achieved_speed': np.asarray(achieved, dtype=np.float32),
        }
    else:
        data = None
    return {
        'episode': episode_id, 'teacher': asdict(teacher), 'frames': len(samples), **metrics,
    }, data


def usable(row):
    return (row['status'] == 'complete' and row['frames'] > 0 and row['disturbances_verified']
            and row['safety_rejections'] == 0 and row['tracking_mae_mps'] is not None)


def paired_course(job):
    weights, scenario, speed, teachers, first_id = job
    anchor, anchor_data = collect_episode(weights, scenario, speed, ANCHOR, first_id)
    anchor['classification'] = 'anchor' if usable(anchor) else 'failed_anchor'
    anchor['included'] = usable(anchor)
    candidates = []
    for episode_id, teacher in enumerate(teachers, first_id + 1):
        row, data = collect_episode(weights, scenario, speed, teacher, episode_id)
        row.update(classification='failed', included=False)
        if usable(row) and not anchor['included']:
            row['classification'] = 'unpaired'
        if usable(row) and anchor['included']:
            gain = anchor['tracking_mae_mps'] - row['tracking_mae_mps']
            peak_delta = row['peak_drift_m'] - anchor['peak_drift_m']
            row.update(tracking_improvement_mps=gain, peak_drift_delta_m=peak_delta)
            if gain > 1e-3:
                row['classification'] = 'improving' if peak_delta <= 0 else 'improving_with_extra_drift'
            else:
                row['classification'] = 'no_tracking_improvement'
        candidates.append((row, data))

    def rank(candidate):
        row = candidate[0]
        return row['tracking_mae_mps'], row['peak_drift_m']

    improving = sorted((item for item in candidates if item[0]['classification'] == 'improving'), key=rank)
    selected = [anchor_data] if anchor['included'] else []
    if improving:
        best, best_data = improving[0]
        best['included'] = True
        selected.append(best_data)
    for batch in selected:
        batch['split_group'] = np.full(len(batch['episode']), first_id, dtype=np.int32)

    return {
        'scenario': scenario, 'fixed_speed_mps': speed,
        'coverage': 'improving' if improving else anchor['classification'],
        'episodes': [anchor, *(row for row, _ in candidates)],
    }, selected


def jobs_for(weights, smoke):
    if smoke:
        return [(weights, SCENARIOS[0], 0.6, (TEACHERS[1],), 0)]
    jobs = []
    next_id = 0
    for speed in (*SPEEDS, None):
        for scenario, teachers in zip(SCENARIOS, (TEACHERS[:3], (TEACHERS[1], TEACHERS[3]))):
            jobs.append((weights, scenario, speed, teachers, next_id))
            next_id += 1 + len(teachers)
    return jobs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weights', type=Path, default=WEIGHTS, help='starting Walk These Ways NPZ')
    parser.add_argument('--output', type=Path, required=True, help='dataset path ending in .npz')
    parser.add_argument('--workers', type=int, default=3)
    parser.add_argument('--smoke', action='store_true', help='run only one paired 0.6 m/s collection')
    args = parser.parse_args()
    if args.workers < 1:
        parser.error('--workers must be positive')
    if args.output.suffix != '.npz':
        parser.error('--output must end in .npz')
    report_path = args.output.with_suffix('.json')
    if args.output.exists() or report_path.exists():
        parser.error('dataset or report already exists')
    if not args.weights.is_file():
        parser.error(f'weights missing: {args.weights}')
    if native.mujoco.__version__ != native.MUJOCO_VERSION or not native.SCENE.is_file():
        parser.error(f'expected MuJoCo {native.MUJOCO_VERSION} and scene {native.SCENE}')

    courses = []
    batches = []
    jobs = jobs_for(args.weights.resolve(), args.smoke)
    with ProcessPoolExecutor(max_workers=min(args.workers, len(jobs))) as workers:
        for result, selected in workers.map(paired_course, jobs):
            courses.append(result)
            batches.extend(selected)
            print(result['scenario']['id'], result['fixed_speed_mps'], result['coverage'], flush=True)
    if not batches:
        raise RuntimeError('no usable demonstrations collected')
    dataset = {key: np.concatenate([batch[key] for batch in batches]) for key in batches[0]}
    coverage = {}
    for result in courses:
        speed = result['fixed_speed_mps']
        coverage.setdefault('profile' if speed is None else str(speed), {})[result['scenario']['id']] = result['coverage']
    evaluated_bins = [speed for speed in SPEEDS if str(speed) in coverage]
    improving_bins = [speed for speed in evaluated_bins if 'improving' in coverage[str(speed)].values()]
    report = {
        'source_weights': str(args.weights.resolve()),
        'source_sha256': hashlib.sha256(args.weights.read_bytes()).hexdigest(),
        'simulator_revision': native.SIMULATOR_REVISION,
        'mujoco_version': native.MUJOCO_VERSION,
        'heading_gain': HEADING_GAIN,
        'fixed_duration_s': FIXED_DURATION_S,
        'fixed_tracking_window_s': FIXED_WINDOW,
        'velocity_window_s': VELOCITY_WINDOW,
        'transition_duration_s': TRANSITION_S,
        'safety_block': True,
        'rows': len(dataset['speed']),
        'anchor_rows': int(dataset['is_anchor'].sum()),
        'teacher_rows': int((~dataset['is_anchor']).sum()),
        'transition_rows': int(dataset['is_transition'].sum()),
        'evaluated_fixed_bins_mps': evaluated_bins,
        'improving_fixed_bins_mps': improving_bins,
        'uncovered_fixed_bins_mps': [speed for speed in evaluated_bins if speed not in improving_bins],
        'coverage': coverage,
        'courses': courses,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=args.output.parent) as temporary:
        temporary = Path(temporary)
        staged_dataset = temporary / 'dataset.npz'
        staged_report = temporary / 'report.json'
        np.savez_compressed(staged_dataset, **dataset)
        staged_report.write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
        os.link(staged_report, report_path)
        try:
            os.link(staged_dataset, args.output)
        except OSError:
            report_path.unlink()
            raise
    print(f"{report['rows']} rows ({report['anchor_rows']} anchor) -> {args.output}")


if __name__ == '__main__':
    main()
