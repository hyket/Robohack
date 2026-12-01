#!/usr/bin/env python3
"""Summarize fixed and changing forward commands from T3 pose traces."""

import argparse
from bisect import bisect_left
import json
import math
from pathlib import Path
from statistics import median

if __package__:
    from .demo import SPEED_PROFILE, WARMUP_S, euler_angles
    from .straight_metrics import episode_metrics
else:
    from demo import SPEED_PROFILE, WARMUP_S, euler_angles
    from straight_metrics import episode_metrics


FIXED_WINDOW = (WARMUP_S + 2.0, WARMUP_S + 4.0)
VELOCITY_WINDOW = 0.4
SAMPLE_INTERVAL = 0.05
SETTLING_TOLERANCE = 0.05
SETTLING_HOLD = 0.5
RESPONSE_FRACTION = 0.2
RESPONSE_HOLD = 0.15


class Trajectory:
    def __init__(self, frames):
        if len(frames) < 2:
            raise ValueError('expected at least two pose samples')
        self.start, x0, y0 = frames[0][:3]
        yaw = euler_angles(*frames[0][4:8])[2]
        c, s = math.cos(yaw), math.sin(yaw)
        self.times = [frame[0] - self.start for frame in frames]
        if not all(math.isfinite(t) for t in self.times) or any(
            b <= a for a, b in zip(self.times, self.times[1:])
        ):
            raise ValueError('expected strictly increasing finite timestamps')
        self.forward = [c * (x - x0) + s * (y - y0) for _, x, y, *_ in frames]
        self.lateral = [-s * (x - x0) + c * (y - y0) for _, x, y, *_ in frames]

    def position(self, time, positions):
        if not self.times[0] <= time <= self.times[-1]:
            raise ValueError('position timestamp outside trace')
        right = bisect_left(self.times, time)
        if right == 0:
            return positions[0]
        left_time = self.times[right - 1]
        right_time = self.times[right]
        fraction = (time - left_time) / (right_time - left_time)
        return positions[right - 1] + (positions[right] - positions[right - 1]) * fraction

    def speed(self, start, end):
        return (self.position(end, self.forward) - self.position(start, self.forward)) / (end - start)

    def speed_samples(self, start, end):
        """Return causal averages, with the sample time at the end of its window."""
        count = math.floor((end - start - VELOCITY_WINDOW + 1e-9) / SAMPLE_INTERVAL) + 1
        samples = []
        for index in range(count):
            left = start + index * SAMPLE_INTERVAL
            right = min(left + VELOCITY_WINDOW, end)
            samples.append((right, self.speed(left, right)))
        return samples


def rmse(samples, command):
    return math.sqrt(sum((speed - command) ** 2 for _, speed in samples) / len(samples))


def fixed_metrics(trace, trajectory):
    metrics = episode_metrics(trace)
    start, end = FIXED_WINDOW
    command = trace['result']['speed_mps']
    if trajectory.times[-1] < end:
        return {**metrics, 'steady_mps': None, 'bias_mps': None, 'rmse_mps': None}
    steady = trajectory.speed(start, end)
    return {
        **metrics, 'steady_mps': steady, 'bias_mps': steady - command,
        'rmse_mps': rmse(trajectory.speed_samples(start, end), command),
    }


def first_sustained(samples, start, hold, meets_condition):
    first = None
    for time, speed in samples:
        if not meets_condition(speed):
            first = None
            continue
        if first is None:
            first = time
        if time - first >= hold - 1e-9:
            return first - start
    return None


def profile_metrics(trace, trajectory):
    changes = [(stamp - trajectory.start, speed) for stamp, speed in trace['command_changes']]
    if not changes or changes[0][0] != 0 or any(
        b[0] <= a[0] for a, b in zip(changes, changes[1:])
    ):
        raise ValueError('invalid command timestamps')
    status = trace['result']['status']
    expected = [speed for _, speed in SPEED_PROFILE]
    if [speed for _, speed in changes] != expected[:len(changes)] or (
        status == 'complete' and len(changes) != len(expected)
    ):
        raise ValueError('unexpected command profile')
    end = trajectory.times[-1]
    phases = []
    for index, (start, command) in enumerate(changes):
        stop = changes[index + 1][0] if index + 1 < len(changes) else end
        samples = trajectory.speed_samples(start, stop)
        baseline = None
        response = None
        overshoot = None
        if index > 0 and samples:
            previous_start, previous_command = changes[index - 1]
            baseline = trajectory.speed(max(start - 1.0, previous_start), start)
            change = command - previous_command
            direction = math.copysign(1.0, change)
            response = first_sustained(samples, start, RESPONSE_HOLD, lambda speed:
                                       direction * (speed - baseline) >= RESPONSE_FRACTION * abs(change))
            overshoot = max(0.0, max(direction * (speed - command) for _, speed in samples))
        phases.append({
            'start_s': start, 'end_s': stop, 'command_mps': command,
            'tail_mps': trajectory.speed(stop - 2.0, stop) if stop - start >= 2.0 else None,
            'pre_change_mps': baseline,
            'response_s': response,
            'settle_s': first_sustained(samples, start, SETTLING_HOLD,
                                        lambda speed: abs(speed - command) <= SETTLING_TOLERANCE),
            'overshoot_mps': overshoot,
            'rmse_mps': rmse(samples, command) if samples else None,
        })
    move_time = changes[1][0] if len(changes) > 1 else end
    origin_y = trajectory.position(move_time, trajectory.lateral)
    lateral = [abs(value - origin_y) for t, value in zip(trajectory.times, trajectory.lateral) if t >= move_time]
    overshoot_m = None
    if len(changes) == len(expected):
        stop_time = changes[-1][0]
        origin_x = trajectory.position(stop_time, trajectory.forward)
        overshoot_m = max(0.0, max(x - origin_x for t, x in zip(trajectory.times, trajectory.forward) if t >= stop_time))
    return {
        'status': status, 'fall_condition': trace['result'].get('fall_condition'),
        'max_abs_cross_track_m': max(lateral), 'forward_after_stop_m': overshoot_m,
        'forward_m': trajectory.forward[-1] - trajectory.position(move_time, trajectory.forward),
        'safety_rejections': trace.get('native', {}).get('safety_rejections'),
        'phases': phases,
    }


def summarize(directory):
    report = {'fixed': {}, 'profile': {}}
    for path in sorted(directory.glob('fixed/**/*.json')):
        arm = path.parent.name
        trace = json.loads(path.read_text())
        command = str(trace['result']['speed_mps'])
        row = fixed_metrics(trace, Trajectory(trace['frames']))
        by_arm = report['fixed'].setdefault(command, {})
        by_arm.setdefault(arm, []).append({'trace': str(path.relative_to(directory)), **row})
    for path in sorted(directory.glob('profile/**/*.json')):
        arm = path.parent.name
        trace = json.loads(path.read_text())
        row = profile_metrics(trace, Trajectory(trace['frames']))
        report['profile'].setdefault(arm, []).append({'trace': str(path.relative_to(directory)), **row})
    for arms in report['fixed'].values():
        for arm, rows in arms.items():
            passed = [row for row in rows if row['success']]
            metrics = ('steady_mps', 'bias_mps', 'rmse_mps', 'time_to_3m_s', 'max_abs_cross_track_m')
            medians = {}
            for metric in metrics:
                values = [row[metric] for row in passed if row[metric] is not None]
                medians[metric] = median(values) if values else None
            arms[arm] = {'successes': len(passed), 'total': len(rows), 'median': medians, 'episodes': rows}
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory', type=Path, help='evaluation directory with native and ROS traces')
    args = parser.parse_args()
    report = {
        'fixed_window_from_first_pose_s': FIXED_WINDOW,
        'velocity_window_s': VELOCITY_WINDOW,
        'sample_interval_s': SAMPLE_INTERVAL,
        'settling_tolerance_mps': SETTLING_TOLERANCE,
        'settling_hold_s': SETTLING_HOLD,
        'response_fraction': RESPONSE_FRACTION,
        'response_hold_s': RESPONSE_HOLD,
        'ros': summarize(args.directory / 'ros'),
        'native': summarize(args.directory / 'native'),
    }
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
