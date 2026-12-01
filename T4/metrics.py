"""Offline metrics: CSV columns t,x,y,z,qx,qy,qz,qw; no ROS dependency."""
import argparse
import json
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


MAX_POSE_GAP_S = .15
REST_TRANSLATION_M = .02
REST_ROTATION_DEG = 1.


def load(path):
    rows = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=2)
    if len(rows) < 2 or rows.shape[1] != 8 or not np.isfinite(rows).all():
        raise ValueError(f'{path}: insufficient or nonfinite poses')
    if np.any(np.diff(rows[:,0]) <= 0):
        raise ValueError(f'{path}: timestamps must be strictly increasing')
    if not np.allclose(np.linalg.norm(rows[:,4:], axis=1), 1., atol=.001):
        raise ValueError(f'{path}: invalid quaternions')
    return rows


def interpolate(rows, t):
    p = np.column_stack([np.interp(t, rows[:,0], rows[:,j]) for j in (1,2,3)])
    r = Slerp(rows[:,0], Rotation.from_quat(rows[:,4:]))(t)
    return p, r


def timeline(start, end, *streams):
    inside = [rows[(rows[:, 0] > start) & (rows[:, 0] < end), 0] for rows in streams]
    return np.unique(np.concatenate(([start, end], *inside)))


def covered(rows, times):
    stamps = rows[:, 0]
    # timeline() splits every bracket at the stream's sample times.
    right = np.searchsorted(stamps, times[:-1], side='right')
    bracket = np.clip(right, 1, len(stamps)-1)
    return (right > 0) & (right < len(stamps)) & (stamps[bracket]-stamps[bracket-1] <= MAX_POSE_GAP_S+1e-9)


def relative_errors(times, shared, truth, estimate):
    # Each run has continuous support in both streams. No segment straddles a gap.
    edges = np.flatnonzero(np.diff(np.r_[False, shared, False]))
    errors = []
    for first, last in edges.reshape(-1, 2):
        run = times[first:last+1]
        g, gr = interpolate(truth, run)
        p, r = interpolate(estimate, run)
        distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(g, axis=0), axis=1))]
        start = 0
        for end in range(1, len(run)):
            length = distance[end]-distance[start]
            if length >= 1.-1e-9:
                estimated_delta = r[start].inv().apply(p[end]-p[start])
                true_delta = gr[start].inv().apply(g[end]-g[start])
                errors.append(float(np.linalg.norm(estimated_delta-true_delta)/length))
                start = end
    return errors


def drift_metrics(truth, estimate, start):
    end = start+10.
    times = timeline(start, end, truth, estimate)
    gaps = np.diff(times)
    truth_covered = covered(truth, times)
    estimate_covered = covered(estimate, times)
    out = {
        'stationary_window_start_s': start,
        'stationary_window_end_s': end,
        'drift_truth_time_coverage': float(gaps[truth_covered].sum()/10.),
        'drift_odom_time_coverage': float(gaps[estimate_covered].sum()/10.),
        'drift_m': None,
        'drift_deg': None,
        'drift_pass': None,
        'drift_status': 'incomplete_coverage',
    }
    if not (truth_covered.all() and estimate_covered.all()):
        return out
    gp, gr = interpolate(truth, times)
    displacement = np.linalg.norm(gp-gp[0], axis=1)
    rotation = np.degrees((gr[0].inv()*gr).magnitude())
    out.update(actual_end_displacement_m=float(displacement[-1]),
               actual_end_rotation_deg=float(rotation[-1]),
               actual_max_displacement_m=float(displacement.max()),
               actual_max_rotation_deg=float(rotation.max()))
    if displacement.max() > REST_TRANSLATION_M or rotation.max() > REST_ROTATION_DEG:
        out['drift_status'] = 'ground_truth_moving'
        return out
    p, r = interpolate(estimate, np.array([start, end]))
    out['drift_m'] = float(np.linalg.norm(p[1]-p[0]))
    out['drift_deg'] = float(np.degrees((r[0].inv()*r[1]).magnitude()))
    out['drift_pass'] = out['drift_m'] <= .10 and out['drift_deg'] <= 5.
    out['drift_status'] = 'measured'
    return out


def evaluate(truth, estimate, stationary_start=None, *, active_start=None, active_end=None):
    if active_start is None and active_end is None:
        active_start, active_end = map(float, truth[[0, -1], 0])
    if active_start is None or active_end is None or not (
        np.isfinite([active_start, active_end]).all() and active_start < active_end
    ):
        raise ValueError('Provide finite, increasing active window bounds')
    times = timeline(active_start, active_end, truth, estimate)
    duration = active_end-active_start
    gaps = np.diff(times)
    truth_covered = covered(truth, times)
    shared = truth_covered & covered(estimate, times)
    ground_positions = np.column_stack([np.interp(times, truth[:, 0], truth[:, j]) for j in (1, 2, 3)])
    distance = np.linalg.norm(np.diff(ground_positions, axis=0), axis=1)
    active_distance = float(distance[truth_covered].sum())
    errors = relative_errors(times, shared, truth, estimate)
    complete = bool(shared.all() and errors)
    out = {
        'active_window_start_s': active_start,
        'active_window_end_s': active_end,
        'max_pose_gap_s': MAX_POSE_GAP_S,
        'truth_active_time_coverage': float(gaps[truth_covered].sum()/duration),
        'rpe_time_coverage': float(gaps[shared].sum()/duration),
        'rpe_distance_coverage': float(distance[shared].sum()/active_distance) if active_distance > 0 else None,
        'rpe_complete': complete,
        'segments': len(errors),
        'mean_rpe': float(np.mean(errors)) if complete else None,
        'segment_rpe': errors,
        'odom_mean_hz': float((len(estimate)-1)/(estimate[-1, 0]-estimate[0, 0])),
        'odom_max_gap_s': float(np.max(np.diff(estimate[:, 0]))),
    }
    if stationary_start is not None:
        if not np.isfinite(stationary_start):
            raise ValueError('Provide a finite stationary window start')
        out.update(drift_metrics(truth, estimate, stationary_start))
    return out


def evaluate_tf(estimate, transforms):
    stamps, tf_stamps = estimate[:, 0], transforms[:, 0]
    common, ei, ti = np.intersect1d(stamps, tf_stamps, return_indices=True)
    lo, hi = max(stamps[0], tf_stamps[0]), min(stamps[-1], tf_stamps[-1])
    overlap = np.count_nonzero((stamps >= lo) & (stamps <= hi))
    gaps = np.diff(tf_stamps)
    return {
        'tf_mean_hz': float((len(transforms)-1)/(tf_stamps[-1]-tf_stamps[0])),
        'tf_max_gap_s': float(np.max(gaps)),
        'tf_gaps_over_50ms': int(np.sum(gaps > .050001)),
        'matching_tf_samples': len(common),
        'expected_odom_samples': len(estimate),
        'matching_tf_fraction': len(common)/len(estimate),
        'matching_tf_fraction_in_overlap': len(common)/overlap if overlap else None,
        'tf_pose_matches': bool(len(common) and np.allclose(estimate[ei, 1:], transforms[ti, 1:], atol=1e-8)),
    }


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('truth'); parser.add_argument('estimate')
    parser.add_argument('--active-start', type=float)
    parser.add_argument('--active-end', type=float)
    parser.add_argument('--stationary-start',type=float)
    args = parser.parse_args()
    print(json.dumps(evaluate(load(args.truth), load(args.estimate), args.stationary_start,
                              active_start=args.active_start, active_end=args.active_end), indent=2))
