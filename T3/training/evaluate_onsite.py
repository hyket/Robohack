#!/usr/bin/env python3
"""Compare exported from-scratch Go1 policies in native MuJoCo using the T2 Safety Block."""

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import nullcontext
from functools import lru_cache, partial
import json
import math
import os
from pathlib import Path
import sys
from unittest.mock import patch

import mujoco
import numpy as np

T3 = Path(__file__).resolve().parents[1]
T2 = T3.parent / 'T2'
sys.path[:0] = [str(T3), str(T2), str(T3 / 'training')]

import controller as controller_module
from collision_guard import CollisionGuard
from controller import Controller, PolicyCommandStream
from demo import DISTANCE_M, MAX_TILT_RAD, NS_PER_S, WARMUP_S, euler_angles
from model_catalog import load_policy, sha256, tensor_sha256
from policy import WalkTheseWays
from safety_block import JOINT_NAMES, PUBLISH_PERIOD_NS, SERVO_MODE
from speed_report import SAMPLE_INTERVAL, VELOCITY_WINDOW
from stress_scenario import Disturbances
from t2_checks import ManualWorker, test_message_type as make_message

SCENE = T2 / 'model/scene.xml'
PAIRS = T2 / 't2_collision_pairs.csv'
MUJOCO_VERSION = '3.3.7'
DT = PUBLISH_PERIOD_NS / NS_PER_S
STOP_S = 1.0
ZERO = (0., 0., 0.)
SUMMARY_METRICS = (
    'peak_cross_track_m', 'vx_rmse_mps', 'yaw_rmse_radps', 'angle_error_deg', 'peak_translation_m',
    'radius_m', 'radius_error_fraction', 'radial_residual_max_m', 'peak_roll_deg', 'peak_pitch_deg',
    'joint_accel_rms_radps2',
)
COMMANDS = [(v, 0.) for v in (0.2, 0.4, 0.6)] + [
    (v, sign * w) for v, w in ((0., 0.3), (0., 0.6), (0.3, 0.1), (0.4, 0.12)) for sign in (-1, 1)
]
SCREEN_COMMANDS = [(0.4, 0.), (0., -0.6), (0., 0.6), (0.4, -0.12), (0.4, 0.12)]
PROTOCOL = {
    'command_path': 'Raw (vx, 0, yaw rate) at the deployment policy. Heading gain, boost, ramp and bias all zero.',
    'control': 'MuJoCo runs at 500 Hz and the policy runs at 50 Hz. T3 PolicyCommandStream and T2 validation '
               'run at 100 Hz with one tick of latency. MuJoCo uses the T2 XML passive damping and actuator torque '
               'limits. Moving commands use Kp 40/Kd 0.5. A zero command '
               'resets the deployment controller to the XML home position at Kp 40/Kd 2.',
    'phases': 'Each episode begins with a 1.5 s stand. The straight segment ends after 3 m in the initial '
              'heading or 2*(3/v)+2 s. Turn and arc commands run for pi/abs(w) s rounded up to 10 ms. '
              'Every motion is followed by 1 s of zero command. '
              'Turns are open loop. Arc covers a semicircle to return to the start line.',
    'tracking': 'Velocity tracking includes startup and uses 0.4 s windows every 0.05 s during motion. '
                'It projects ground-truth planar displacement onto the midpoint body heading and measures '
                'unwrapped yaw differences.',
    'stability': 'Ground truth sampled every 10 ms. Fall for height below 0.16 m or |roll| or |pitch| above '
                 '50 deg continuously for >=0.5 s, including initial/final stands. Roughness is RMS measured '
                 'joint acceleration over all joints (10 ms finite differences of joint speed).',
    'seeds': 'Same initial roll/pitch uniform +/-2 deg and foot friction uniform [0.65, 0.95] for each paired seed. '
             'Stress adds a signed lateral force of 20–35 N for 0.15 s at 1.0–2.0 s into motion, '
             'IID 1 deg Gaussian rotation-vector IMU noise per axis at moving policy inference ticks, and '
             'independently sampled LowCmd delay of 0–3 publication ticks with newest delivered command winning. '
             'Safety runs after transport. Stress verification requires measured noise at inference and delivery '
             'of delayed moving commands in addition to the measured push and contact friction.',
    'gates': 'Every episode must complete with zero falls, verified disturbances and a stable stop. '
             'Straight must reach 3 m and peak |y| <0.4 m (aspirational <0.2 m). Turn final signed angle error '
             '<10 deg and peak XY displacement <0.15 m. Arc fitted radius error <15% and correct semicircle.',
    'geometric_and_stop_tolerances': 'Arc completion requires the signed XY sweep and body yaw change each '
                                    'within 15 deg of the commanded half-turn, and '
                                    'maximum radial fit residual and final distance to the start line both <0.4 m. '
                                    'Stable stop is RMS planar speed '
                                    '<=0.05 m/s and yaw rate <=0.10 rad/s over the last 0.5 s (0.1 s differences), '
                                    'with height and tilt inside the standing limits throughout that interval. '
                                    'These operational tolerances are evaluator choices.',
    'diagnostics': 'Engineering passes require a task pass, zero safety rejections, and forward and yaw RMSE '
                   '<=0.10 in their respective SI units.',
    'selection': 'Rank eligible distinct tensors by mean of forward RMSE / 0.10 and yaw RMSE / 0.10 summed '
                 'over each episode. Break ties by safety rejections, worst arc fit residual and mean peak tilt. '
                 'Duration is excluded. Top two are champion and backup.',
}


def family(vx, yaw_rate):
    return 'straight' if yaw_rate == 0 else ('turn' if vx == 0 else 'arc')


def circle_metrics(xy):
    """Fit a circle to world XY; a straight/stationary path has no identifiable radius."""
    points = xy - xy.mean(axis=0)
    design = np.column_stack((2 * points, np.ones(len(points))))
    coeff, _, rank, _ = np.linalg.lstsq(design, np.sum(points**2, axis=1), rcond=None)
    if rank != 3:
        return None, None, None
    rays = points - coeff[:2]
    radii = np.linalg.norm(rays, axis=1)
    radius = math.sqrt(max(0., coeff[2] + coeff[:2] @ coeff[:2]))
    angle = np.unwrap(np.arctan2(rays[:, 1], rays[:, 0]))
    return radius, float(max(abs(radii - radius))), math.degrees(angle[-1] - angle[0])


def rms(x):
    return float(np.sqrt(np.mean(np.square(x))))


def score(samples, moving_end, vx, w, completed):
    # Samples at control ticks, columns: x, y, z, roll, pitch, yaw, dq[12].
    if not len(samples):
        return dict.fromkeys(SUMMARY_METRICS)
    a = np.asarray(samples)
    xy = a[:, :2] - a[0, :2]
    yaw = np.unwrap(a[:, 5])
    heading = np.array([math.cos(yaw[0]), math.sin(yaw[0])])
    forward, cross = xy @ heading, xy @ [-heading[1], heading[0]]
    m = moving_end + 1
    window = round(VELOCITY_WINDOW / DT)
    start = np.arange(0, m - window, round(SAMPLE_INTERVAL / DT))
    end = start + window
    angles = 0.5 * (yaw[start] + yaw[end])
    speed = ((xy[end] - xy[start]) * np.column_stack((np.cos(angles), np.sin(angles)))).sum(axis=1) / VELOCITY_WINDOW
    turn_rate = (yaw[end] - yaw[start]) / VELOCITY_WINDOW
    tilt = np.degrees(a[:, 3:5])
    row = {
        'peak_cross_track_m': float(max(abs(cross))), 'forward_at_stop_request_m': float(forward[moving_end]),
        'final_forward_m': float(forward[-1]), 'peak_translation_m': float(max(np.linalg.norm(xy, axis=1))),
        'final_translation_m': float(np.linalg.norm(xy[-1])), 'final_angle_deg': math.degrees(yaw[-1] - yaw[0]),
        'vx_rmse_mps': rms(speed - vx) if len(speed) else None,
        'yaw_rmse_radps': rms(turn_rate - w) if len(speed) else None,
        'mean_vx_mps': float(np.mean(speed)) if len(speed) else None,
        'mean_yaw_radps': float(np.mean(turn_rate)) if len(speed) else None,
        'peak_roll_deg': float(max(abs(tilt[:, 0]))), 'peak_pitch_deg': float(max(abs(tilt[:, 1]))),
        'rms_roll_deg': rms(tilt[:, 0]), 'rms_pitch_deg': rms(tilt[:, 1]),
        'joint_accel_rms_radps2': rms(np.diff(a[:, 6:], axis=0) / DT) if len(a) > 1 else None,
        'stop_speed_rms_mps': None, 'stop_yaw_rms_radps': None, 'stop_upright': None,
    }
    if completed:
        last = np.arange(len(a) - 51, len(a), 10)
        row['stop_speed_rms_mps'] = rms(np.linalg.norm(np.diff(xy[last], axis=0), axis=1) / 0.1)
        row['stop_yaw_rms_radps'] = rms(np.diff(yaw[last]) / 0.1)
        row['stop_upright'] = bool(min(a[-51:, 2]) >= 0.16 and np.max(np.abs(a[-51:, 3:5])) <= MAX_TILT_RAD)
    if w:
        row['angle_error_deg'] = abs(row['final_angle_deg'] - math.copysign(180, w))
    if w and vx:
        radius, residual, sweep = circle_metrics(xy[:m])
        target = vx / abs(w)
        row.update(target_radius_m=target, radius_m=radius, radial_residual_max_m=residual, sweep_deg=sweep,
                   radius_error_fraction=abs(radius / target - 1) if radius is not None else None)
    return row


def passes(row):
    if (row['fall'] or not row['completed'] or not row['disturbances']['verified']
            or row['vx_rmse_mps'] is None or row['yaw_rmse_radps'] is None):
        return False
    if not row['stop_upright'] or row['stop_speed_rms_mps'] > 0.05 or row['stop_yaw_rms_radps'] > 0.10:
        return False
    if row['family'] == 'straight':
        return row['forward_at_stop_request_m'] >= DISTANCE_M and row['peak_cross_track_m'] < 0.4
    if row['family'] == 'turn':
        return row['angle_error_deg'] < 10 and row['peak_translation_m'] < 0.15
    return (row['radius_error_fraction'] is not None and row['radius_error_fraction'] < 0.15
            and abs(row['sweep_deg'] - math.copysign(180, row['w'])) < 15
            and row['angle_error_deg'] < 15
            and row['radial_residual_max_m'] < 0.4
            and abs(row['final_forward_m']) < 0.4)


@lru_cache(maxsize=1)
def rig():
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    guard = CollisionGuard(SCENE, PAIRS, JOINT_NAMES)
    model.actuator_gainprm[:, 0] = 0
    model.actuator_biasprm[:] = 0
    q_indices = [model.joint(f'{joint}_joint').qposadr[0] for joint in JOINT_NAMES]
    dq_indices = [model.joint(f'{joint}_joint').dofadr[0] for joint in JOINT_NAMES]
    limits = model.actuator_forcerange[[model.actuator(joint).id for joint in JOINT_NAMES]].copy()
    if not math.isclose(model.opt.timestep, 0.002):
        raise ValueError('expected T2 2 ms simulation step')
    return model, guard, q_indices, dq_indices, limits


def noisy_imu(quat, rng):
    noise = rng.normal(0., math.radians(1), 3)
    rotation = np.empty(4)
    mujoco.mju_axisAngle2Quat(rotation, noise / max(1e-12, np.linalg.norm(noise)), np.linalg.norm(noise))
    result = np.empty(4)
    mujoco.mju_mulQuat(result, quat, rotation)
    return result, float(np.dot(noise, noise))


@lru_cache(maxsize=1)
def load_candidate(weights):
    return WalkTheseWays(weights)


def run(job):
    path, vx, w, stress, seed = job
    rng, noise_rng, delay_rng = map(np.random.default_rng, np.random.SeedSequence(seed).spawn(3))
    scenario = dict(id='onsite', sliding_friction=rng.uniform(0.65, 0.95),
                    roll_deg=rng.uniform(-2, 2), pitch_deg=rng.uniform(-2, 2))
    if stress:
        scenario.update(push_force_n=rng.choice((-1, 1)) * rng.uniform(20, 35),
                        push_at_scored_s=rng.uniform(1, 2), push_duration_s=0.15)
    model, guard, q_ix, dq_ix, limits = rig()
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key('home').id)
    substeps = round(DT / model.opt.timestep)
    tick_ns = PUBLISH_PERIOD_NS // substeps
    d = Disturbances(scenario, model, data, ('FR', 'FL', 'RR', 'RL'), tick_ns)
    worker = ManualWorker()
    stream = PolicyCommandStream(make_message, guard, worker)
    # Construct the unchanged deployment controller with only the explicitly supplied export.
    options = dict(T3_FORWARD_BOOST_MPS='0', T3_LATERAL_BIAS_MPS='0', T3_HEADING_GAIN='0', T3_START_RAMP_S='0')
    with patch.dict(os.environ, options), patch.object(controller_module, 'WalkTheseWays', partial(load_candidate, path)):
        controller = Controller(stream.last_angles)
    warm = round(WARMUP_S / DT)
    horizon = math.ceil((math.pi / abs(w) if w else 2 * DISTANCE_M / vx + 2.) / DT)
    stop = None
    samples = []
    sample = None
    late = []
    last_arrived = -1
    delays = [0, 0, 0, 0]
    delivered_delays = [0, 0, 0, 0]
    delayed_motion_commands = 0
    noisy_observations = 0
    noise_squared = 0.
    rejected = 0
    first_rejection = None
    torque_samples = 0
    torque_clipped = 0
    peak_requested_torque = 0.
    bad_ticks = np.zeros(3, dtype=int)
    fall = None
    error = None
    completed = False
    for tick in range(warm + horizon + round(STOP_S / DT) + 1):
        now_ns = tick * PUBLISH_PERIOD_NS
        q, dq = data.qpos[q_ix], data.qvel[dq_ix]
        if not (np.isfinite(data.qpos).all() and np.isfinite(data.qvel).all()
                and math.isclose(data.time, tick * DT, abs_tol=1e-8)):
            error = f'MuJoCo produced a nonfinite state or reset the physics clock at tick {tick}'
            break
        roll, pitch, yaw = euler_angles(*data.qpos[3:7])
        sample = [*data.qpos[:3], roll, pitch, yaw, *dq]
        if tick >= warm:
            samples.append(sample)
        bad_ticks = np.where([data.qpos[2] < 0.16, abs(roll) > MAX_TILT_RAD, abs(pitch) > MAX_TILT_RAD],
                             bad_ticks + 1, 0)
        if max(bad_ticks) > round(0.5 / DT):
            fall = ('height', 'roll', 'pitch')[int(np.argmax(bad_ticks))]
            break
        if samples and stop is None:
            start = samples[0]
            progress = ((sample[0] - start[0]) * math.cos(start[5]) + (sample[1] - start[1]) * math.sin(start[5]))
            if tick - warm == horizon or (not w and progress >= DISTANCE_M):
                stop = tick
        if stop is not None and tick - stop >= round(STOP_S / DT):
            completed = True
            break
        command = (vx, 0., w) if samples and stop is None else ZERO
        quat = data.qpos[3:7]
        next_inference = controller.next_inference_ns
        if stress and command != ZERO and (next_inference is None or now_ns >= next_inference):
            quat, squared = noisy_imu(quat, noise_rng)
            noise_squared += squared
            noisy_observations += 1
        try:
            angles, kp, kd = controller.command(now_ns, (quat, q, dq), command)
        except ValueError as exc:
            error = f'Policy inference failed at tick {tick}: {exc}'
            break
        proposal = make_message()
        for motor, angle in zip(proposal.motor_cmd, angles):
            motor.mode, motor.q, motor.kp, motor.kd = SERVO_MODE, float(np.float32(angle)), kp, kd
        delay = int(delay_rng.integers(0, 4)) if stress else 0
        delays[delay] += 1
        late.append((tick + delay, tick, proposal))
        arrived = [(sent, msg) for due, sent, msg in late if due == tick and sent > last_arrived]
        late = [item for item in late if item[0] > tick]
        if arrived:
            last_arrived, msg = max(arrived, key=lambda item: item[0])
            delivered_delay = tick - last_arrived
            delivered_delays[delivered_delay] += 1
            if delivered_delay and warm <= last_arrived and (stop is None or last_arrived < stop):
                delayed_motion_commands += 1
            stream.receive(msg, now_ns)
        accepted = []
        rejection = stream.publish_tick(now_ns, accepted.append)
        if worker.jobs:
            worker.finish()
        if rejection:
            rejected += 1
            first_rejection = first_rejection or rejection
        motors = accepted[0].motor_cmd[:12]
        # All published commands are servo mode by the T2 contract. Respect XML effort limits
        # and passive damping; apply accepted LowCmd fields with their wire float32 precision.
        target, dq_target, p_gain, d_gain, tau = np.array(
            [[getattr(m, field) for m in motors] for field in ('q', 'dq', 'kp', 'kd', 'tau')], dtype=np.float32)
        for sub in range(substeps):
            effort = tau + p_gain * (target - data.qpos[q_ix]) + d_gain * (dq_target - data.qvel[dq_ix])
            applied = np.clip(effort, limits[:, 0], limits[:, 1])
            data.qfrc_applied[dq_ix] = applied
            if command != ZERO:
                torque_samples += effort.size
                torque_clipped += np.count_nonzero(effort != applied)
                peak_requested_torque = max(peak_requested_torque, float(np.max(np.abs(effort))))
            d.apply_push(now_ns + sub * tick_ns)
            mujoco.mj_step(model, data)
            d.record_contacts(data.contact)
    # Preserve the fall and seed even when a failure occurs during the initial stand.
    moving_end = stop - warm if stop is not None else max(0, len(samples) - 1)
    row = score(samples or ([sample] if sample is not None else []), moving_end, vx, w, completed)
    disturbances = d.report()
    noise_rms = math.degrees(math.sqrt(noise_squared / max(1, 3 * noisy_observations)))
    if stress:
        disturbances.update(imu_noise={'observations': noisy_observations, 'rms_per_axis_deg': noise_rms,
                                       'verified': noisy_observations > 0 and noise_rms > 0},
                            command_delay={'delivered_motion_commands': delayed_motion_commands,
                                           'verified': delayed_motion_commands > 0})
        disturbances['verified'] &= disturbances['imu_noise']['verified'] and disturbances['command_delay']['verified']
    row.update(family=family(vx, w), vx=vx, w=w, condition='stress' if stress else 'nominal', seed=seed,
               completed=completed, fall=fall, error=error, safety_rejections=rejected, first_rejection=first_rejection,
               disturbances=disturbances, requested_disturbances=scenario, lowcmd_delay_tick_histogram=delays,
               delivered_lowcmd_delay_tick_histogram=delivered_delays,
               imu_noise_rms_per_axis_deg=noise_rms, motion_duration_s=moving_end * DT,
               peak_requested_torque_nm=peak_requested_torque if torque_samples else None,
               torque_clipped_fraction=torque_clipped / torque_samples if torque_samples else None)
    row['passed'] = passes(row)
    row['engineering_passed'] = (row['passed'] and not rejected and row['vx_rmse_mps'] <= 0.10
                                 and row['yaw_rmse_radps'] <= 0.10)
    row['corridor_passed'] = (row['family'] == 'straight' and not fall and error is None
                              and row['peak_cross_track_m'] < 0.4
                              and row['forward_at_stop_request_m'] >= DISTANCE_M)
    return row


def summarize(rows, commands, conditions, screen):
    groups = []
    for vx, w in commands:
        for condition in conditions:
            selected = [r for r in rows if (r['vx'], r['w'], r['condition']) == (vx, w, condition)]
            summary = dict(vx=vx, w=w, family=family(vx, w), condition=condition, episodes=len(selected),
                           passed=sum(r['passed'] for r in selected), falls=sum(bool(r['fall']) for r in selected),
                           errors=sum(bool(r.get('error')) for r in selected),
                           safety_rejections=sum(r['safety_rejections'] for r in selected),
                           engineering_passed=sum(r['engineering_passed'] for r in selected))
            if not w:
                summary['corridor_pass_fraction'] = sum(r['corridor_passed'] for r in selected) / len(selected)
            for metric in SUMMARY_METRICS:
                values = [r[metric] for r in selected if r.get(metric) is not None]
                summary[metric] = (dict(median=float(np.median(values)), max=float(max(values)), n=len(values))
                                   if values else None)
            groups.append(summary)
    residuals = [r['radial_residual_max_m'] for r in rows if r.get('radial_residual_max_m') is not None]
    tracking = [(r['vx_rmse_mps'] + r['yaw_rmse_radps']) / 0.10 for r in rows if r['vx_rmse_mps'] is not None]
    tilt = [max(r['peak_roll_deg'], r['peak_pitch_deg']) for r in rows if r['peak_roll_deg'] is not None]
    return dict(ready=None if screen else all(r['passed'] for r in rows),
                passed=sum(r['passed'] for r in rows), episodes=len(rows), groups=groups,
                safety_rejections=sum(r['safety_rejections'] for r in rows),
                worst_radial_residual_m=max(residuals, default=None),
                tracking_score=float(np.mean(tracking)) if len(tracking) == len(rows) else None,
                mean_peak_tilt_deg=float(np.mean(tilt)) if tilt else None)


def markdown(report):
    if report['mode'] == 'screening':
        lines = ['# Onsite gait screening', '', 'Nominal checkpoint screening with five command configurations. '
                 'Champion and backup selection require the full evaluation.', '']
        protocol = {key: value for key, value in PROTOCOL.items() if key != 'selection'}
    else:
        champion = (f"`{report['champion']}` qualified as champion." if report['champion']
                    else "No export qualified as champion.")
        backup = f"`{report['backup']}` qualified as backup." if report['backup'] else "No export qualified as backup."
        lines = ['# Onsite gait evaluation', '', f'{champion} {backup}', '']
        protocol = PROTOCOL
    lines.extend(f'- {text}' for text in protocol.values())
    lines.extend(['', 'Each metric cell shows median / maximum across measured episodes. '
                  'Missing values and early failures are recorded in the per-episode JSON.', ''])
    for name, result in report['candidates'].items():
        lines.extend([f'## {name}', '', f"Passed {result['passed']}/{result['episodes']}. "
                      f"File SHA-256 `{result['sha256']}`.", '',
                      '| Mode | v | ω | Condition | Pass | Engineering pass | Falls | Errors | Rejects | Corridor pass | Peak drift, m | '
                      'v RMSE, m/s | ω RMSE, rad/s | Final yaw error, ° | Peak XY, m | R, m | R error, % | '
                      'Peak radial residual, m | Peak roll, ° | Peak pitch, ° | Joint accel RMS, rad/s² |',
                      '|---|---:|---:|---|' + '---:|' * (6 + len(SUMMARY_METRICS))])
        for g in result['groups']:
            corridor = f"{100*g['corridor_pass_fraction']:.0f}%" if 'corridor_pass_fraction' in g else '—'
            values = [g['family'], g['vx'], g['w'], g['condition'], f"{g['passed']}/{g['episodes']}",
                      g['engineering_passed'], g['falls'], g['errors'], g['safety_rejections'], corridor]
            for metric in SUMMARY_METRICS:
                item = g[metric]
                scale = 100 if metric == 'radius_error_fraction' else 1
                values.append('—' if item is None else f"{scale*item['median']:.3f} / {scale*item['max']:.3f}")
            lines.append('| ' + ' | '.join(map(str, values)) + ' |')
        lines.append('')
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--weights', type=Path, nargs='+', required=True, help='explicit from-scratch NPZ exports')
    parser.add_argument('--output', type=Path, required=True, help='new or empty report directory')
    parser.add_argument('--screen', action='store_true', help='nominal subset for checkpoint screening, without champion selection')
    parser.add_argument('--episodes', type=int, help='paired seeds per case (minimum and default: 10, or 1 for --screen)')
    parser.add_argument('--workers', type=int, default=1)
    parser.add_argument('--seed', type=int, default=42000)
    args = parser.parse_args()
    minimum = 1 if args.screen else 10
    episodes = minimum if args.episodes is None else args.episodes
    if episodes < minimum or args.workers < 1 or args.seed < 0:
        parser.error(f'require --episodes >={minimum}, --workers >=1 and --seed >=0')
    commands = SCREEN_COMMANDS if args.screen else COMMANDS
    conditions = ('nominal',) if args.screen else ('nominal', 'stress')
    total = len(commands) * len(conditions) * episodes
    if mujoco.__version__ != MUJOCO_VERSION:
        parser.error(f'expected MuJoCo {MUJOCO_VERSION}, found {mujoco.__version__}')
    paths = [p.resolve(strict=True) for p in args.weights]
    if len(set(p.stem for p in paths)) != len(paths):
        parser.error('each candidate needs a distinct filename stem')
    info = {p.stem: dict(path=str(p), sha256=sha256(p), tensor_sha256=tensor_sha256(load_policy(p))) for p in paths}
    if len(set(c['tensor_sha256'] for c in info.values())) != len(paths):
        parser.error('identical tensors cannot be separate candidates')
    inputs = (SCENE, SCENE.with_name('go1.xml'), *sorted((SCENE.parent / 'assets').glob('*.stl')), PAIRS,
              T2 / 'safety_block.py', T2 / 'collision_guard.py', T2 / 't2_checks.py', T3 / 'policy.py',
              T3 / 'controller.py', T3 / 'demo.py', T3 / 'speed_report.py', T3 / 'straight_metrics.py',
              T3 / 'stress_scenario.py',
              Path(__file__).resolve().with_name('model_catalog.py'), Path(__file__).resolve())
    evidence = {str(p.relative_to(T3.parent)): sha256(p) for p in inputs}
    args.output.mkdir(parents=True, exist_ok=True)
    if any(args.output.iterdir()):
        parser.error('output directory must be empty')
    pool = ProcessPoolExecutor(args.workers) if args.workers > 1 else nullcontext()
    with pool as executor, (args.output / 'episodes.jsonl').open('x') as log:
        for p in paths:
            jobs = ((p, vx, w, condition == 'stress', args.seed + i)
                    for vx, w in commands for condition in conditions for i in range(episodes))
            iterator = executor.map(run, jobs) if executor else map(run, jobs)
            rows = []
            for row in iterator:
                rows.append(row)
                log.write(json.dumps({'candidate': p.stem, **row}, allow_nan=False) + '\n')
                log.flush()
                if len(rows) % episodes == 0:
                    print(f"{p.stem}: {len(rows)}/{total}", flush=True)
            info[p.stem].update(summarize(rows, commands, conditions, args.screen))
    ranked = sorted((n for n in info if info[n]['ready']),
                    key=lambda n: (info[n]['tracking_score'], info[n]['safety_rejections'],
                                   info[n]['worst_radial_residual_m'], info[n]['mean_peak_tilt_deg'], n))
    report = dict(mode='screening' if args.screen else 'full', protocol=PROTOCOL, mujoco=mujoco.__version__,
                  numpy=np.__version__, python=sys.version.split()[0],
                  first_seed=args.seed, episodes_per_config=episodes, commands=commands, conditions=conditions,
                  seed_pairing='first_seed + episode index, shared across commands, conditions and candidates',
                  evidence_files=evidence,
                  episode_log='episodes.jsonl', candidates=info, eligible_ranking=ranked,
                  champion=next(iter(ranked), None), backup=ranked[1] if len(ranked) > 1 else None)
    (args.output / 'report.json').write_text(json.dumps(report, indent=2, allow_nan=False) + '\n')
    (args.output / 'report.md').write_text(markdown(report))
    status = 'screening complete' if args.screen else f'eligible {len(ranked)}/{len(paths)}'
    print(f"{args.output / 'report.md'} ({status})", flush=True)


if __name__ == '__main__':
    main()
