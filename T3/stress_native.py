#!/usr/bin/env python3
"""Run deterministic local T3 stress or speed tests with the pinned MuJoCo model.

This uses the public simulator's physics and motor law, the participant's
controller and Safety Block, and demo.Episode scoring. Physics and state run
at 500 Hz and command publication defaults to 100 Hz on the same timebase.
The Safety Block receives each proposal before its tick. Validation completes
before the next tick, when the accepted command can first reach the motors.
The optional scenario field control_intervals_ms repeats a nonempty sequence
of 10, 12, or 14 ms publication intervals to approximate transport cadence.
The optional scenario field start_hold_s advances the public simulator's stand
controller before the episode starts, rounded to the nearest physics step.
The first frame, control schedule, and scoring warmup use episode-relative time.

Tuning surface (--tuning): stock (default) pins the validated controller's
manual shaping off — T3_FORWARD_BOOST_MPS/T3_START_RAMP_S/T3_LATERAL_BIAS_MPS=0,
the designed stress protocol "stock weights + gain"; validated keeps the
defaults baked into controller.py (boost 0.24 m/s, ramp 0.65 s, bias +0.06 m/s)
to measure the validated configuration. In both modes the heading gain comes
only from --gain (default 2.4).
"""

import argparse
import json
import math
import os
import re
import sys
from functools import partial
from itertools import cycle
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np
from demo import MAX_DURATION_S, SIMULATOR_REVISION, WARMUP_S, Episode, euler_angles, simulator_directory


MUJOCO_VERSION = '3.3.7'
HERE = Path(__file__).resolve().parent
SIMULATOR = simulator_directory()
SCENE = SIMULATOR / 'models/mujoco/unitree_go1/scene.xml'
SAFETY = HERE.parent / 'T2/t2_checked'
sys.path[:0] = [str(SAFETY), str(SIMULATOR / 'go1_ws/src/go1_unitree_bridge')]

import controller as controller_module
from collision_guard import CollisionGuard
from controller import Controller, PolicyCommandStream
from go1_unitree_bridge import core
from policy import WalkTheseWays
from safety_block import JOINT_NAMES, NUMERIC_FIELDS, PUBLISH_PERIOD_NS, SERVO_MODE
from t2_checks import ManualWorker
from t2_checks import test_message_type as make_message


NS_PER_S = 1_000_000_000
VELOCITY = (0.6, 0.0, 0.0)
FIXED_SPEEDS = (0.2, 0.4, 0.6)
SIM_MOTOR_DAMPING = 2.0
SCENARIO_NUMBERS = ('sliding_friction', 'roll_deg', 'pitch_deg', 'push_force_n',
                    'push_at_scored_s', 'push_duration_s')


def start_hold_duration(scenario):
    duration = scenario.get('start_hold_s')
    if duration is None:
        return 0.0
    if type(duration) not in (int, float) or not math.isfinite(duration) or duration < 0:
        raise ValueError(f'{scenario["id"]}: start_hold_s must be finite and nonnegative')
    return duration


def control_intervals(scenario):
    intervals = scenario.get('control_intervals_ms')
    if intervals is None:
        return ()
    if not isinstance(intervals, (list, tuple)) or not intervals or any(
        type(value) is not int or value not in (10, 12, 14) for value in intervals
    ):
        raise ValueError(f'{scenario["id"]}: control_intervals_ms must be a nonempty sequence of 10, 12, or 14')
    return intervals


def load_scenarios(path):
    scenarios = json.loads(path.read_text())
    if not isinstance(scenarios, list) or not scenarios:
        raise ValueError('manifest must contain a nonempty JSON list')
    ids = set()
    for row in scenarios:
        if not isinstance(row, dict):
            raise ValueError('each scenario must be a JSON object')
        name = row.get('id')
        if not isinstance(name, str) or not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_-]*', name) or name in ids:
            raise ValueError(f'invalid or duplicate scenario id: {name!r}')
        if not isinstance(row.get('family'), str) or not row['family']:
            raise ValueError(f'{name}: family must be a nonempty string')
        ids.add(name)
        for field in SCENARIO_NUMBERS:
            value = row.get(field)
            if value is not None and (type(value) not in (int, float) or not math.isfinite(value)):
                raise ValueError(f'{name}: {field} must be finite')
        start_hold_duration(row)
        control_intervals(row)
        friction = row.get('sliding_friction')
        if friction is not None and friction <= 0:
            raise ValueError(f'{name}: sliding_friction must be positive')
        if row.get('push_force_n'):
            start, duration = row.get('push_at_scored_s'), row.get('push_duration_s')
            if start is None or not 0 <= start < MAX_DURATION_S or duration is None or duration <= 0:
                raise ValueError(f'{name}: signed push needs a nonnegative scoring time and positive duration')
    return scenarios


def wire_command(message):
    """Match ROS LowCmd float32 fields before decoding at the simulator."""
    command = core.read_low_cmd(message)
    for field in NUMERIC_FIELDS:
        command[field] = command[field].astype(np.float32)
    return command


def run_scenario(scenario, weights, gain, *, command_changes=None, profile_duration=None, tuning='stock'):
    if tuning not in ('stock', 'validated'):
        raise ValueError('tuning must be stock or validated')
    # stock = the designed stress protocol: manual shaping pinned off, gain only.
    # validated = keep the controller.py defaults (no T3_* shaping overrides).
    controller_tuning = (
        {'T3_FORWARD_BOOST_MPS': '0', 'T3_START_RAMP_S': '0', 'T3_LATERAL_BIAS_MPS': '0'}
        if tuning == 'stock' else {}
    )
    start_hold_s = start_hold_duration(scenario)
    control_intervals_ms = control_intervals(scenario)
    control_intervals_ns = tuple(value * 1_000_000 for value in control_intervals_ms) or (PUBLISH_PERIOD_NS,)
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key('home').id)

    roll_deg = scenario.get('roll_deg') or 0.0
    pitch_deg = scenario.get('pitch_deg') or 0.0
    roll, pitch = (math.radians(angle) / 2.0 for angle in (roll_deg, pitch_deg))
    cr, cp = math.cos(roll), math.cos(pitch)
    sr, sp = math.sin(roll), math.sin(pitch)
    data.qpos[3:7] = (cp * cr, cp * sr, sp * cr, -sp * sr)

    floor = model.geom('floor').id
    feet = [model.geom(leg).id for leg in core.LEG_ORDER]
    friction = scenario.get('sliding_friction')
    expected_friction = float(model.geom_friction[feet[0], 0]) if friction is None else friction
    if friction is not None:
        # Foot geoms have higher priority than the floor, so their sliding
        # coefficients control these contacts. Retain spin and roll friction.
        model.geom_friction[feet, 0] = friction

    mujoco.mj_forward(model, data)
    initial_roll, initial_pitch, initial_yaw = map(math.degrees, euler_angles(*data.qpos[3:7]))
    for field, actual, requested in (('roll', initial_roll, roll_deg), ('pitch', initial_pitch, pitch_deg)):
        if not math.isclose(actual, requested, abs_tol=1e-9):
            raise ValueError(f'{scenario["id"]}: initial {field} is {actual:g}°, requested {requested:g}°')

    # Match the public simulator's direct joint torques and disable the XML PD drives.
    model.actuator_gainprm[:, 0] = 0.0
    model.actuator_biasprm[:] = 0.0
    data.ctrl[:] = 0.0
    q_addresses = [model.joint(name).qposadr[0] for name in core.JOINT_NAMES]
    dq_addresses = [model.joint(name).dofadr[0] for name in core.JOINT_NAMES]
    trunk = model.body('trunk').id
    tick_ns = round(model.opt.timestep * NS_PER_S)
    if any(interval % tick_ns for interval in control_intervals_ns):
        raise ValueError('the pinned physics step does not divide a command interval')

    # The public MuJoCo node applies this servo hold before its first LowCmd.
    # Safety starts with the XML home target, which is a different posture.
    stand_mode = np.full(len(core.JOINT_NAMES), core.MODE_SERVO)
    stand_zero = np.zeros(len(core.JOINT_NAMES))
    initial_hold = dict(mode=stand_mode, q=core.STAND_Q, dq=stand_zero, tau=stand_zero, kp=40.0, kd=2.0)
    start_hold_steps = round(start_hold_s / model.opt.timestep)
    start_hold_ns = start_hold_steps * tick_ns
    for _ in range(start_hold_steps):
        data.qfrc_applied[dq_addresses] = core.motor_torque(
            stand_mode, core.STAND_Q, stand_zero, stand_zero, initial_hold['kp'], initial_hold['kd'],
            data.qpos[q_addresses], data.qvel[dq_addresses],
        )
        mujoco.mj_step(model, data)

    guard = CollisionGuard(SAFETY / 'model/scene.xml', SAFETY / 't2_collision_pairs.csv', JOINT_NAMES)
    worker = ManualWorker()
    stream = PolicyCommandStream(make_message, guard, worker)
    with (
        # stock pins the whole tuning surface: stock controller behaviour plus
        # the requested IMU gain, independently of the validated code defaults.
        # validated leaves controller.py defaults untouched; gain always comes
        # from the harness argument.
        patch.dict(os.environ, {
            'T3_HEADING_GAIN': str(gain),
            **controller_tuning,
        }),
        patch.object(controller_module, 'WalkTheseWays', partial(WalkTheseWays, weights)),
    ):
        controller = Controller(stream.last_angles)

    applied = initial_hold
    speed = command_changes[0][1] if command_changes else VELOCITY[0]
    if profile_duration is None:
        episode = Episode(speed, MAX_DURATION_S)
    else:
        episode = Episode(None, profile_duration, stop_on_distance=False)
    velocity = (speed, 0.0, 0.0)
    schedule = [
        (round(stamp * NS_PER_S), new_speed)
        for stamp, new_speed in (command_changes or ())[1:]
    ]
    next_change = iter(schedule)
    change = next(next_change, None)
    recorded_changes = [[0.0, speed]]
    push_force = scenario.get('push_force_n') or 0.0
    push_start = round((WARMUP_S + (scenario.get('push_at_scored_s') or 0.0)) * NS_PER_S)
    push_end = push_start + round((scenario.get('push_duration_s') or 0.0) * NS_PER_S)
    push_ticks_expected = (push_end + tick_ns - 1) // tick_ns - (push_start + tick_ns - 1) // tick_ns
    push_ticks = 0
    push_first_ns = push_last_ns = None
    push_impulse = 0.0
    contact_count = 0
    contact_min, contact_max = math.inf, -math.inf
    reject_count = 0
    first_rejection = None
    rejection_events = []
    pelvis_force = data.xfrc_applied[trunk]

    now_ns = 0
    publish_intervals = cycle(control_intervals_ns)
    next_publish_ns = next(publish_intervals)
    while episode.result is None:
        stamp = now_ns / NS_PER_S
        q = data.qpos[q_addresses]
        dq = data.qvel[dq_addresses]
        episode.record(stamp, data.qpos[:7].tolist(), q.tolist())
        if episode.result is not None:
            break

        if now_ns == next_publish_ns:
            next_publish_ns += next(publish_intervals)
            if change is not None and now_ns >= change[0]:
                velocity = (change[1], 0.0, 0.0)
                recorded_changes.append([stamp, velocity[0]])
                change = next(next_change, None)
            observation = tuple(np.asarray(values, dtype=np.float32) for values in (data.qpos[3:7], q, dq))
            angles, kp, kd = controller.command(now_ns, observation, velocity)
            proposal = make_message()
            for motor, angle in zip(proposal.motor_cmd, angles):
                motor.mode = SERVO_MODE
                motor.q = float(np.float32(angle))
                motor.kp = float(np.float32(kp))
                motor.kd = float(np.float32(kd))
            episode.commands['/lowcmd_bare'].append(stamp)
            stream.receive(proposal, now_ns)
            output = []
            rejection = stream.publish_tick(now_ns, output.append)
            applied = wire_command(output[0])
            episode.commands['/lowcmd'].append(stamp)
            if rejection:
                reject_count += 1
                first_rejection = first_rejection or rejection
                if command_changes is not None:
                    rejection_events.append([stamp, rejection])
            worker.finish()

        c = applied
        data.qfrc_applied[dq_addresses] = core.motor_torque(
            c['mode'], c['q'], c['dq'], c['tau'], c['kp'], c['kd'], q, dq,
            damping=1.0 if applied is initial_hold else SIM_MOTOR_DAMPING,
        )
        pelvis_force[1] = push_force if push_start <= now_ns < push_end else 0.0
        if pelvis_force[1]:
            if push_first_ns is None:
                push_first_ns = now_ns
            push_last_ns = now_ns + tick_ns
            push_ticks += 1
            push_impulse += float(pelvis_force[1]) * tick_ns / NS_PER_S

        mujoco.mj_step(model, data)
        for contact in data.contact:
            if contact.efc_address < 0 or contact.dim < 3:
                continue
            geom1, geom2 = contact.geom
            if (geom1 == floor and geom2 in feet) or (geom2 == floor and geom1 in feet):
                contact_count += 1
                first, second = map(float, contact.friction[:2])
                contact_min = min(contact_min, first, second)
                contact_max = max(contact_max, first, second)
        now_ns += tick_ns
        if not math.isclose(data.time, (start_hold_ns + now_ns) / NS_PER_S, abs_tol=1e-9):
            raise RuntimeError(f'{scenario["id"]}: native physics time diverged from control time')

    friction_verified = bool(contact_count) and all(
        math.isclose(value, expected_friction, abs_tol=1e-12) for value in (contact_min, contact_max)
    )
    push_verified = (
        push_ticks_expected > 0 and push_ticks == push_ticks_expected and
        math.isclose(push_impulse, push_force * push_ticks_expected * tick_ns / NS_PER_S, abs_tol=1e-9)
        if push_force else push_ticks == 0
    )
    trace = {
        'scenario': scenario,
        'result': episode.result,
        'frames': episode.frames,
        'disturbances': {
            'verified': friction_verified and push_verified,
            'initial_attitude': {
                'roll_deg': initial_roll, 'pitch_deg': initial_pitch, 'yaw_deg': initial_yaw,
                'verified': True,
            },
            'friction': {
                'expected': expected_friction,
                'effective_min': contact_min if contact_count else None,
                'effective_max': contact_max if contact_count else None,
                'foot_ground_contacts': contact_count,
                'verified': friction_verified,
            },
            'push': {
                'target_body': 'trunk', 'world_axis': 'y',
                'first_scored_s': None if push_first_ns is None else push_first_ns / NS_PER_S - WARMUP_S,
                'end_scored_s': None if push_last_ns is None else push_last_ns / NS_PER_S - WARMUP_S,
                'applied_steps': push_ticks,
                'expected_steps': push_ticks_expected if push_force else 0,
                'impulse_n_s': push_impulse,
                'verified': push_verified,
            },
        },
        'native': {
            'simulator_revision': SIMULATOR_REVISION,
            'mujoco_version': mujoco.__version__,
            'checkpoint': weights.name,
            'heading_gain': gain,
            'tuning': tuning,
            'physics_step_s': tick_ns / NS_PER_S,
            'safety_validation_latency_s': (
                control_intervals_ns[0] / NS_PER_S if len(set(control_intervals_ns)) == 1 else None
            ),
            'safety_rejections': reject_count,
            'first_safety_rejection': first_rejection,
        },
    }
    if start_hold_steps:
        trace['native']['start_hold_s'] = start_hold_ns / NS_PER_S
    if control_intervals_ms:
        trace['native']['lowcmd_times_s'] = episode.commands['/lowcmd']
    if command_changes is not None:
        trace['command_changes'] = recorded_changes
        trace['native']['safety_rejection_events'] = rejection_events
    return trace


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--manifest', type=Path)
    mode.add_argument('--speed-test', choices=('fixed', 'profile'))
    parser.add_argument('--weights', type=Path, required=True)
    parser.add_argument('--gain', type=float, default=2.4)
    parser.add_argument('--tuning', choices=('stock', 'validated'), default='stock',
                        help='stock (default): pin manual shaping off (boost/ramp/bias=0), gain only; '
                             'validated: keep the controller.py defaults (0.24/0.65/+0.06)')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if mujoco.__version__ != MUJOCO_VERSION:
        parser.error(f'expected the public simulator’s MuJoCo {MUJOCO_VERSION}')
    if not SCENE.is_file():
        parser.error(f'missing pinned simulator scene: {SCENE}')
    if args.speed_test == 'fixed':
        runs = [
            ({'id': f'fixed-{round(speed * 10):02d}', 'family': 'speed'}, ((0.0, speed),), None)
            for speed in FIXED_SPEEDS
        ]
    elif args.speed_test == 'profile':
        from demo import SPEED_PROFILE, SPEED_PROFILE_DURATION_S

        runs = [({'id': 'profile', 'family': 'speed'}, SPEED_PROFILE, SPEED_PROFILE_DURATION_S)]
    else:
        runs = [(scenario, None, None) for scenario in load_scenarios(args.manifest)]
    paths = [args.output / f'{scenario["id"]}.json' for scenario, _, _ in runs]
    if any(path.exists() for path in paths):
        raise FileExistsError('scenario trace already exists in the selected output directory')
    args.output.mkdir(parents=True, exist_ok=True)
    for (scenario, command_changes, profile_duration), path in zip(runs, paths):
        trace = run_scenario(
            scenario, args.weights, args.gain,
            command_changes=command_changes, profile_duration=profile_duration,
            tuning=args.tuning,
        )
        with path.open('x') as file:
            json.dump(trace, file, separators=(',', ':'), allow_nan=False)


if __name__ == '__main__':
    main()
