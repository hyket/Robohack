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
import sys
from functools import partial
from itertools import cycle
from pathlib import Path
from unittest.mock import patch

import mujoco
import numpy as np
from demo import MAX_DURATION_S, SIMULATOR_REVISION, Episode, simulator_directory
from stress_scenario import NS_PER_S, Disturbances, control_intervals, load_scenarios, start_hold_duration


MUJOCO_VERSION = '3.3.7'
HERE = Path(__file__).resolve().parent
SIMULATOR = simulator_directory()
SCENE = SIMULATOR / 'models/mujoco/unitree_go1/scene.xml'
SAFETY = HERE.parent / 'T2'
sys.path[:0] = [str(SAFETY), str(SIMULATOR / 'go1_ws/src/go1_unitree_bridge')]

import controller as controller_module
from collision_guard import CollisionGuard
from controller import Controller, PolicyCommandStream
from go1_unitree_bridge import core
from policy import WalkTheseWays
from safety_block import JOINT_NAMES, NUMERIC_FIELDS, PUBLISH_PERIOD_NS, SERVO_MODE
from t2_checks import ManualWorker
from t2_checks import test_message_type as make_message


DEFAULT_SPEED = 0.6
FIXED_SPEEDS = (0.2, 0.4, 0.6)
SIM_MOTOR_DAMPING = 2.0


def wire_command(message):
    """Match ROS LowCmd float32 fields before decoding at the simulator."""
    command = core.read_low_cmd(message)
    for field in NUMERIC_FIELDS:
        command[field] = command[field].astype(np.float32)
    return command


def run_scenario(scenario, weights, gain, *, command_changes=None, profile_duration=None, tuning='stock'):
    if tuning not in ('stock', 'validated'):
        raise ValueError('tuning must be stock or validated')
    start_hold_s = start_hold_duration(scenario)
    control_intervals_ms = control_intervals(scenario)
    control_intervals_ns = tuple(value * 1_000_000 for value in control_intervals_ms) or (PUBLISH_PERIOD_NS,)
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    mujoco.mj_resetDataKeyframe(model, data, model.key('home').id)
    tick_ns = round(model.opt.timestep * NS_PER_S)
    disturbances = Disturbances(scenario, model, data, core.LEG_ORDER, tick_ns)

    # Match the public simulator's direct joint torques and disable the XML PD drives.
    model.actuator_gainprm[:, 0] = 0.0
    model.actuator_biasprm[:] = 0.0
    data.ctrl[:] = 0.0
    q_addresses = [model.joint(name).qposadr[0] for name in core.JOINT_NAMES]
    dq_addresses = [model.joint(name).dofadr[0] for name in core.JOINT_NAMES]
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
    overrides = {'T3_HEADING_GAIN': str(gain)}
    if tuning == 'stock':
        overrides.update(T3_FORWARD_BOOST_MPS='0', T3_START_RAMP_S='0', T3_LATERAL_BIAS_MPS='0')
    with (
        patch.dict(os.environ, overrides),
        patch.object(controller_module, 'WalkTheseWays', partial(WalkTheseWays, weights)),
    ):
        controller = Controller(stream.last_angles)

    applied = initial_hold
    speed = command_changes[0][1] if command_changes else DEFAULT_SPEED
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
    reject_count = 0
    first_rejection = None
    rejection_events = []

    now_ns = 0
    publish_intervals = cycle(control_intervals_ns)
    next_publish_ns = next(publish_intervals)
    while episode.result is None:
        stamp = now_ns / NS_PER_S
        q = data.qpos[q_addresses]
        dq = data.qvel[dq_addresses]
        episode.record_ns(now_ns, data.qpos[:7].tolist(), q.tolist())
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

        data.qfrc_applied[dq_addresses] = core.motor_torque(
            applied['mode'], applied['q'], applied['dq'], applied['tau'], applied['kp'], applied['kd'], q, dq,
            damping=1.0 if applied is initial_hold else SIM_MOTOR_DAMPING,
        )
        disturbances.apply_push(now_ns)
        mujoco.mj_step(model, data)
        disturbances.record_contacts(data.contact)
        now_ns += tick_ns
        if not math.isclose(data.time, (start_hold_ns + now_ns) / NS_PER_S, abs_tol=1e-9):
            raise RuntimeError(f'{scenario["id"]}: native physics time diverged from control time')

    trace = {
        'scenario': scenario,
        'result': episode.result,
        'frames': episode.frames,
        'disturbances': disturbances.report(),
        'native': {
            'simulator_revision': SIMULATOR_REVISION,
            'mujoco_version': mujoco.__version__,
            'checkpoint': weights.name,
            'heading_gain': controller.heading_gain,
            'tuning': tuning,
            'forward_boost_mps': controller.forward_boost,
            'start_ramp_s': controller.start_ramp_ns / NS_PER_S,
            'lateral_bias_mps': controller.lateral_bias,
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
