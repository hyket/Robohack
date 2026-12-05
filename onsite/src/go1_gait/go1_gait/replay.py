"""Replay ROS-shaped Go1 events from JSONL and write computed targets to JSONL."""

import argparse
from itertools import groupby
import json
from pathlib import Path

from .core import PERIOD_NS, Gait, load_policy
from .inputs import (
    CMD_VEL, IMU, JOINT_NAMES, JOINT_STATES, JOINT_TARGETS, NS_PER_SECOND,
    read_joints, read_orientation, read_velocity, stamp_ns,
)


def event_time(event):
    if not isinstance(event, dict):
        raise ValueError('expected a JSON object for each event')
    now_ns = event.get('time_ns')
    if type(now_ns) is not int or now_ns < 0:
        raise ValueError('expected a nonnegative integer time_ns')
    return now_ns


def target_event(now_ns, angles):
    sec, nanosec = divmod(now_ns, NS_PER_SECOND)
    return {
        'time_ns': now_ns,
        'topic': JOINT_TARGETS,
        'message': {
            'header': {'stamp': {'sec': sec, 'nanosec': nanosec}, 'frame_id': ''},
            'joint_names': list(JOINT_NAMES),
            'points': [{
                'positions': angles, 'velocities': [], 'accelerations': [], 'effort': [],
                'time_from_start': {'sec': 0, 'nanosec': 0},
            }],
        },
    }


def xyz(fields):
    return fields['x'], fields['y'], fields['z']


def read_telemetry(topic, message):
    header = message['header']
    stamp = stamp_ns(header['stamp']['sec'], header['stamp']['nanosec'])
    if topic == JOINT_STATES:
        return stamp, read_joints(message['name'], message['position'], message['velocity'],
                                  header.get('frame_id', ''), message.get('effort', ()))

    q = message['orientation']
    extra = {}
    for field in ('angular_velocity', 'linear_acceleration'):
        if field in message:
            extra[field] = xyz(message[field])
        covariance = field + '_covariance'
        if covariance in message:
            extra[covariance] = tuple(message[covariance])
    return stamp, read_orientation(header['frame_id'], (q['w'], *xyz(q)),
                                   message['orientation_covariance'], **extra)


def receive_event(gait, event, ros_ns, steady_ns):
    topic, message = event.get('topic'), event.get('message')
    if not isinstance(topic, str) or not isinstance(message, dict):
        raise ValueError('expected a topic string and message object')
    if topic not in (CMD_VEL, JOINT_STATES, IMU):
        return
    try:
        if topic == CMD_VEL:
            velocity = read_velocity(xyz(message['linear']), xyz(message['angular']))
        else:
            stamp, telemetry = read_telemetry(topic, message)
    except (KeyError, TypeError, ValueError, OverflowError):
        gait.ready(ros_ns, steady_ns)
        return
    if topic == CMD_VEL:
        gait.receive_velocity(velocity, ros_ns, steady_ns)
    elif topic == JOINT_STATES:
        gait.receive_joints(stamp, telemetry, ros_ns, steady_ns)
    else:
        gait.receive_imu(stamp, telemetry, ros_ns, steady_ns)


def replay(events, policy):
    gait = Gait(policy)
    period = PERIOD_NS
    next_tick = previous_time = None
    for now_ns, pending in groupby(events, key=event_time):
        if next_tick is None:
            next_tick = now_ns
        if previous_time is not None and now_ns < previous_time:
            raise ValueError('events must be ordered by time_ns')
        previous_time = now_ns

        while next_tick < now_ns:
            angles = gait.tick(next_tick, next_tick)
            if angles is None:
                # With no new inputs, an idle gait stays idle until the next event.
                next_tick += (now_ns - next_tick + period - 1) // period * period
                break
            yield target_event(next_tick, angles)
            next_tick += period

        for event in pending:
            receive_event(gait, event, now_ns, now_ns)

        if next_tick == now_ns:
            angles = gait.tick(now_ns, now_ns)
            if angles is not None:
                yield target_event(now_ns, angles)
            next_tick += period


def read_events(source):
    for number, line in enumerate(source, start=1):
        if line.strip():
            try:
                yield json.loads(line)
            except json.JSONDecodeError as error:
                raise ValueError(f'input line {number}: {error.msg}') from error


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path, help='ROS-shaped JSONL events in reception order')
    parser.add_argument('--output', type=Path, required=True, help='new JSONL file for the joint targets')
    args = parser.parse_args(argv)
    count = 0
    try:
        policy = load_policy()
        with args.input.open(encoding='utf-8') as source:
            output = args.output.open('x', encoding='utf-8')
            try:
                with output:
                    for target in replay(read_events(source), policy):
                        output.write(json.dumps(target, allow_nan=False) + '\n')
                        count += 1
            except BaseException:
                args.output.unlink(missing_ok=True)
                raise
    except (OSError, ValueError) as error:
        parser.exit(1, f'{parser.prog}: {error}\n')
    print(f'{count} joint target messages written to {args.output}')


if __name__ == '__main__':
    main()
