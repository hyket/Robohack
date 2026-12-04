"""Replay ROS-shaped Go1 events from JSONL and write computed targets to JSONL."""

import argparse
from itertools import groupby
import json
from pathlib import Path

from T3 import policy as t3_policy

from .core import CMD_VEL, IMU, JOINT_NAMES, JOINT_STATES, JOINT_TARGETS, NS_PER_SECOND, Gait


CHECKPOINT = Path(t3_policy.__file__).with_name('checkpoints') / 'B.R.U.T.npz'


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
                'positions': angles,
                'velocities': [],
                'accelerations': [],
                'effort': [],
                'time_from_start': {'sec': 0, 'nanosec': 0},
            }],
        },
    }


def replay(events, policy):
    gait = Gait(policy)
    period = t3_policy.PERIOD_NS
    next_tick = previous_time = None
    for now_ns, pending in groupby(events, key=event_time):
        if next_tick is None:
            next_tick = now_ns
        if previous_time is not None and now_ns < previous_time:
            raise ValueError('events must be ordered by time_ns')
        previous_time = now_ns

        while next_tick < now_ns:
            angles = gait.tick(next_tick)
            if angles is None:
                # With no new inputs, an idle gait stays idle until the next event.
                next_tick += (now_ns - next_tick + period - 1) // period * period
                break
            yield target_event(next_tick, angles)
            next_tick += period

        for event in pending:
            topic = event.get('topic')
            message = event.get('message')
            if not isinstance(topic, str) or not isinstance(message, dict):
                raise ValueError('expected a topic string and message object')
            if topic in (JOINT_STATES, IMU, CMD_VEL):
                gait.receive(topic, message, now_ns)

        if next_tick == now_ns:
            angles = gait.tick(now_ns)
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
        policy = t3_policy.WalkTheseWays(CHECKPOINT)
        with args.input.open(encoding='utf-8') as source:
            output = args.output.open('x', encoding='utf-8')
            try:
                with output:
                    for target in replay(read_events(source), policy):
                        output.write(json.dumps(target, allow_nan=False) + '\n')
                        count += 1
            except (OSError, ValueError):
                args.output.unlink()
                raise
    except (OSError, ValueError) as error:
        parser.exit(1, f'{parser.prog}: {error}\n')
    print(f'{count} joint target messages written to {args.output}')


if __name__ == '__main__':
    main()
