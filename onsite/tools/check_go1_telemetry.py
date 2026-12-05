"""Check paired Go1 telemetry in a ROS 2 Humble SQLite3 bag."""

import argparse
from math import hypot, isclose, isfinite
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
from sensor_msgs.msg import Imu, JointState


JOINTS = '/joint_states'
IMU = '/imu/data'
MESSAGES = {JOINTS: JointState, IMU: Imu}
NAMES = [
    f'{leg}_{joint}_joint'
    for leg in ('FR', 'FL', 'RR', 'RL')
    for joint in ('hip', 'thigh', 'calf')
]
GAP_LIMIT_NS = 100_000_000


def valid(topic, message):
    if topic == JOINTS:
        return (message.name == NAMES and not message.header.frame_id and not message.effort
                and len(message.position) == len(message.velocity) == len(NAMES)
                and all(map(isfinite, message.position)) and all(map(isfinite, message.velocity)))
    q, gyro, accel = message.orientation, message.angular_velocity, message.linear_acceleration
    covariances = (message.orientation_covariance, message.angular_velocity_covariance,
                   message.linear_acceleration_covariance)
    return (message.header.frame_id == 'imu_link' and message.orientation_covariance[0] != -1
            and all(map(isfinite, (gyro.x, gyro.y, gyro.z, accel.x, accel.y, accel.z)))
            and all(isfinite(value) for covariance in covariances for value in covariance)
            and isclose(hypot(q.x, q.y, q.z, q.w), 1.0, abs_tol=0.001))


def check(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='sqlite3'), ConverterOptions('', ''))
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    for topic, cls in MESSAGES.items():
        if types.get(topic) != f'sensor_msgs/msg/{cls.__name__}':
            raise ValueError(f'{topic}: missing or unexpected message type in the bag')
    reader.set_filter(StorageFilter(topics=list(MESSAGES)))

    receipts = {topic: {} for topic in MESSAGES}
    total = dict.fromkeys(MESSAGES, 0)
    invalid = dict.fromkeys(MESSAGES, 0)
    duplicates = dict.fromkeys(MESSAGES, 0)
    regressions = dict.fromkeys(MESSAGES, 0)
    previous = dict.fromkeys(MESSAGES, 0)
    last_receipt = 0
    while reader.has_next():
        topic, data, received = reader.read_next()
        last_receipt = max(last_receipt, received)
        total[topic] += 1
        message = deserialize_message(data, MESSAGES[topic])
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if stamp <= 0 or not valid(topic, message):
            invalid[topic] += 1
            continue
        if stamp < previous[topic]:
            regressions[topic] += 1
        previous[topic] = stamp
        if stamp in receipts[topic]:
            duplicates[topic] += 1
        else:
            receipts[topic][stamp] = received

    for topic in MESSAGES:
        print(f'{topic}: {total[topic]} messages, {len(receipts[topic])} unique valid stamps, '
              f'{duplicates[topic]} repeats, {regressions[topic]} regressions, {invalid[topic]} invalid')
    stamps = sorted(receipts[JOINTS].keys() & receipts[IMU].keys())
    if len(stamps) < 2:
        raise ValueError('fewer than two valid pairs with identical stamps')
    pair_receipts = sorted(max(receipts[JOINTS][stamp], receipts[IMU][stamp]) for stamp in stamps)
    sample_gap = max(b - a for a, b in zip(stamps, stamps[1:]))
    arrival_gap = max(b - a for a, b in zip(pair_receipts, pair_receipts[1:]))
    tail_gap = last_receipt - pair_receipts[-1]
    rate = (len(stamps) - 1) * 1e9 / (stamps[-1] - stamps[0])
    print(f'{len(stamps)} pairs at {rate:.2f} Hz. Largest stamp gap {sample_gap / 1e6:.1f} ms, '
          f'arrival gap {arrival_gap / 1e6:.1f} ms, tail without a new pair {tail_gap / 1e6:.1f} ms.')
    return int(any(invalid.values()) or any(regressions.values())
               or max(sample_gap, arrival_gap, tail_gap) >= GAP_LIMIT_NS)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path, help='directory recorded with ros2 bag record -s sqlite3')
    args = parser.parse_args()
    try:
        return check(args.bag)
    except (RuntimeError, ValueError) as error:
        parser.exit(1, f'{parser.prog}: {error}\n')


if __name__ == '__main__':
    raise SystemExit(main())
