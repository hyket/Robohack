"""Check paired Go1 telemetry in a ROS 2 Humble SQLite3 bag."""

import argparse
from dataclasses import dataclass, field
from math import hypot, isclose, isfinite
from pathlib import Path


JOINTS = '/joint_states'
IMU = '/imu/data'
NAMES = [
    f'{leg}_{joint}_joint'
    for leg in ('FR', 'FL', 'RR', 'RL')
    for joint in ('hip', 'thigh', 'calf')
]
NS_PER_SECOND = 1_000_000_000
GAP_LIMIT_NS = 100_000_000


@dataclass
class TopicStats:
    receipts: dict[int, int] = field(default_factory=dict)
    total: int = 0
    invalid: int = 0
    duplicates: int = 0
    regressions: int = 0
    previous_stamp: int = 0

    def record(self, stamp: int | None, received: int):
        self.total += 1
        if stamp is None:
            self.invalid += 1
            return
        if stamp < self.previous_stamp:
            self.regressions += 1
        self.previous_stamp = stamp
        if stamp in self.receipts:
            self.duplicates += 1
        else:
            self.receipts[stamp] = received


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


def read_telemetry(path):
    """Yield the topic, valid header stamp (or None), and bag receipt time."""
    from rclpy.serialization import deserialize_message
    from rosbag2_py import ConverterOptions, SequentialReader, StorageFilter, StorageOptions
    from sensor_msgs.msg import Imu, JointState

    messages = {JOINTS: JointState, IMU: Imu}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='sqlite3'), ConverterOptions('', ''))
    types = {topic.name: topic.type for topic in reader.get_all_topics_and_types()}
    for topic, cls in messages.items():
        if types.get(topic) != f'sensor_msgs/msg/{cls.__name__}':
            raise ValueError(f'{topic}: missing or unexpected message type in the bag')
    reader.set_filter(StorageFilter(topics=list(messages)))

    while reader.has_next():
        topic, data, received = reader.read_next()
        message = deserialize_message(data, messages[topic])
        header_stamp = message.header.stamp
        stamp = header_stamp.sec * NS_PER_SECOND + header_stamp.nanosec
        if stamp <= 0 or not 0 <= header_stamp.nanosec < NS_PER_SECOND or not valid(topic, message):
            stamp = None
        yield topic, stamp, received


def check(path):
    stats = {JOINTS: TopicStats(), IMU: TopicStats()}
    last_receipt = 0
    for topic, stamp, received in read_telemetry(path):
        last_receipt = max(last_receipt, received)
        stats[topic].record(stamp, received)

    for topic, counts in stats.items():
        print(f'{topic}: {counts.total} messages, {len(counts.receipts)} unique valid stamps, '
              f'{counts.duplicates} repeats, {counts.regressions} regressions, {counts.invalid} invalid')
    joints = stats[JOINTS].receipts
    imu = stats[IMU].receipts
    stamps = sorted(joints.keys() & imu.keys())
    if len(stamps) < 2:
        raise ValueError('fewer than two valid pairs with identical stamps')
    pair_receipts = sorted(max(joints[stamp], imu[stamp]) for stamp in stamps)
    sample_gap = max(b - a for a, b in zip(stamps, stamps[1:]))
    arrival_gap = max(b - a for a, b in zip(pair_receipts, pair_receipts[1:]))
    pair_skew = max(abs(joints[stamp] - imu[stamp]) for stamp in stamps)
    tail_gap = last_receipt - pair_receipts[-1]
    rate = (len(stamps) - 1) * NS_PER_SECOND / (stamps[-1] - stamps[0])
    print(f'{len(stamps)} pairs at {rate:.2f} Hz. Largest stamp gap {sample_gap / 1e6:.1f} ms, '
          f'arrival gap {arrival_gap / 1e6:.1f} ms, pair skew {pair_skew / 1e6:.1f} ms, '
          f'tail without a new pair {tail_gap / 1e6:.1f} ms.')
    return int(any(counts.invalid or counts.regressions for counts in stats.values())
               or max(sample_gap, arrival_gap, pair_skew, tail_gap) >= GAP_LIMIT_NS)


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
