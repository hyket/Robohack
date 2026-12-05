#!/usr/bin/env python3
"""Record the competition topics and check a closed bag before submission."""

import argparse
import json
import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from rclpy.serialization import deserialize_message
import rosbag2_py
from std_msgs.msg import String
import yaml

from attempt_result import completed_attempt


RESULT = '/aruco/attempt_ids'
REQUIRED = {
    '/cmd_vel': 'geometry_msgs/msg/Twist',
    '/tf': 'tf2_msgs/msg/TFMessage',
    '/tf_static': 'tf2_msgs/msg/TFMessage',
    '/odom': 'nav_msgs/msg/Odometry',
    '/map': 'nav_msgs/msg/OccupancyGrid',
    '/scan': 'sensor_msgs/msg/LaserScan',
    '/global_costmap/costmap': 'nav_msgs/msg/OccupancyGrid',
    '/local_costmap/costmap': 'nav_msgs/msg/OccupancyGrid',
    '/camera_left/image_raw/compressed': 'sensor_msgs/msg/CompressedImage',
    '/camera_right/image_raw/compressed': 'sensor_msgs/msg/CompressedImage',
    '/camera_front/image_raw/compressed': 'sensor_msgs/msg/CompressedImage',
    RESULT: 'std_msgs/msg/String',
}
OPTIONAL = (
    '/global_costmap/costmap_updates', '/local_costmap/costmap_updates',
    '/aruco/detections', '/amcl_pose', '/plan', '/goal_pose',
)


def record(path):
    if path.exists():
        raise ValueError(f'Bag path already exists: {path}')
    qos = Path(get_package_share_directory('go1_bringup')) / 'config' / 'record_qos.yaml'
    os.execvp('ros2', [
        'ros2', 'bag', 'record', '-s', 'sqlite3', '-o', str(path),
        '--qos-profile-overrides-path', str(qos), *REQUIRED, *OPTIONAL,
    ])


def check_topics(entries):
    counts = {}
    for entry in entries:
        topic = entry['topic_metadata']
        name = topic['name']
        if name in REQUIRED and topic['type'] != REQUIRED[name]:
            raise ValueError(f"{name}: expected {REQUIRED[name]}, found {topic['type']}")
        counts[name] = entry['message_count']
    missing = [topic for topic in REQUIRED if counts.get(topic, 0) == 0]
    if missing:
        raise ValueError(f'Required topics missing or empty: {", ".join(missing)}')
    return counts


def check(path):
    with (path / 'metadata.yaml').open() as source:
        metadata = yaml.safe_load(source)['rosbag2_bagfile_information']
    counts = check_topics(metadata['topics_with_message_count'])
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[RESULT]))
    attempt, ids = completed_attempt(read_snapshots(reader))
    print(json.dumps({'attempt': attempt, 'ids': ids, 'message_counts': counts}, indent=2))


def read_snapshots(reader):
    while reader.has_next():
        _, payload, _ = reader.read_next()
        yield json.loads(deserialize_message(payload, String).data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('verb', choices=('record', 'check'))
    parser.add_argument('bag', type=Path)
    args = parser.parse_args()
    try:
        (record if args.verb == 'record' else check)(args.bag)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as error:
        print(f'{args.verb}: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
