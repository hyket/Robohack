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


RESULT = '/aruco/attempt_ids'
REQUIRED = (
    '/cmd_vel', '/tf', '/tf_static', '/odom', '/map', '/scan',
    '/global_costmap/costmap', '/local_costmap/costmap',
    '/camera_left/image_raw/compressed', '/camera_right/image_raw/compressed',
    '/camera_front/image_raw/compressed', RESULT,
)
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


def check(path):
    with (path / 'metadata.yaml').open() as source:
        metadata = yaml.safe_load(source)['rosbag2_bagfile_information']
    counts = {
        entry['topic_metadata']['name']: entry['message_count']
        for entry in metadata['topics_with_message_count']
    }
    missing = [topic for topic in REQUIRED if counts.get(topic, 0) == 0]
    if missing:
        raise ValueError(f'Required topics missing or empty: {", ".join(missing)}')

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=metadata['storage_identifier']),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[RESULT]))
    active = set()
    closed = {}
    while reader.has_next():
        _, payload, _ = reader.read_next()
        snapshot = json.loads(deserialize_message(payload, String).data)
        if snapshot['active']:
            active.add(snapshot['attempt'])
        elif snapshot['attempt'] in active:
            closed[snapshot['attempt']] = snapshot['ids']
    if len(active) != 1 or active != set(closed):
        raise ValueError('The bag must contain the start and final ArUco snapshot of one attempt')
    attempt, ids = next(iter(closed.items()))
    print(json.dumps({'attempt': attempt, 'ids': ids, 'message_counts': counts}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('verb', choices=('record', 'check'))
    parser.add_argument('bag', type=Path)
    args = parser.parse_args()
    try:
        (record if args.verb == 'record' else check)(args.bag)
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        print(f'{args.verb}: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
