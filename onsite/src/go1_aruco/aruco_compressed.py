#!/usr/bin/env python3
"""Collect ArUco detections from the cameras of one onsite attempt."""

from functools import partial
import json

import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from std_srvs.srv import Trigger

from aruco_node import MAX_FRAME_AGE_NS, create_marker_detector


CAMERA_TOPICS = [
    '/camera_left/image_raw/compressed',
    '/camera_right/image_raw/compressed',
    '/camera_front/image_raw/compressed',
]
FUTURE_TOLERANCE_NS = 20_000_000


class CompressedAruco(Node):
    def __init__(self):
        super().__init__('go1_aruco')
        topics = self.declare_parameter('camera_topics', CAMERA_TOPICS).value
        dictionary = self.declare_parameter('dictionary', 'DICT_4X4_50').value
        if not topics or len(set(topics)) != len(topics) or any(not t.startswith('/') for t in topics):
            raise ValueError('camera_topics must list distinct absolute image topics')
        self.detect = create_marker_detector(dictionary)
        self.attempt = 0
        self.started_ns = None
        self.ids = set()
        self.detections = self.create_publisher(String, '/aruco/detections', 10)
        self.snapshots = self.create_publisher(
            String, '/aruco/attempt_ids', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        )
        camera_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for topic in topics:
            self.create_subscription(CompressedImage, topic, partial(self.frame, topic), camera_qos)
        self.create_service(Trigger, '~/start_attempt', self.start_attempt)
        self.create_service(Trigger, '~/finish_attempt', self.finish_attempt)

    def publish_snapshot(self):
        data = json.dumps({'attempt': self.attempt, 'active': self.started_ns is not None, 'ids': sorted(self.ids)})
        self.snapshots.publish(String(data=data))
        return data

    def start_attempt(self, _request, response):
        if self.started_ns is not None:
            response.message = 'Finish the active attempt before starting another'
            return response
        self.attempt += 1
        self.started_ns = self.get_clock().now().nanoseconds
        self.ids.clear()
        response.success = True
        response.message = self.publish_snapshot()
        return response

    def finish_attempt(self, _request, response):
        if self.started_ns is None:
            response.message = 'No active attempt'
            return response
        self.started_ns = None
        response.success = True
        response.message = self.publish_snapshot()
        return response

    def is_fresh(self, stamp):
        age = self.get_clock().now().nanoseconds - stamp
        return -FUTURE_TOLERANCE_NS <= age <= MAX_FRAME_AGE_NS

    def frame(self, topic, message):
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if self.started_ns is None or stamp <= 0 or stamp < self.started_ns or not self.is_fresh(stamp):
            return
        encoding = message.format.lower().split(';', 1)[-1].split()
        if not message.data or (encoding and encoding[0] not in ('jpeg', 'jpg', 'png')):
            return
        try:
            gray = cv2.imdecode(np.frombuffer(message.data, dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                return
            _, markers, _ = self.detect(gray)
        except cv2.error as error:
            self.get_logger().warning(f'ArUco rejected {topic}: {error}', throttle_duration_sec=5.0)
            return
        if markers is None or not self.is_fresh(stamp):
            return
        frame_ids = {int(marker) for marker in markers.flatten()}
        self.detections.publish(String(data=json.dumps({
            'attempt': self.attempt, 'camera': topic, 'stamp_ns': stamp, 'ids': sorted(frame_ids),
        })))
        if not frame_ids <= self.ids:
            self.ids.update(frame_ids)
            self.publish_snapshot()


def main():
    rclpy.init()
    node = None
    try:
        node = CompressedAruco()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
