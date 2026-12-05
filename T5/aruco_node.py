#!/usr/bin/env python3
"""Publish ArUco IDs found in each current camera frame."""
import json

import cv2
import numpy as np
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from marker_detector import create_marker_detector, frame_is_fresh

CAMERAS = ('camera', 'camera_chin', 'camera_left', 'camera_right', 'camera_rearDown')


class ArucoNode(Node):
    def __init__(self):
        super().__init__('t5_aruco', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.detect_markers = create_marker_detector()
        self.publisher = self.create_publisher(String, '/aruco/detections', 10)
        # If processing falls behind, keep the latest image on each camera.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        # Run the clock callback independently of detection so the publication
        # check sees new sim time even when OpenCV takes longer than one frame.
        self.camera_group = MutuallyExclusiveCallbackGroup()
        self.camera_subscriptions = [
            self.create_subscription(
                Image, f'/{camera}/image_raw', self.frame, qos, callback_group=self.camera_group,
            )
            for camera in CAMERAS
        ]

    def frame(self, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        clock = self.get_clock()
        if not frame_is_fresh(stamp, clock.now().nanoseconds):
            return
        if (
            msg.encoding != 'rgb8' or msg.width == 0 or msg.height == 0
            or msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step
        ):
            self.get_logger().warning('Invalid RGB image', throttle_duration_sec=5.0)
            return
        image = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
        image = image[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
        try:
            gray = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY)
            _, ids, _ = self.detect_markers(gray)
        except cv2.error as error:
            self.get_logger().warning(f'ArUco rejected frame: {error}', throttle_duration_sec=5.0)
            return
        if ids is not None and frame_is_fresh(stamp, clock.now().nanoseconds):
            message = String()
            message.data = json.dumps({'ids': sorted(set(int(i) for i in ids.flatten()))})
            self.publisher.publish(message)


def main():
    rclpy.init()
    node = ArucoNode()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
