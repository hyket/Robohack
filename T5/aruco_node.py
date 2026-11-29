#!/usr/bin/env python3
"""Publish ArUco IDs found in each current camera frame."""
import json

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

CAMERAS = ('camera', 'camera_chin', 'camera_left', 'camera_right', 'camera_rearDown')


class ArucoNode(Node):
    def __init__(self):
        super().__init__('t5_aruco', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.parameters = cv2.aruco.DetectorParameters_create()
        self.publisher = self.create_publisher(String, '/aruco/detections', 10)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.camera_subscriptions = [self.create_subscription(Image, f'/{camera}/image_raw', self.frame, qos)
                              for camera in CAMERAS]

    def frame(self, msg):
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
            _, ids, _ = cv2.aruco.detectMarkers(gray, self.dictionary, parameters=self.parameters)
        except cv2.error as error:
            self.get_logger().warning(f'ArUco rejected frame: {error}', throttle_duration_sec=5.0)
            return
        if ids is not None:
            message = String()
            message.data = json.dumps({'ids': sorted(set(int(i) for i in ids.flatten()))})
            self.publisher.publish(message)


def main():
    rclpy.init()
    node = ArucoNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
