"""Exercise the image callback with ROS messages and a generated marker."""
import json
from types import SimpleNamespace

import cv2
import numpy as np
from sensor_msgs.msg import Image
from aruco_node import ArucoNode


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(json.loads(msg.data))


def main():
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    marker = cv2.aruco.drawMarker(dictionary, 7, 200)
    rgb = np.full((240, 240, 3), 255, dtype=np.uint8)
    rgb[20:220, 20:220] = marker[:, :, None]
    publisher = Publisher()
    fake = SimpleNamespace(dictionary=dictionary, parameters=cv2.aruco.DetectorParameters_create(), publisher=publisher)
    msg = Image(height=240, width=240, encoding='rgb8', step=720, data=rgb.tobytes())
    ArucoNode.frame(fake, msg)
    assert publisher.messages == [{'ids': [7]}], publisher.messages
    msg.data = np.full_like(rgb, 255).tobytes()
    ArucoNode.frame(fake, msg)
    assert publisher.messages == [{'ids': [7]}], publisher.messages
    print('ArUco marker 7 detected; empty frame produced no stale detections')


if __name__ == '__main__':
    main()
