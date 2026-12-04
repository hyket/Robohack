"""Exercise the image callback with generated markers at the camera resolutions."""
import json
from types import SimpleNamespace

import cv2
import numpy as np
from sensor_msgs.msg import Image
from aruco_node import ArucoNode, create_marker_detector


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, msg):
        self.messages.append(json.loads(msg.data))


def draw_marker(marker_id, size):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    draw = getattr(cv2.aruco, 'generateImageMarker', None)
    if draw is None:
        draw = cv2.aruco.drawMarker
    return draw(dictionary, marker_id, size)


def image_message(gray, padding=0):
    height, width = gray.shape
    rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB)
    rows = np.pad(rgb.reshape(height, width * 3), ((0, 0), (0, padding)))
    msg = Image(height=height, width=width, encoding='rgb8', step=rows.shape[1], data=rows.tobytes())
    msg.header.stamp.sec = 100
    return msg


def main():
    publisher = Publisher()
    warnings = []
    logger = SimpleNamespace(warning=lambda text, **_: warnings.append(text))
    clock = SimpleNamespace(nanoseconds=100_000_000_000)
    fake = SimpleNamespace(
        detect_markers=create_marker_detector(),
        publisher=publisher,
        get_logger=lambda: logger,
        get_clock=lambda: SimpleNamespace(now=lambda: clock),
    )

    front = np.full((480, 640), 255, dtype=np.uint8)
    front[60:156, 80:176] = draw_marker(36, 96)
    front[80:176, 230:326] = draw_marker(7, 96)
    front[110:206, 390:486] = draw_marker(36, 96)
    stale = image_message(front)
    stale.header.stamp.sec = 1
    ArucoNode.frame(fake, stale)
    ArucoNode.frame(fake, image_message(front))
    assert publisher.messages == [{'ids': [7, 36]}], publisher.messages

    # A complete marker at x=1 was dropped by the default three-pixel margin.
    side = np.full((400, 464), 255, dtype=np.uint8)
    side[120:216, 1:97] = draw_marker(27, 96)
    ArucoNode.frame(fake, image_message(side, padding=8))
    expected = [{'ids': [7, 36]}, {'ids': [27]}]
    assert publisher.messages == expected, publisher.messages

    side.fill(255)
    ArucoNode.frame(fake, image_message(side))
    invalid = image_message(side)
    invalid.step += 1
    ArucoNode.frame(fake, invalid)
    assert publisher.messages == expected, publisher.messages
    assert warnings == ['Invalid RGB image'], warnings
    detect = fake.detect_markers

    def slow_detection(frame):
        clock.nanoseconds += 250_000_000
        return detect(frame)

    fake.detect_markers = slow_detection
    ArucoNode.frame(fake, image_message(front))
    assert publisher.messages == expected, 'Frame expired while detecting markers'

    print('ArUco detected unique IDs in both camera resolutions and skipped empty or malformed frames')


if __name__ == '__main__':
    main()
