#!/usr/bin/env python3
"""Display the latest T5 RGB camera frame with diagnostic ArUco detections."""

import argparse
from math import isfinite
from pathlib import Path
from tempfile import NamedTemporaryFile
from time import monotonic, time


DEFAULT_FRAME = Path('/tmp/t5-aruco-preview.jpg')


def annotate_frame(msg, detect_markers):
    import cv2
    import numpy as np

    if (
        msg.encoding != 'rgb8' or msg.width == 0 or msg.height == 0
        or msg.step < msg.width * 3 or len(msg.data) != msg.height * msg.step
    ):
        raise ValueError('Invalid RGB image')
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    rgb = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    corners, ids, _ = detect_markers(gray)
    if ids is not None:
        cv2.aruco.drawDetectedMarkers(bgr, corners, ids)
    return bgr


def write_frame(path, frame):
    import cv2

    encoded, data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not encoded:
        raise ValueError('Could not encode the preview as JPEG')
    with NamedTemporaryFile(dir=path.parent, delete=False) as file:
        temporary = Path(file.name)
        try:
            file.write(data)
            file.close()
            temporary.replace(path)
        finally:
            temporary.unlink(missing_ok=True)


def capture(args, parser):
    import cv2
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image

    from aruco_node import CAMERAS, create_marker_detector

    if args.camera not in CAMERAS:
        parser.error(f'choose --camera from {", ".join(CAMERAS)}')
    if not isfinite(args.fps) or args.fps <= 0:
        parser.error('--fps must be a positive finite number')
    if not args.output.parent.is_dir():
        parser.error(f'output directory does not exist: {args.output.parent}')

    cv2.setNumThreads(1)
    detect = create_marker_detector()
    topic = f'/{args.camera}/image_raw'
    interval = 1 / args.fps
    next_frame = 0.0
    captured = False

    def frame(msg):
        nonlocal next_frame, captured
        now = monotonic()
        if now < next_frame:
            return
        next_frame = now + interval
        try:
            write_frame(args.output, annotate_frame(msg, detect))
            captured = True
        except (ValueError, OSError, cv2.error) as error:
            node.get_logger().warning(str(error), throttle_duration_sec=5.0)

    rclpy.init(args=[])
    node = Node(
        't5_aruco_preview', enable_rosout=False, start_parameter_services=False,
        use_global_arguments=False,
    )
    try:
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Image, topic, frame, qos)
        print(f'{topic} → {args.output}', flush=True)
        while rclpy.ok() and not (args.once and captured):
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def view(path):
    import gi

    gi.require_version('GdkPixbuf', '2.0')
    gi.require_version('Gtk', '3.0')
    from gi.repository import GdkPixbuf, GLib, Gtk

    window = Gtk.Window(title='Камера Go1 — ArUco T5')
    box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
    window.add(box)
    picture = Gtk.Image()
    status = Gtk.Label(label='Ожидание первого кадра')
    box.pack_start(picture, True, True, 0)
    box.pack_start(status, False, False, 6)
    window.connect('destroy', Gtk.main_quit)
    last_frame = None

    def refresh():
        nonlocal last_frame
        try:
            stat = path.stat()
            stamp = (stat.st_ino, stat.st_mtime_ns)
            if stamp != last_frame:
                picture.set_from_pixbuf(GdkPixbuf.Pixbuf.new_from_file(str(path)))
                last_frame = stamp
            status.set_text('Кадры не обновляются' if time() - stat.st_mtime > 5 else '')
        except (OSError, GLib.Error):
            status.set_text('Ожидание первого кадра' if last_frame is None else 'Кадр недоступен')
        return GLib.SOURCE_CONTINUE

    refresh()
    GLib.timeout_add(200, refresh)
    window.show_all()
    Gtk.main()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    capture_parser = commands.add_parser('capture', help='Read one ROS camera and update a JPEG')
    capture_parser.add_argument('--camera', default='camera', help='Camera topic prefix, without /')
    capture_parser.add_argument('--output', type=Path, default=DEFAULT_FRAME)
    capture_parser.add_argument('--fps', type=float, default=5, help='Maximum updates per wall second')
    capture_parser.add_argument('--once', action='store_true', help='Exit after writing one valid frame')
    view_parser = commands.add_parser('view', help='Open a native GTK 3 window for the JPEG')
    view_parser.add_argument('frame', nargs='?', type=Path, default=DEFAULT_FRAME)
    args = parser.parse_args()

    if args.command == 'capture':
        capture(args, capture_parser)
    else:
        view(args.frame)


if __name__ == '__main__':
    main()
