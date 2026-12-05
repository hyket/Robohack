#!/usr/bin/env python3
"""Exercise onsite T4 with synthetic sensors and system time in a local ROS domain."""

import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import Buffer, TransformListener

from node import T4


OFFSET = (0.18, -0.03, 0.12)
BEAMS = 720
ANGLE_INCREMENT = 2 * math.pi / BEAMS
ANGLES = -math.pi + np.arange(BEAMS) * ANGLE_INCREMENT
RAY_X, RAY_Y = np.cos(ANGLES), np.sin(ANGLES)


def room_scan(stamp, distance):
    x, y = distance + OFFSET[0], OFFSET[1]
    horizontal = np.divide(np.where(RAY_X > 0, 4 - x, -3 - x), RAY_X,
                           out=np.full(BEAMS, np.inf), where=RAY_X != 0)
    vertical = np.divide(np.where(RAY_Y > 0, 3 - y, -3 - y), RAY_Y,
                         out=np.full(BEAMS, np.inf), where=RAY_Y != 0)
    scan = LaserScan()
    scan.header.stamp, scan.header.frame_id = stamp, 'base_scan'
    scan.angle_min, scan.angle_increment = -math.pi, ANGLE_INCREMENT
    scan.angle_max = scan.angle_min + (BEAMS - 1) * scan.angle_increment
    scan.range_min, scan.range_max = 0.12, 20.0
    scan.ranges = np.minimum(horizontal, vertical).tolist()
    return scan


def main():
    rclpy.init(args=['--ros-args', '-p', f'laser_offset:=[{OFFSET[0]},{OFFSET[1]},{OFFSET[2]}]'])
    odometry = T4(onsite=True)
    assert not odometry.get_parameter('use_sim_time').value
    probe = Node('t4_onsite_sensor_fixture')
    executor = SingleThreadedExecutor()
    executor.add_node(odometry)
    executor.add_node(probe)
    scans = probe.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
    imu = probe.create_publisher(Imu, '/imu/data', qos_profile_sensor_data)
    poses = []
    probe.create_subscription(Odometry, '/odom', poses.append, 100)
    buffer = Buffer()
    listener = TransformListener(buffer, probe)
    anchor = time.monotonic()
    imu_tick = 0

    def run_phase(duration, distance_at, *, publish_imu=True):
        nonlocal imu_tick
        start = time.monotonic()
        next_tick = start
        while time.monotonic() - start < duration:
            now = time.monotonic()
            if now >= next_tick:
                stamp = probe.get_clock().now().to_msg()
                if publish_imu:
                    message = Imu()
                    message.header.stamp, message.header.frame_id = stamp, 'imu_link'
                    message.orientation.w = 1.0
                    imu.publish(message)
                if imu_tick % 3 == 0:
                    scans.publish(room_scan(stamp, distance_at(now - start)))
                imu_tick += 1
                next_tick = now + 0.02
            executor.spin_once(timeout_sec=0.005)

    try:
        run_phase(1.0, lambda _: 0.0)
        assert poses, 'No odometry during the stationary phase'
        run_phase(2.0, lambda t: 0.2 * t)
        run_phase(0.3, lambda _: 0.4)
        last_pose = poses[-1]
        measured = last_pose.pose.pose.position
        assert abs(measured.x - 0.4) < 0.03 and abs(measured.y) < 0.03, measured
        stamp = Time.from_msg(last_pose.header.stamp)
        # /odom and /tf arrive on separate subscriptions. Drain callbacks for
        # this exact timestamp before comparing their values.
        deadline = time.monotonic() + 0.5
        while not buffer.can_transform('odom', 'base_scan', stamp) and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        body_tf = buffer.lookup_transform('odom', 'trunk', stamp)
        assert abs(body_tf.transform.translation.x - measured.x) < 1e-6
        lidar_tf = buffer.lookup_transform('odom', 'base_scan', stamp)
        translation = lidar_tf.transform.translation
        np.testing.assert_allclose(
            [translation.x, translation.y, translation.z],
            [measured.x + OFFSET[0], measured.y + OFFSET[1], OFFSET[2]],
            atol=1e-6,
        )
        rotation = lidar_tf.transform.rotation
        assert (rotation.x, rotation.y, rotation.z, rotation.w) == (0.0, 0.0, 0.0, 1.0)
        ranges = np.asarray(room_scan(stamp.to_msg(), 0.4).ranges)
        points_x = translation.x + ranges * RAY_X
        points_y = translation.y + ranges * RAY_Y
        distances = np.abs([points_x + 3, points_x - 4, points_y + 3, points_y - 3])
        wall_error = float(np.min(distances, axis=0).max())
        assert wall_error < 0.03, wall_error
        run_phase(0.4, lambda _: 0.4, publish_imu=False)
        settled_count = len(poses)
        run_phase(0.2, lambda _: 0.4, publish_imu=False)
        assert len(poses) == settled_count, 'Odometry continued without fresh IMU'
        print(f'PASS: {measured.x:.3f} m for a 0.400 m translation, matching odometry and TF, '
              f'wall error {wall_error:.3f} m, {settled_count} poses in {time.monotonic() - anchor:.1f} s, '
              'stopped with stale IMU')
    finally:
        listener.unregister()
        executor.shutdown()
        odometry.destroy_node()
        probe.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
