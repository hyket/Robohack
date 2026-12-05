from dataclasses import replace
from importlib.util import find_spec
import os
from time import monotonic
import unittest
from unittest.mock import Mock, patch

from go1_driver.mock_sdk import MockSdk


@unittest.skipUnless(find_spec("rclpy"), "requires ROS 2 Humble")
class TestRosTelemetry(unittest.TestCase):
    def test_read_only_publishes_matched_pairs_without_commands(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Imu, JointState

        from go1_driver.node import Go1Driver

        def stamp(message):
            return message.header.stamp.sec, message.header.stamp.nanosec

        source = MockSdk()

        def read_frame():
            frame = source.read_frame()
            if frame.sequence % 2:
                return frame
            return replace(frame, orientation_wxyz=None, gyro_rad_s=None, accel_m_s2=None)

        sdk = Mock(spec_set=MockSdk)
        sdk.read_frame.side_effect = read_frame
        prefix = f"/go1_driver_test_{os.getpid()}"
        topics = ("/joint_states", "/imu/data", "/cmd_vel", "/go1/joint_targets")
        args = ["--ros-args"]
        for topic in topics:
            args.extend(["-r", f"{topic}:={prefix}{topic}"])
        rclpy.init(args=args)
        self.addCleanup(rclpy.try_shutdown)
        with patch("go1_driver.node.MockSdk", return_value=sdk):
            driver = Go1Driver()
        self.addCleanup(driver.destroy_node)
        probe = Node("go1_telemetry_probe")
        self.addCleanup(probe.destroy_node)

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        joints_by_stamp = {}
        imu_by_stamp = {}
        probe.create_subscription(
            JointState, "/joint_states", lambda msg: joints_by_stamp.update({stamp(msg): msg}), qos
        )
        probe.create_subscription(
            Imu, "/imu/data", lambda msg: imu_by_stamp.update({stamp(msg): msg}), qos
        )

        executor = SingleThreadedExecutor()
        self.addCleanup(executor.shutdown)
        executor.add_node(driver)
        executor.add_node(probe)
        deadline = monotonic() + 5.0
        matched = set()
        while monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            matched = joints_by_stamp.keys() & imu_by_stamp.keys()
            covariances = {imu_by_stamp[key].orientation_covariance[0] for key in matched}
            if len(matched) >= 3 and covariances == {-1.0, 0.0}:
                break

        self.assertEqual(driver.get_parameter("mode").value, "read_only")
        self.assertEqual(next(iter(driver.timers)).timer_period_ns, 20_000_000)
        subscribed_topics = {subscription.topic_name for subscription in driver.subscriptions}
        self.assertNotIn(f"{prefix}/cmd_vel", subscribed_topics)
        self.assertNotIn(f"{prefix}/go1/joint_targets", subscribed_topics)
        sdk.read_frame.assert_called()
        sdk.send_velocity.assert_not_called()
        sdk.send_joint_targets.assert_not_called()
        sdk.stop.assert_not_called()
        self.assertGreaterEqual(len(matched), 3)
        for messages in (joints_by_stamp, imu_by_stamp):
            self.assertEqual(list(messages), sorted(messages))

        expected_names = [
            "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
            "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
            "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
            "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
        ]
        for key in matched:
            joints = joints_by_stamp[key]
            self.assertEqual(joints.name, expected_names)
            self.assertEqual(list(joints.position), [index / 100 for index in range(1, 13)])
            self.assertEqual(list(joints.velocity), [-index / 10 for index in range(1, 13)])
            self.assertEqual(len(joints.effort), 0)
            self.assertEqual(joints.header.frame_id, "")
            self.assertEqual(imu_by_stamp[key].header.frame_id, "imu_link")

        for key in matched:
            imu = imu_by_stamp[key]
            covariance = imu.orientation_covariance[0]
            expected_covariance = [covariance] + [0.0] * 8
            self.assertEqual(list(imu.orientation_covariance), expected_covariance)
            self.assertEqual(list(imu.angular_velocity_covariance), expected_covariance)
            self.assertEqual(list(imu.linear_acceleration_covariance), expected_covariance)
            if covariance == 0.0:
                q = imu.orientation
                self.assertEqual((q.x, q.y, q.z, q.w), (0.5, -0.5, 0.5, 0.5))
                gyro = imu.angular_velocity
                self.assertEqual((gyro.x, gyro.y, gyro.z), (0.1, -0.2, 0.3))
                accel = imu.linear_acceleration
                self.assertEqual((accel.x, accel.y, accel.z), (0.0, 0.0, 9.81))
        self.assertEqual(covariances, {-1.0, 0.0})
