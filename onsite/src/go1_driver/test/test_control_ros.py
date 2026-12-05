from importlib.util import find_spec
import os
import socket
from struct import unpack_from
from time import monotonic
import unittest
from unittest.mock import Mock, call, patch

from go1_driver.mock_sdk import MockSdk
from go1_driver.telemetry import JOINT_NAMES


@unittest.skipUnless(find_spec("rclpy"), "requires ROS 2 Humble")
class TestRosBenchControl(unittest.TestCase):
    def start_ros(self, *parameters):
        import rclpy

        if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
            self.skipTest("run the bench ROS tests with ROS_LOCALHOST_ONLY=1")
        args = ["--ros-args"]
        for parameter in parameters:
            args.extend(["-p", f"go1_driver:{parameter}"])
        prefix = f"/go1_driver_test_{os.getpid()}"
        for topic in ("/cmd_vel", "/go1/joint_targets", "/joint_states", "/imu/data"):
            args.extend(["-r", f"{topic}:={prefix}{topic}"])
        rclpy.init(args=args)
        self.addCleanup(rclpy.try_shutdown)

    @unittest.skipUnless(find_spec("ucl"), "requires FreeDog Safety Beta 3")
    def test_highlevel_sends_freedog_packets_and_final_zero_on_loopback(self):
        from geometry_msgs.msg import Twist
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from ucl.common import genCrc

        from go1_driver.node import Go1Driver

        receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.addCleanup(receiver.close)
        receiver.bind(("127.0.0.1", 0))
        receiver.setblocking(False)
        port = receiver.getsockname()[1]
        self.start_ros("mode:=highlevel", "bench_transport:=freedog_loopback", f"bench_port:={port}")
        driver = Go1Driver()
        self.addCleanup(driver.destroy_node)
        probe = Node("go1_highlevel_probe")
        self.addCleanup(probe.destroy_node)
        publisher = probe.create_publisher(Twist, "/cmd_vel", 1)
        executor = SingleThreadedExecutor()
        self.addCleanup(executor.shutdown)
        executor.add_node(driver)
        executor.add_node(probe)

        deadline = monotonic() + 4
        while not publisher.get_subscription_count() and monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
        self.assertEqual(publisher.get_subscription_count(), 1)

        def commands_for(seconds):
            velocities = []
            deadline = monotonic() + seconds
            while monotonic() < deadline:
                executor.spin_once(timeout_sec=0.005)
                while True:
                    try:
                        packet, sender = receiver.recvfrom(1024)
                    except BlockingIOError:
                        break
                    self.assertEqual(sender[0], "127.0.0.1")
                    self.assertEqual(len(packet), 129)
                    self.assertEqual(packet[:3], b"\xfe\xef\x00")
                    self.assertEqual(packet[22:24], b"\x02\x01")
                    self.assertEqual(packet[-4:], genCrc(packet[:-5]))
                    velocities.append(unpack_from("<fff", packet, 53))
            return velocities

        moving = Twist()
        expected = (0.25, -0.125, 0.5)
        moving.linear.x, moving.linear.y, moving.angular.z = expected
        zero = (0.0, 0.0, 0.0)
        publisher.publish(moving)
        self.assertEqual(commands_for(0.06), [])
        publisher.publish(Twist())
        self.assertEqual(commands_for(0.04), [])

        publisher.publish(moving)
        self.assertIn(expected, commands_for(0.09))
        publisher.publish(Twist())
        self.assertEqual(commands_for(0.04)[-1:], [zero])

        publisher.publish(moving)
        timed_out = commands_for(0.35)
        self.assertIn(expected, timed_out)
        self.assertEqual(timed_out.count(zero), 1)
        self.assertEqual(timed_out[-1], zero)

        publisher.publish(Twist())
        self.assertEqual(commands_for(0.04), [])
        publisher.publish(moving)
        self.assertEqual(commands_for(0.09), [])

    def test_lowlevel_applies_ros_targets_and_checks_both_stop_paths(self):
        from geometry_msgs.msg import Twist
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        from go1_driver.node import Go1Driver

        self.start_ros("mode:=lowlevel", "kp:=3.0", "kd:=0.25")
        driver = Go1Driver()
        self.addCleanup(driver.destroy_node)
        probe = Node("go1_control_probe")
        self.addCleanup(probe.destroy_node)
        velocity_pub = probe.create_publisher(Twist, "/cmd_vel", 1)
        targets_pub = probe.create_publisher(
            JointTrajectory, "/go1/joint_targets",
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        executor = SingleThreadedExecutor()
        self.addCleanup(executor.shutdown)
        executor.add_node(driver)
        executor.add_node(probe)

        def spin_until(condition, seconds):
            deadline = monotonic() + seconds
            while not condition() and monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)
            return condition()

        self.assertTrue(spin_until(
            lambda: velocity_pub.get_subscription_count() and targets_pub.get_subscription_count(),
            4.0,
        ))

        positions = [index / 100 for index in range(12)]
        point = JointTrajectoryPoint(positions=positions)
        targets = JointTrajectory(joint_names=list(JOINT_NAMES), points=[point])

        def publish_targets():
            targets.header.stamp = probe.get_clock().now().to_msg()
            targets_pub.publish(targets)

        moving = Twist()
        moving.linear.x = 0.25
        velocity_pub.publish(moving)
        publish_targets()
        self.assertFalse(spin_until(lambda: driver._mock.command_count, 0.04))

        velocity_pub.publish(Twist())
        spin_until(lambda: False, 0.03)
        velocity_pub.publish(moving)
        spin_until(lambda: False, 0.03)
        targets.header.frame_id = "unexpected"
        publish_targets()
        self.assertFalse(spin_until(lambda: driver._mock.command_count, 0.04))
        targets.header.frame_id = ""
        publish_targets()
        self.assertTrue(spin_until(lambda: driver._mock.command_count, 0.09))
        self.assertEqual(driver._mock.last_command, (tuple(positions), 3.0, 0.25))

        velocity_pub.publish(Twist())
        self.assertTrue(spin_until(lambda: driver._mock.stop_count, 0.09))
        self.assertEqual(driver._mock.last_stop_reason, "zero_velocity")

        previous_count = driver._mock.command_count
        velocity_pub.publish(moving)
        spin_until(lambda: False, 0.03)
        publish_targets()
        self.assertTrue(spin_until(lambda: driver._mock.command_count > previous_count, 0.09))
        for _ in range(6):
            velocity_pub.publish(moving)
            if spin_until(lambda: driver._mock.stop_count > 1, 0.03):
                break
        self.assertEqual(driver._mock.last_stop_reason, "joint_targets_timeout")

        stopped_count = driver._mock.command_count
        velocity_pub.publish(Twist())
        spin_until(lambda: False, 0.03)
        velocity_pub.publish(moving)
        spin_until(lambda: False, 0.03)
        publish_targets()
        self.assertFalse(spin_until(lambda: driver._mock.command_count > stopped_count, 0.06))
        self.assertEqual(driver._mock.stop_count, 2)

    def test_motion_mode_rejects_live_source_before_opening_a_socket(self):
        from go1_driver.node import Go1Driver

        self.start_ros("mode:=highlevel", "telemetry_source:=freedog_udp")
        with patch("go1_driver.node.FreeDogUdp") as freedog:
            with self.assertRaisesRegex(ValueError, "available only with telemetry_source=mock"):
                Go1Driver()
        freedog.assert_not_called()

    def test_active_bench_stops_once_before_teardown_or_reader_error(self):
        from geometry_msgs.msg import Twist

        from go1_driver.node import Go1Driver

        self.start_ros("mode:=highlevel", "bench_transport:=freedog_loopback", "bench_port:=12345")
        moving = Twist()
        moving.linear.x = 0.25

        for reason in ("shutdown", "telemetry_error"):
            with self.subTest(reason=reason):
                sdk = Mock(spec_set=["send_velocity", "stop", "close"])
                read_frame = Mock(side_effect=[MockSdk().read_frame(), OSError("read failed")])
                with patch("go1_driver.node.FreeDogHighlevelLoopback", return_value=sdk):
                    driver = Go1Driver(read_frame)
                try:
                    driver._on_velocity(Twist())
                    driver._on_velocity(moving)
                    driver._tick()
                    sdk.send_velocity.assert_called_once_with(0.25, 0.0, 0.0)
                    if reason == "telemetry_error":
                        with self.assertRaisesRegex(OSError, "read failed"):
                            driver._tick()
                        sdk.stop.assert_called_once_with(reason)
                        sdk.close.assert_not_called()
                finally:
                    driver.destroy_node()
                self.assertEqual(sdk.mock_calls, [
                    call.send_velocity(0.25, 0.0, 0.0), call.stop(reason), call.close(),
                ])
