from importlib.util import find_spec
import socket
from struct import unpack_from
from time import monotonic
import unittest
from unittest.mock import patch

from go1_driver.telemetry import JOINT_NAMES


@unittest.skipUnless(find_spec("rclpy"), "requires ROS 2 Humble")
class TestRosBenchControl(unittest.TestCase):
    @unittest.skipUnless(find_spec("ucl"), "requires FreeDog Safety Beta 3")
    def test_highlevel_sends_freedog_packets_and_final_zero_on_loopback(self):
        import rclpy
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
        rclpy.init(args=[
            "--ros-args", "-p", "mode:=highlevel", "-p", "bench_transport:=freedog_loopback",
            "-p", f"bench_port:={port}",
        ])
        self.addCleanup(rclpy.try_shutdown)
        driver = Go1Driver()
        self.addCleanup(driver.destroy_node)
        probe = Node("go1_highlevel_probe", use_global_arguments=False)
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
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        from go1_driver.node import Go1Driver

        rclpy.init(args=["--ros-args", "-p", "mode:=lowlevel", "-p", "kp:=3.0", "-p", "kd:=0.25"])
        self.addCleanup(rclpy.try_shutdown)
        driver = Go1Driver()
        self.addCleanup(driver.destroy_node)
        probe = Node("go1_control_probe", use_global_arguments=False)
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
        import rclpy

        from go1_driver.node import Go1Driver

        rclpy.init(args=["--ros-args", "-p", "mode:=highlevel", "-p", "telemetry_source:=freedog_udp"])
        self.addCleanup(rclpy.try_shutdown)
        with patch("go1_driver.node.FreeDogUdp") as freedog:
            with self.assertRaisesRegex(ValueError, "available only with telemetry_source=mock"):
                Go1Driver()
        freedog.assert_not_called()
