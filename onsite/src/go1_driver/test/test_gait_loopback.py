from math import isfinite
import os
from time import monotonic
import unittest

from go1_driver.telemetry import JOINT_NAMES


@unittest.skipUnless(
    os.environ.get("GO1_GAIT_REQUIRE_ROS") == "1",
    "requires the installed gait package and opt-in to isolated ROS 2 tests",
)
class TestGaitLoopback(unittest.TestCase):
    def test_gait_targets_reach_the_driver_and_loss_latches_the_mock_stop(self):
        self.assertEqual(os.environ.get("ROS_LOCALHOST_ONLY"), "1")
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from trajectory_msgs.msg import JointTrajectory

        from go1_driver.node import Go1Driver
        from go1_gait.node import GaitNode

        prefix = f"/go1_gait_loopback_{os.getpid()}"
        ros_args = [
            "--ros-args",
            "-p", "go1_driver:mode:=lowlevel",
            "-p", "go1_driver:telemetry_source:=mock",
        ]
        for topic in ("/joint_states", "/imu/data", "/cmd_vel", "/go1/joint_targets"):
            ros_args.extend(["-r", f"{topic}:={prefix}{topic}"])

        rclpy.init(args=ros_args)
        self.addCleanup(rclpy.try_shutdown)
        driver = Go1Driver()
        self.addCleanup(driver.destroy_node)
        gait = GaitNode()
        self.addCleanup(gait.destroy_node)
        probe = Node("go1_gait_loopback")
        self.addCleanup(probe.destroy_node)
        executor = SingleThreadedExecutor()
        self.addCleanup(executor.shutdown)
        for node in (driver, gait, probe):
            executor.add_node(node)

        targets = []
        probe.create_subscription(
            JointTrajectory, "/go1/joint_targets", targets.append,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        velocity_pub = probe.create_publisher(Twist, "/cmd_vel", 1)

        deadline = monotonic() + 5.0
        while monotonic() < deadline:
            if velocity_pub.get_subscription_count() == gait.targets.get_subscription_count() == 2:
                break
            executor.spin_once(timeout_sec=0.01)
        else:
            self.fail("Timed out discovering the isolated Twist and trajectory subscriptions")

        def drive_for(seconds, velocity):
            next_velocity = monotonic()
            deadline = next_velocity + seconds
            while (now := monotonic()) < deadline:
                if now >= next_velocity:
                    velocity_pub.publish(velocity)
                    next_velocity = now + 0.05
                executor.spin_once(timeout_sec=0.005)

        moving = Twist()
        moving.linear.x = 0.2
        stopped = Twist()
        drive_for(0.13, stopped)
        drive_for(0.40, moving)
        self.assertGreaterEqual(len(targets), 3)
        self.assertGreaterEqual(driver._mock.command_count, 3)
        commanded_positions = driver._mock.last_command[0]

        executor.remove_node(gait)
        drive_for(0.20, moving)
        self.assertEqual(driver._mock.last_stop_reason, "joint_targets_timeout")
        self.assertEqual(driver._mock.stop_count, 1)
        command_count = driver._mock.command_count

        published_positions = set()
        for target in targets:
            self.assertEqual(tuple(target.joint_names), JOINT_NAMES)
            self.assertEqual(len(target.points), 1)
            positions = tuple(target.points[0].positions)
            self.assertEqual(len(positions), len(JOINT_NAMES))
            self.assertTrue(all(isfinite(position) for position in positions))
            published_positions.add(positions)
        self.assertIn(commanded_positions, published_positions)

        target_count = len(targets)
        executor.add_node(gait)
        drive_for(0.13, stopped)
        drive_for(0.40, moving)
        self.assertGreaterEqual(len(targets) - target_count, 3)
        self.assertEqual(driver._mock.command_count, command_count)
        self.assertEqual(driver._mock.stop_count, 1)
