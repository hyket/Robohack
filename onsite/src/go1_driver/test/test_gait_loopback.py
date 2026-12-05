from dataclasses import replace
from importlib.util import find_spec
from time import monotonic
import unittest

from go1_driver.mock_sdk import MockSdk
from go1_driver.telemetry import JOINT_NAMES


def _header(message):
    header = message.header
    return {
        "stamp": {"sec": header.stamp.sec, "nanosec": header.stamp.nanosec},
        "frame_id": header.frame_id,
    }


def _axis_values(vector):
    return {"x": vector.x, "y": vector.y, "z": vector.z}


@unittest.skipUnless(find_spec("rclpy") and find_spec("go1_gait"), "requires ROS 2 Humble and go1_gait")
class TestGaitLoopback(unittest.TestCase):
    def test_gait_targets_reach_the_driver_and_loss_latches_the_mock_stop(self):
        import rclpy
        from geometry_msgs.msg import Twist
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Imu, JointState
        from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

        from go1_driver.node import Go1Driver
        from go1_gait.core import CMD_VEL, IMU, JOINT_STATES, Gait
        from go1_gait.replay import CHECKPOINT, target_event
        from T3.policy import NEUTRAL, WalkTheseWays

        gait = Gait(WalkTheseWays(CHECKPOINT))
        source = MockSdk()

        def stationary_frame():
            return replace(
                source.read_frame(), position_rad=tuple(map(float, NEUTRAL)),
                velocity_rad_s=(0.0,) * 12, orientation_wxyz=(1.0, 0.0, 0.0, 0.0),
            )

        rclpy.init(args=["--ros-args", "-p", "mode:=lowlevel"])
        self.addCleanup(rclpy.try_shutdown)
        driver = Go1Driver(stationary_frame)
        self.addCleanup(driver.destroy_node)
        probe = Node("go1_gait_loopback", use_global_arguments=False)
        self.addCleanup(probe.destroy_node)

        def receive(topic, fields):
            gait.receive(topic, fields, probe.get_clock().now().nanoseconds)

        def receive_joints(message):
            receive(JOINT_STATES, {
                "header": _header(message), "name": message.name,
                "position": list(map(float, message.position)),
                "velocity": list(map(float, message.velocity)),
            })

        def receive_imu(message):
            receive(IMU, {
                "header": _header(message),
                "orientation": {**_axis_values(message.orientation), "w": message.orientation.w},
                "orientation_covariance": list(map(float, message.orientation_covariance)),
            })

        def receive_velocity(message):
            receive(CMD_VEL, {
                "linear": _axis_values(message.linear), "angular": _axis_values(message.angular),
            })

        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        probe.create_subscription(JointState, JOINT_STATES, receive_joints, qos)
        probe.create_subscription(Imu, IMU, receive_imu, qos)
        probe.create_subscription(Twist, CMD_VEL, receive_velocity, 1)
        velocity_pub = probe.create_publisher(Twist, CMD_VEL, 1)
        targets_pub = probe.create_publisher(JointTrajectory, "/go1/joint_targets", qos)
        executor = SingleThreadedExecutor()
        self.addCleanup(executor.shutdown)
        executor.add_node(driver)
        executor.add_node(probe)

        discovery_deadline = monotonic() + 4
        while monotonic() < discovery_deadline and (
            velocity_pub.get_subscription_count() < 2
            or targets_pub.get_subscription_count() < 1
            or gait.observation is None
        ):
            executor.spin_once(timeout_sec=0.01)
        self.assertGreaterEqual(velocity_pub.get_subscription_count(), 2)
        self.assertGreaterEqual(targets_pub.get_subscription_count(), 1)
        self.assertIsNotNone(gait.observation)

        published = set()

        def run_for(seconds, velocity, publish_targets):
            next_velocity = next_inference = monotonic()
            deadline = next_velocity + seconds
            while (now := monotonic()) < deadline:
                if now >= next_velocity:
                    velocity_pub.publish(velocity)
                    next_velocity = now + 0.05
                if publish_targets and now >= next_inference:
                    tick = probe.get_clock().now()
                    angles = gait.tick(tick.nanoseconds)
                    if angles is not None:
                        fields = target_event(tick.nanoseconds, angles)["message"]
                        self.assertEqual(tuple(fields["joint_names"]), JOINT_NAMES)
                        target = JointTrajectory(joint_names=fields["joint_names"])
                        stamp = fields["header"]["stamp"]
                        target.header.stamp.sec = stamp["sec"]
                        target.header.stamp.nanosec = stamp["nanosec"]
                        target.points = [JointTrajectoryPoint(positions=fields["points"][0]["positions"])]
                        targets_pub.publish(target)
                        published.add(tuple(angles))
                    next_inference = now + 0.02
                executor.spin_once(timeout_sec=0.005)

        moving = Twist()
        moving.linear.x = 0.25
        run_for(0.06, Twist(), publish_targets=False)
        run_for(0.30, moving, publish_targets=True)
        self.assertGreaterEqual(len(published), 3)
        self.assertGreaterEqual(driver._mock.command_count, 3)
        self.assertIn(driver._mock.last_command[0], published)

        run_for(0.18, moving, publish_targets=False)
        self.assertEqual(driver._mock.last_stop_reason, "joint_targets_timeout")
        command_count = driver._mock.command_count
        run_for(0.06, Twist(), publish_targets=False)
        run_for(0.16, moving, publish_targets=True)
        self.assertEqual(driver._mock.command_count, command_count)
        self.assertEqual(driver._mock.stop_count, 1)
