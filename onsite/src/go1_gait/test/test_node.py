import math
import os
import time
import unittest

RUN_ROS_TESTS = os.environ.get('GO1_GAIT_REQUIRE_ROS') == '1'

if RUN_ROS_TESTS:
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, JointState
    from trajectory_msgs.msg import JointTrajectory
    from go1_gait.node import GaitNode


JOINT_NAMES = tuple(
    f'{leg}_{joint}_joint'
    for leg in ('FR', 'FL', 'RR', 'RL')
    for joint in ('hip', 'thigh', 'calf')
)
POSITIONS = [0.1, 0.8, -1.5, -0.1, 0.8, -1.5, 0.1, 1.0, -1.5, -0.1, 1.0, -1.5]
NANOSECONDS = 1_000_000_000
TEST_TOPICS = ('/joint_states', '/imu/data', '/cmd_vel', '/go1/joint_targets')


def qos(reliability):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        reliability=reliability,
        durability=DurabilityPolicy.VOLATILE,
    )


@unittest.skipUnless(RUN_ROS_TESTS, 'run the isolated ROS 2 suite via colcon test')
class GaitNodeTest(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.environ.get('ROS_LOCALHOST_ONLY'), '1')
        self.prefix = f'/go1_gait_test_{os.getpid()}'
        remaps = ['--ros-args']
        for topic in TEST_TOPICS:
            remaps.extend(['-r', f'{topic}:={self.prefix}{topic}'])
        context = Context()
        rclpy.init(args=remaps, context=context)
        self.addCleanup(context.try_shutdown)

        gait = GaitNode(context=context)
        self.addCleanup(gait.destroy_node)
        self.peer = rclpy.create_node('gait_test_peer', context=context)
        self.addCleanup(self.peer.destroy_node)
        self.executor = SingleThreadedExecutor(context=context)
        self.addCleanup(self.executor.shutdown)
        self.executor.add_node(gait)
        self.executor.add_node(self.peer)

        best_effort = qos(ReliabilityPolicy.BEST_EFFORT)
        reliable = qos(ReliabilityPolicy.RELIABLE)
        self.joints = self.peer.create_publisher(JointState, '/joint_states', best_effort)
        self.imu = self.peer.create_publisher(Imu, '/imu/data', best_effort)
        self.command = self.peer.create_publisher(Twist, '/cmd_vel', reliable)
        self.targets = []
        self.telemetry_stamps = set()
        self.peer.create_subscription(
            JointTrajectory, '/go1/joint_targets', self.targets.append, best_effort
        )

        connected = (
            self.joints.get_subscription_count,
            self.imu.get_subscription_count,
            self.command.get_subscription_count,
            lambda: self.peer.count_publishers(f'{self.prefix}/go1/joint_targets'),
        )
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if all(count() for count in connected):
                break
            self.executor.spin_once(timeout_sec=0.05)
        else:
            self.fail('Timed out waiting for the gait node to match all four ROS topics')

    def drive(self, duration, *, imu=True, cmd=(0.25, -0.3), imu_stamp_offset_ns=0, imu_gyro_x=0.0):
        joints = JointState(name=list(JOINT_NAMES), position=POSITIONS, velocity=[0.0] * 12)
        orientation = Imu()
        orientation.header.frame_id = 'imu_link'
        orientation.orientation.w = 1.0
        orientation.angular_velocity.x = imu_gyro_x
        command = Twist()
        if cmd is not None:
            command.linear.x, command.angular.z = cmd

        started = time.monotonic()
        deadline = started + duration
        next_telemetry = next_command = started
        while (now := time.monotonic()) < deadline:
            if now >= next_telemetry:
                stamp_ns = self.peer.get_clock().now().nanoseconds - 20_000_000
                joints.header.stamp.sec, joints.header.stamp.nanosec = divmod(stamp_ns, NANOSECONDS)
                self.joints.publish(joints)
                self.telemetry_stamps.add(stamp_ns)
                if imu:
                    imu_stamp_ns = stamp_ns + imu_stamp_offset_ns
                    orientation.header.stamp.sec, orientation.header.stamp.nanosec = divmod(
                        imu_stamp_ns, NANOSECONDS
                    )
                    self.imu.publish(orientation)
                    self.telemetry_stamps.add(imu_stamp_ns)
                next_telemetry = now + 0.02
            if cmd is not None and now >= next_command:
                self.command.publish(command)
                next_command = now + 0.05

            wake = min(deadline, next_telemetry, deadline if cmd is None else next_command)
            self.executor.spin_once(timeout_sec=max(0.0, wake - time.monotonic()))

    def assert_active(self):
        before = len(self.targets)
        self.drive(0.35)
        self.assertGreaterEqual(len(self.targets) - before, 3)

    def assert_silent(self, **streams):
        before = len(self.targets)
        self.drive(0.12, **streams)
        self.assertEqual(len(self.targets), before)

    def test_requires_matching_telemetry_and_publishes_trajectory(self):
        subscriptions = self.peer.get_subscriptions_info_by_topic
        publishers = self.peer.get_publishers_info_by_topic
        for topic, endpoints, reliability in (
            ('/joint_states', subscriptions, ReliabilityPolicy.BEST_EFFORT),
            ('/imu/data', subscriptions, ReliabilityPolicy.BEST_EFFORT),
            ('/cmd_vel', subscriptions, ReliabilityPolicy.RELIABLE),
            ('/go1/joint_targets', publishers, ReliabilityPolicy.BEST_EFFORT),
        ):
            with self.subTest(topic=topic):
                profiles = [
                    endpoint.qos_profile for endpoint in endpoints(f'{self.prefix}{topic}')
                    if endpoint.node_name == 'go1_gait'
                ]
                self.assertEqual(len(profiles), 1)
                self.assertEqual(profiles[0].reliability, reliability)
                self.assertEqual(profiles[0].durability, DurabilityPolicy.VOLATILE)

        self.drive(0.2, imu_stamp_offset_ns=-1)
        self.assertEqual(self.targets, [])
        self.drive(0.2, imu_gyro_x=math.nan)
        self.assertEqual(self.targets, [])

        started = self.peer.get_clock().now().nanoseconds
        self.assert_active()
        finished = self.peer.get_clock().now().nanoseconds
        previous = started
        for target in self.targets:
            stamp = target.header.stamp
            stamp_ns = stamp.sec * NANOSECONDS + stamp.nanosec
            self.assertLess(previous, stamp_ns)
            self.assertLessEqual(stamp_ns, finished)
            self.assertNotIn(stamp_ns, self.telemetry_stamps)
            previous = stamp_ns
            self.assertEqual(target.header.frame_id, '')
            self.assertEqual(tuple(target.joint_names), JOINT_NAMES)
            self.assertEqual(len(target.points), 1)
            point = target.points[0]
            self.assertEqual(len(point.positions), 12)
            self.assertTrue(all(math.isfinite(angle) for angle in point.positions))
            self.assertEqual((point.time_from_start.sec, point.time_from_start.nanosec), (0, 0))
            self.assertEqual(list(point.velocities), [])
            self.assertEqual(list(point.accelerations), [])
            self.assertEqual(list(point.effort), [])

    def test_imu_loss_stops_targets_while_joints_and_twist_continue(self):
        self.assert_active()
        self.drive(0.16, imu=False)
        self.assert_silent(imu=False)
        self.assert_active()

    def test_twist_loss_stops_targets_while_paired_telemetry_continues(self):
        self.assert_active()
        self.drive(0.32, cmd=None)
        self.assert_silent(cmd=None)
        self.assert_active()

    def test_zero_twist_stops_targets_while_paired_telemetry_continues(self):
        self.assert_active()
        zero = (0.0, 0.0)
        self.drive(0.06, cmd=zero)
        self.assert_silent(cmd=zero)
        self.assert_active()


if __name__ == '__main__':
    unittest.main()
