#!/usr/bin/env python3
"""Publish B.R.U.T. joint targets from live Go1 telemetry."""

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from go1_gait.core import PERIOD_NS, Gait, load_policy
from go1_gait.inputs import (
    CMD_VEL, IMU, JOINT_NAMES, JOINT_STATES, JOINT_TARGETS, NS_PER_SECOND,
    read_joints, read_orientation, read_velocity, stamp_ns,
)


def latest(reliability):
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=1,
        durability=DurabilityPolicy.VOLATILE,
        reliability=reliability,
    )


class GaitNode(Node):
    def __init__(self, *, context=None):
        super().__init__('go1_gait', context=context)
        self.gait = Gait(load_policy())
        self.system_clock = Clock(clock_type=ClockType.SYSTEM_TIME)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        best_effort = latest(ReliabilityPolicy.BEST_EFFORT)
        reliable = latest(ReliabilityPolicy.RELIABLE)

        self.targets = self.create_publisher(JointTrajectory, JOINT_TARGETS, best_effort)
        self.create_subscription(JointState, JOINT_STATES, self.on_joints, best_effort)
        self.create_subscription(Imu, IMU, self.on_imu, best_effort)
        self.create_subscription(Twist, CMD_VEL, self.on_velocity, reliable)
        self.create_timer(PERIOD_NS / NS_PER_SECOND, self.compute_target, clock=self.steady_clock)

    def now(self):
        return self.system_clock.now().nanoseconds, self.steady_clock.now().nanoseconds

    def on_joints(self, message):
        now = self.now()
        try:
            stamp = stamp_ns(message.header.stamp.sec, message.header.stamp.nanosec)
            joints = read_joints(message.name, message.position, message.velocity,
                                 message.header.frame_id, message.effort)
        except ValueError:
            self.gait.ready(*now)
            return
        self.gait.receive_joints(stamp, joints, *now)

    def on_imu(self, message):
        now = self.now()
        q, gyro, accel = message.orientation, message.angular_velocity, message.linear_acceleration
        try:
            stamp = stamp_ns(message.header.stamp.sec, message.header.stamp.nanosec)
            orientation = read_orientation(
                message.header.frame_id, (q.w, q.x, q.y, q.z), message.orientation_covariance,
                angular_velocity=(gyro.x, gyro.y, gyro.z), linear_acceleration=(accel.x, accel.y, accel.z),
                angular_velocity_covariance=message.angular_velocity_covariance,
                linear_acceleration_covariance=message.linear_acceleration_covariance,
            )
        except ValueError:
            self.gait.ready(*now)
            return
        self.gait.receive_imu(stamp, orientation, *now)

    def on_velocity(self, message):
        now = self.now()
        linear, angular = message.linear, message.angular
        try:
            velocity = read_velocity((linear.x, linear.y, linear.z), (angular.x, angular.y, angular.z))
        except ValueError:
            self.gait.ready(*now)
            return
        self.gait.receive_velocity(velocity, *now)

    def compute_target(self):
        try:
            positions = self.gait.tick(*self.now())
        except (ValueError, OverflowError, TypeError) as error:
            self.get_logger().error(f'B.R.U.T. inference failed: {error}', throttle_duration_sec=5.0)
            return
        if positions is None:
            return

        ros_ns, steady_ns = self.now()
        if self.gait.ready(ros_ns, steady_ns):
            message = JointTrajectory(joint_names=list(JOINT_NAMES))
            message.header.stamp = Time(nanoseconds=ros_ns).to_msg()
            message.points = [JointTrajectoryPoint(positions=positions)]
            self.targets.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = GaitNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
