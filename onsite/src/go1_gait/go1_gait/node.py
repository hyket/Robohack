#!/usr/bin/env python3
"""Publish B.R.U.T. joint targets from live Go1 telemetry."""

from functools import partial

from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py import message_to_ordereddict, set_message_fields
from sensor_msgs.msg import Imu, JointState
from trajectory_msgs.msg import JointTrajectory

from go1_gait.core import (
    CMD_VEL, IMU, JOINT_STATES, JOINT_TARGETS, NS_PER_SECOND, PERIOD_NS,
    Gait, load_policy, target_message,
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
        self.create_subscription(JointState, JOINT_STATES, partial(self.receive, JOINT_STATES), best_effort)
        self.create_subscription(Imu, IMU, partial(self.receive, IMU), best_effort)
        self.create_subscription(Twist, CMD_VEL, partial(self.receive, CMD_VEL), reliable)
        self.create_timer(PERIOD_NS / NS_PER_SECOND, self.compute_target, clock=self.steady_clock)

    def now(self):
        return self.system_clock.now().nanoseconds, self.steady_clock.now().nanoseconds

    def receive(self, topic, message):
        ros_ns, steady_ns = self.now()
        self.gait.receive(topic, message_to_ordereddict(message), ros_ns, steady_ns)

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
            message = JointTrajectory()
            set_message_fields(message, target_message(ros_ns, positions))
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
