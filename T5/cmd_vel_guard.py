"""Forward Nav2 commands only while the simulation and sensor data are current."""
import math
import os
import time

import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType, JumpThreshold
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class CommandGuard(Node):
    def __init__(self, *, onsite=False):
        overrides = [] if onsite else [Parameter('use_sim_time', value=True)]
        super().__init__('t5_cmd_vel_guard', parameter_overrides=overrides)
        self.onsite = onsite
        self.command = None
        self.source_received = None
        self.source_stamp = None
        self.correction_stamp = None
        self.scan_stamp = None
        self.odom_stamp = None
        self.last_sim_time = 0.0
        self.last_invalidated_stamp = 0.0
        self.clock_advanced = None
        self.forwarding = False
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(Twist, '/cmd_vel_nav', self.on_source, 1)
        if not onsite:
            self.create_subscription(Twist, '/t5/cmd_vel_unchecked', self.on_command, 1)
        self.create_subscription(Time, '/t4/last_correction', self.on_correction, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.clock_jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.on_clock_jump,
        )
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def valid_command(msg):
        return all(math.isfinite(value) for value in (
            msg.linear.x, msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y, msg.angular.z,
        ))

    def on_source(self, msg):
        stamp = self.now()
        if not self.valid_command(msg):
            self.invalidate_source(stamp)
            return
        if stamp > 0 and (
            self.source_stamp is None or stamp > self.source_stamp
        ) and stamp > self.last_invalidated_stamp:
            self.source_stamp = stamp
            self.source_received = time.monotonic()
            if self.onsite:
                self.on_command(msg)

    def on_command(self, msg):
        self.command = msg if self.source_stamp is not None and self.valid_command(msg) else None

    def on_correction(self, msg):
        self.correction_stamp = msg.sec + msg.nanosec * 1e-9

    def invalidate_source(self, stamp):
        self.source_stamp = self.source_received = self.command = None
        self.last_invalidated_stamp = stamp

    def on_clock_jump(self, _jump):
        self.last_sim_time = 0.0
        self.scan_stamp = self.odom_stamp = self.correction_stamp = self.clock_advanced = None
        self.invalidate_source(0.0)

    def on_scan(self, msg):
        if msg.ranges and math.isfinite(msg.angle_increment) and msg.angle_increment > 0:
            self.scan_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_odom(self, msg):
        if msg.header.frame_id == 'odom' and msg.child_frame_id == 'trunk':
            self.odom_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def tick(self):
        wall_time = time.monotonic()
        sim_time = self.now()
        if sim_time < self.last_sim_time:
            self.scan_stamp = self.odom_stamp = self.correction_stamp = self.clock_advanced = None
            self.invalidate_source(sim_time)
        elif sim_time > self.last_sim_time:
            self.clock_advanced = wall_time
        self.last_sim_time = sim_time

        reason = None
        if self.clock_advanced is None or wall_time - self.clock_advanced > 0.5:
            reason = 'ROS clock stopped' if self.onsite else '/clock stopped'
            self.invalidate_source(sim_time)
        elif self.scan_stamp is None or not -0.05 <= sim_time - self.scan_stamp <= 0.5:
            reason = '/scan is stale'
        elif self.odom_stamp is None or not -0.05 <= sim_time - self.odom_stamp <= 0.25:
            reason = '/odom is stale'
        elif self.correction_stamp is None or not -0.05 <= sim_time - self.correction_stamp <= 0.25:
            reason = 'last odometry correction is stale'
        elif self.source_stamp is None or sim_time - self.source_stamp > 0.5 or (
            wall_time - self.source_received > 0.5
        ):
            reason = 'no recent Nav2 command'
            self.invalidate_source(sim_time)
        elif self.command is None:
            reason = 'no smoothed command after recent Nav2 input'

        if reason is not None:
            if self.forwarding:
                self.get_logger().warning(f'Stopping: {reason}')
            self.forwarding = False
            self.command = None
            self.publisher.publish(Twist())
        else:
            self.forwarding = True
            self.publisher.publish(self.command)


def main(*, onsite=None):
    if onsite is None:
        onsite = os.environ.get('ROBOHACK_ONSITE') == '1'
    rclpy.init()
    node = CommandGuard(onsite=onsite)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if rclpy.ok():
                node.publisher.publish(Twist())
        except rclpy_implementation.RCLError:
            if rclpy.ok():
                raise
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
