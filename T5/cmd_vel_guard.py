"""Forward Nav2 commands only while the simulation and sensor data are current."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class CommandGuard(Node):
    def __init__(self):
        super().__init__('t5_cmd_vel_guard', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.command = None
        self.command_received = 0.0
        self.scan_stamp = None
        self.odom_stamp = None
        self.last_sim_time = 0.0
        self.clock_advanced = None
        self.forwarding = False
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 1)
        self.create_subscription(Twist, '/t5/cmd_vel_unchecked', self.on_command, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_command(self, msg):
        values = (msg.linear.x, msg.linear.y, msg.linear.z,
                  msg.angular.x, msg.angular.y, msg.angular.z)
        self.command = msg if all(math.isfinite(value) for value in values) else None
        self.command_received = time.monotonic()

    def on_scan(self, msg):
        if msg.ranges and math.isfinite(msg.angle_increment) and msg.angle_increment > 0:
            self.scan_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_odom(self, msg):
        if msg.header.frame_id == 'odom' and msg.child_frame_id == 'trunk':
            self.odom_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def tick(self):
        wall_time = time.monotonic()
        sim_time = self.get_clock().now().nanoseconds * 1e-9
        if sim_time < self.last_sim_time:
            self.scan_stamp = self.odom_stamp = self.clock_advanced = None
            self.command = None
        elif sim_time > self.last_sim_time:
            self.clock_advanced = wall_time
        self.last_sim_time = sim_time

        reason = None
        if self.clock_advanced is None or wall_time - self.clock_advanced > 2.0:
            reason = '/clock stopped'
        elif self.scan_stamp is None or not -0.05 <= sim_time - self.scan_stamp <= 0.5:
            reason = '/scan is stale'
        elif self.odom_stamp is None or not -0.05 <= sim_time - self.odom_stamp <= 0.25:
            reason = '/odom is stale'
        elif self.command is None or wall_time - self.command_received > 0.5:
            reason = 'no recent Nav2 command'

        if reason is not None:
            if self.forwarding:
                self.get_logger().warning(f'Stopping: {reason}')
            self.forwarding = False
            self.command = None
            self.publisher.publish(Twist())
        else:
            self.forwarding = True
            self.publisher.publish(self.command)


def main():
    rclpy.init()
    node = CommandGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
