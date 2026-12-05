#!/usr/bin/env python3
"""T4 ROS adapter. Inputs only /imu/data, /scan, /clock."""
from collections import deque
import math
import os
import numpy as np
import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.exceptions import ParameterUninitializedException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from builtin_interfaces.msg import Time
from sensor_msgs.msg import Imu, LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from std_msgs.msg import String
from rcl_interfaces.msg import ParameterDescriptor
from scipy.spatial.transform import Rotation
from core import Attitudes, Estimator, MAX_CORRECTION_AGE_S, project


MAX_IMU_AGE_S = .1


def seconds(stamp):
    return (stamp.sec*1_000_000_000+stamp.nanosec)*1e-9


def time_msg(stamp):
    sec, nanosec = divmod(round(stamp*1_000_000_000), 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


class T4(Node):
    def __init__(self, *, onsite=False):
        overrides = [] if onsite else [Parameter('use_sim_time', value=True)]
        super().__init__('t4_odometry', parameter_overrides=overrides)
        if onsite and self.get_parameter('use_sim_time').value:
            raise ValueError('Onsite odometry requires use_sim_time:=false')
        default_offset = Parameter.Type.DOUBLE_ARRAY if onsite else [.22, 0., .11]
        self.declare_parameter('laser_offset', default_offset, ParameterDescriptor(read_only=onsite))
        try:
            self.offset = np.array(self.get_parameter('laser_offset').value)
        except ParameterUninitializedException as error:
            raise ValueError('Onsite odometry requires the measured laser_offset:=[x,y,z]') from error
        if self.offset.shape != (3,) or not np.isfinite(self.offset).all():
            raise ValueError('laser_offset must contain three finite values')
        self.reset()
        self.pub = self.create_publisher(Odometry, '/odom', 20)
        self.correction = self.create_publisher(Time, '/t4/last_correction', 20)
        self.tf = TransformBroadcaster(self)
        if onsite:
            self.static_tf = StaticTransformBroadcaster(self)
            mount = TransformStamped()
            mount.header.stamp = self.get_clock().now().to_msg()
            mount.header.frame_id, mount.child_frame_id = 'trunk', 'base_scan'
            mount.transform.translation.x, mount.transform.translation.y, mount.transform.translation.z = map(float, self.offset)
            mount.transform.rotation.w = 1.0
            self.static_tf.sendTransform(mount)
        self.diag = self.create_publisher(String, '/t4/status', 10)
        self.create_subscription(Imu, '/imu/data', self.imu, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan, qos_profile_sensor_data)
        self.clock_jump = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=False),
            post_callback=lambda _: self.reset(),
        )
        self.create_timer(.02, self.publish)
        self.create_timer(1., self.status)
        source = 'system time' if onsite else 'simulation time from /clock'
        self.get_logger().info(f'T4: lidar + IMU; output timer 50 Hz using {source}')

    def reset(self):
        self.attitudes, self.estimator = Attitudes(), Estimator()
        self.pending = deque(maxlen=8)
        self.last_published = None
        self.last_scan = None
        self.reason = 'waiting_for_sensors'
        self.rmse = 0.1

    def imu(self, msg):
        stamp = seconds(msg.header.stamp)
        if msg.header.frame_id.lstrip('/') != 'imu_link' or msg.orientation_covariance[0] < 0:
            self.reason = 'unsupported_imu_frame_or_orientation'
            return
        q = msg.orientation
        w = msg.angular_velocity
        angular = np.nan_to_num([w.x,w.y,w.z], nan=0., posinf=0., neginf=0.)
        self.attitudes.add(stamp, [q.x,q.y,q.z,q.w], angular)

    def scan(self, msg):
        if msg.header.frame_id.lstrip('/') != 'base_scan':
            self.reason = 'unsupported_laser_frame'
            return
        stamp = seconds(msg.header.stamp)
        if self.last_scan is not None and stamp <= self.last_scan:
            return
        if not np.isfinite([msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max]).all():
            return
        if msg.angle_increment <= 0 or not 0 <= msg.range_min < msg.range_max:
            return
        self.last_scan = stamp
        self.pending.append(msg)

    def process(self, stamp_limit):
        while self.pending:
            msg = self.pending[0]
            stamp = seconds(msg.header.stamp)
            if stamp > stamp_limit:
                return  # Wait for a nonfuture IMU sample that brackets this scan.
            self.pending.popleft()
            attitude = self.attitudes.at(stamp)
            if attitude is None:
                self.reason = 'missing_synchronized_imu'
                continue
            points, indices, yaw = project(msg.ranges, msg.angle_min, msg.angle_increment,
                msg.range_min, msg.range_max, attitude, self.offset)
            result = self.estimator.update(points, indices, yaw, stamp)
            self.reason = result.reason
            if result.accepted:
                self.rmse = result.rmse

    def estimate_is_fresh(self, now, imu_stamp):
        return (
            self.estimator.last_stamp is not None
            and 0.0 <= now - self.estimator.last_stamp <= MAX_CORRECTION_AGE_S
            and 0.0 <= now - imu_stamp <= MAX_IMU_AGE_S
        )

    def publish(self):
        now = self.get_clock().now().nanoseconds*1e-9
        sample = self.attitudes.latest_before(now)
        if now <= 0 or sample is None:
            return
        stamp, q, angular = sample
        self.process(stamp)
        if not self.estimate_is_fresh(now, stamp):
            return
        if self.last_published is not None and stamp <= self.last_published:
            return
        self.last_published = stamp
        correction_stamp = self.estimator.last_stamp
        position = self.estimator.position + (stamp-correction_stamp)*self.estimator.velocity
        odom = Odometry()
        odom.header.stamp = time_msg(stamp)
        odom.header.frame_id, odom.child_frame_id = 'odom', 'trunk'
        odom.pose.pose.position.x, odom.pose.pose.position.y = map(float, position)
        o = odom.pose.pose.orientation
        o.x,o.y,o.z,o.w = map(float,q)
        uncertainty = max(.0001, self.rmse**2)
        for idx,val in zip([0,7,14,21,28,35],[uncertainty,uncertainty,1.,.005,.005,.005]):
            odom.pose.covariance[idx] = val
        v = Rotation.from_quat(q).inv().apply([*self.estimator.velocity, 0.])
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = map(float, v)
        odom.twist.twist.angular.x, odom.twist.twist.angular.y, odom.twist.twist.angular.z = map(float, angular)
        for idx in [0,7,14,21,28,35]:
            odom.twist.covariance[idx] = .05
        tf = TransformStamped()
        tf.header, tf.child_frame_id = odom.header, odom.child_frame_id
        tf.transform.translation.x = odom.pose.pose.position.x
        tf.transform.translation.y = odom.pose.pose.position.y
        tf.transform.rotation = o
        self.correction.publish(time_msg(correction_stamp))
        self.pub.publish(odom)
        self.tf.sendTransform(tf)

    def status(self):
        msg = String()
        now = self.get_clock().now().nanoseconds * 1e-9
        sample = self.attitudes.latest_before(now)
        msg.data = self.reason
        if self.estimator.last_stamp is not None and (sample is None or not self.estimate_is_fresh(now, sample[0])):
            msg.data = 'stale_odometry'
        self.diag.publish(msg)
        if msg.data not in ('tracking', 'initialized'):
            self.get_logger().warning(msg.data)


def main(*, onsite=None):
    if onsite is None:
        onsite = os.environ.get('ROBOHACK_ONSITE') == '1'
    rclpy.init()
    node = None
    try:
        node = T4(onsite=onsite)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
