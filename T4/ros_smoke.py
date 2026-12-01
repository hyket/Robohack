#!/usr/bin/env python3
"""Synthetic ROS contract test, use a dedicated ROS_DOMAIN_ID (e.g. 217)."""
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from core import MAX_CORRECTION_AGE_S
from node import T4, seconds
from tf_receive import body_transforms


def main():
    rclpy.init(); sut=T4(); driver=Node('t4_test_driver')
    ex=SingleThreadedExecutor(); ex.add_node(sut); ex.add_node(driver)
    clock=driver.create_publisher(Clock,'/clock',10)
    imu=driver.create_publisher(Imu,'/imu/data',qos_profile_sensor_data)
    scan=driver.create_publisher(LaserScan,'/scan',qos_profile_sensor_data)
    od=[]; transforms={}; corrections=[]
    driver.create_subscription(Odometry,'/odom',od.append,100)
    driver.create_subscription(Time, '/t4/last_correction', lambda m: corrections.append(seconds(m)), 100)
    def tf_cb(serialized):
        for tf in body_transforms(serialized):
            if tf.header.frame_id=='odom' and tf.child_frame_id=='trunk':
                transforms[seconds(tf.header.stamp)]=tf
    driver.create_subscription(TFMessage,'/tf',tf_cb,100,raw=True)
    def pump(duration):
        end=time.monotonic()+duration
        while time.monotonic()<end: ex.spin_once(timeout_sec=.001)
    angles = -math.pi+np.arange(720)*2*math.pi/720
    x, y = np.cos(angles), np.sin(angles)

    def time_msg(ns):
        sec, nanosec = divmod(ns, 1_000_000_000)
        return Time(sec=sec, nanosec=nanosec)

    def tick(i, valid_scan):
        ns = (i+1)*20_000_000
        past = time_msg(ns-5_000_000)
        for stamp, future in ((past, False), (time_msg(ns+5_000_000), True)):
            m = Imu()
            m.header.stamp, m.header.frame_id = stamp, 'imu_link'
            m.orientation.w = .8 if future else 1.
            m.orientation.z = .6 if future else 0.
            m.angular_velocity.z = .9 if future else 0.
            imu.publish(m)
        if i%3 == 0:
            s = LaserScan()
            s.header.stamp, s.header.frame_id = past, 'base_scan'
            s.angle_min, s.angle_increment = -math.pi, 2*math.pi/720
            s.range_min, s.range_max = .12, 20.
            displacement = .2*seconds(past)
            with np.errstate(divide='ignore'):
                ranges = np.minimum(np.where(x > 0, (3.78-displacement)/x, (-3.22-displacement)/x),
                                    np.where(y > 0, 3/y, -3/y))
            s.ranges = ranges.tolist() if valid_scan else [math.inf]*len(ranges)
            scan.publish(s)
        pump(.006)
        assert sut.attitudes.samples[-1][0] > seconds(time_msg(ns))
        clock.publish(Clock(clock=time_msg(ns)))
        pump(.014)

    try:
        pump(1.)
        for i in range(250):
            tick(i, valid_scan=True)
        last_correction = sut.estimator.last_stamp
        assert last_correction == seconds(time_msg(4_995_000_000)), last_correction
        # Raw scans keep arriving but no subsequent scan can correct the estimate.
        for i in range(250, 285):
            tick(i, valid_scan=False)
        assert sut.last_scan > last_correction+.5
        assert sut.reason == 'invalid_scan'
        assert sut.estimator.last_stamp == last_correction
        assert not sut.estimate_is_fresh(5.7, sut.attitudes.latest_before(5.7)[0])
        pump(.2)
        assert len(od)>80, f'Only {len(od)} odometry messages'
        assert len(od) == len(transforms) == len(corrections)
        stamps=np.array([seconds(o.header.stamp) for o in od])
        assert np.all(np.diff(stamps)>0)
        hz=(len(stamps)-1)/(stamps[-1]-stamps[0]); assert hz>=20,hz
        assert stamps[-1] > last_correction+.1
        assert stamps[-1]-last_correction <= MAX_CORRECTION_AGE_S
        assert all(c == last_correction for c, t in zip(corrections, stamps) if t > last_correction)
        assert od[-1].pose.pose.position.x > .2*(last_correction-stamps[0])+.015
        for o, correction_stamp in zip(od, corrections):
            assert o.header.frame_id=='odom' and o.child_frame_id=='trunk'
            stamp = seconds(o.header.stamp)
            assert round(stamp*1_000_000_000) % 20_000_000 == 15_000_000
            assert 0. <= stamp-correction_stamp <= MAX_CORRECTION_AGE_S
            tf=transforms[stamp]
            assert tf.transform.rotation==o.pose.pose.orientation
            assert tf.transform.translation.x==o.pose.pose.position.x
            assert tf.transform.translation.y==o.pose.pose.position.y
            assert tf.transform.translation.z==o.pose.pose.position.z
            q=o.pose.pose.orientation
            assert (q.x, q.y, q.z, q.w) == (0., 0., 0., 1.)
            assert o.twist.twist.angular.z == 0.
        print(f'PASS: {len(od)} pairs at {hz:.2f} Hz sim time with future IMU and unchanged correction through rejected scans')
    finally:
        ex.shutdown(); sut.destroy_node(); driver.destroy_node(); rclpy.try_shutdown()

if __name__=='__main__': main()
