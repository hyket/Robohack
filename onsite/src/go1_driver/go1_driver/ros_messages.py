from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState

from .telemetry import JOINT_NAMES, TelemetrySample


def telemetry_messages(sample: TelemetrySample) -> tuple[JointState, Imu]:
    frame = sample.frame
    stamp = Time(nanoseconds=sample.stamp_ns).to_msg()
    joints = JointState()
    joints.header.stamp = stamp
    joints.name = list(JOINT_NAMES)
    joints.position = list(frame.position_rad)
    joints.velocity = list(frame.velocity_rad_s)

    imu = Imu()
    imu.header.stamp = stamp
    imu.header.frame_id = "imu_link"
    if sample.orientation_xyzw is None:
        imu.orientation_covariance[0] = -1.0
    else:
        imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = (
            sample.orientation_xyzw
        )
    if frame.gyro_rad_s is None:
        imu.angular_velocity_covariance[0] = -1.0
    else:
        imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = frame.gyro_rad_s
    if frame.accel_m_s2 is None:
        imu.linear_acceleration_covariance[0] = -1.0
    else:
        imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z = (
            frame.accel_m_s2
        )
    return joints, imu
