import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState

from .mock_sdk import MockSdk
from .telemetry import JOINT_NAMES, TelemetryReader


class Go1Driver(Node):
    def __init__(self, read_frame):
        super().__init__("go1_driver")
        mode = self.declare_parameter(
            "mode", "read_only", descriptor=ParameterDescriptor(read_only=True)
        ).value
        if mode != "read_only":
            self.destroy_node()
            raise ValueError(f"Unsupported mode {mode!r}. Available mode: read_only.")

        self._reader = TelemetryReader(read_frame, lambda: self.get_clock().now().nanoseconds)
        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._joint_pub = self.create_publisher(JointState, "/joint_states", qos)
        self._imu_pub = self.create_publisher(Imu, "/imu/data", qos)
        self.create_timer(0.02, self._publish_frame, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def _publish_frame(self):
        sample = self._reader.read()
        if sample is None:
            return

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

        self._joint_pub.publish(joints)
        self._imu_pub.publish(imu)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Go1Driver(MockSdk().read_frame)
        node.get_logger().info("read_only: publishing test telemetry from mock SDK at 50 Hz")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as error:
        get_logger("go1_driver").error(str(error))
        return 2
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
