from time import monotonic_ns

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.logging import get_logger
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Imu, JointState

from .control import BenchControl
from .freedog_highlevel_loopback import FreeDogHighlevelLoopback
from .freedog_udp import FreeDogUdp
from .mock_sdk import MockSdk
from .telemetry import JOINT_NAMES, TelemetryReader


class Go1Driver(Node):
    def __init__(self, read_frame=None):
        super().__init__("go1_driver")
        self._freedog = None
        self._loopback = None
        try:
            mode = self._startup_parameter("mode", "read_only")
            if mode not in ("read_only", "highlevel", "lowlevel"):
                raise ValueError(f"Unsupported mode {mode!r}. Use read_only, highlevel or lowlevel.")
            source = self._startup_parameter("telemetry_source", "mock")
            if mode != "read_only" and source != "mock":
                raise ValueError(f"Mode {mode!r} is available only with telemetry_source=mock.")
            transport = self._startup_parameter("bench_transport", "mock")
            if transport == "freedog_loopback":
                if mode != "highlevel" or source != "mock":
                    raise ValueError("freedog_loopback requires highlevel mode and mock telemetry.")
                self._loopback = FreeDogHighlevelLoopback(self._startup_parameter("bench_port", 0))
            elif transport != "mock":
                raise ValueError(f"Unsupported bench transport {transport!r}.")
            self._mock = MockSdk() if source == "mock" else None
            if read_frame is None:
                read_frame = self._create_frame_reader(source)
            self._reader = TelemetryReader(read_frame, lambda: self.get_clock().now().nanoseconds)
            telemetry_qos = self._qos(ReliabilityPolicy.BEST_EFFORT)
            self._joint_pub = self.create_publisher(JointState, "/joint_states", telemetry_qos)
            self._imu_pub = self.create_publisher(Imu, "/imu/data", telemetry_qos)
            self._control = None
            if mode != "read_only":
                self._configure_control(mode, telemetry_qos)
            self.create_timer(0.02, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        except Exception:
            self.destroy_node()
            raise

    def _startup_parameter(self, name, default):
        return self.declare_parameter(
            name, default, descriptor=ParameterDescriptor(read_only=True)
        ).value

    @staticmethod
    def _qos(reliability):
        return QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=reliability,
            durability=DurabilityPolicy.VOLATILE,
        )

    def _create_frame_reader(self, source):
        if source == "mock":
            return self._mock.read_frame
        if source != "freedog_udp":
            raise ValueError(f"Unsupported telemetry source {source!r}. Use mock or freedog_udp.")
        bind_ip = self._startup_parameter("freedog_bind_ip", "")
        port = self._startup_parameter("freedog_port", 0)
        peer_ip = self._startup_parameter("freedog_peer_ip", "")
        self._freedog = FreeDogUdp(bind_ip, port, peer_ip)
        self.get_logger().info(f"Listening for FreeDog LowState from {peer_ip} at {bind_ip}:{port}")
        return self._freedog.read_frame

    def _configure_control(self, mode, target_qos):
        from geometry_msgs.msg import Twist

        kp = kd = 0.0
        if mode == "lowlevel":
            from trajectory_msgs.msg import JointTrajectory

            kp = self._startup_parameter("kp", 0.0)
            kd = self._startup_parameter("kd", 0.0)
            self.create_subscription(
                JointTrajectory, "/go1/joint_targets", self._on_targets, target_qos
            )
        sdk = self._loopback if self._loopback is not None else self._mock
        self._control = BenchControl(mode, sdk, kp=kp, kd=kd)
        self.create_subscription(Twist, "/cmd_vel", self._on_velocity, self._qos(ReliabilityPolicy.RELIABLE))

    def _control_time(self):
        return {"now_ns": monotonic_ns(), "ros_ns": self.get_clock().now().nanoseconds}

    def _on_velocity(self, message):
        self._control.update_velocity(
            (message.linear.x, message.linear.y, message.linear.z),
            (message.angular.x, message.angular.y, message.angular.z),
            **self._control_time(),
        )

    def _on_targets(self, message):
        if len(message.points) != 1 or message.header.frame_id:
            return
        point = message.points[0]
        if (point.velocities or point.accelerations or point.effort
                or point.time_from_start.sec or point.time_from_start.nanosec):
            return
        stamp = message.header.stamp
        self._control.update_targets(
            message.joint_names, point.positions, stamp.sec * 1_000_000_000 + stamp.nanosec,
            **self._control_time(),
        )

    def destroy_node(self):
        if self._loopback is not None:
            self._loopback.close()
        if self._freedog is not None:
            self._freedog.close()
        return super().destroy_node()

    def _tick(self):
        sample = self._reader.read()
        if self._control is not None:
            now = self._control_time()
            self._control.update_telemetry(sample, **now)
            self._control.step(**now)
        if sample is not None:
            self._publish_frame(sample)

    def _publish_frame(self, sample):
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
        node = Go1Driver()
        mode = node.get_parameter("mode").value
        source = node.get_parameter("telemetry_source").value
        transport = node.get_parameter("bench_transport").value
        node.get_logger().info(f"{mode}: telemetry {source}, bench transport {transport}, target rate 50 Hz")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, ImportError, OSError) as error:
        get_logger("go1_driver").error(str(error))
        return 2
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
