from .telemetry import SdkFrame


class MockSdk:
    """Generate distinguishable joint values for the bench without a robot."""

    def __init__(self):
        self._sequence = 0
        self.command_count = 0
        self.stop_count = 0
        self.last_command = None
        self.last_stop_reason = None

    def read_frame(self) -> SdkFrame:
        self._sequence += 1
        return SdkFrame(
            sequence=self._sequence,
            position_rad=tuple(index / 100 for index in range(1, 13)),
            velocity_rad_s=tuple(-index / 10 for index in range(1, 13)),
            orientation_wxyz=(0.5, 0.5, -0.5, 0.5),
            gyro_rad_s=(0.1, -0.2, 0.3),
            accel_m_s2=(0.0, 0.0, 9.81),
        )

    def send_velocity(self, x, y, yaw):
        self.command_count += 1
        self.last_command = (x, y, yaw)

    def send_joint_targets(self, positions, *, kp, kd):
        self.command_count += 1
        self.last_command = (positions, kp, kd)

    def stop(self, reason):
        self.stop_count += 1
        self.last_command = None
        self.last_stop_reason = reason
