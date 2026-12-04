from .telemetry import SdkFrame


class MockSdk:
    """Generate distinguishable joint values for the bench without a robot."""

    def __init__(self):
        self._sequence = 0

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
