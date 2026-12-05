from dataclasses import replace
import unittest
from unittest.mock import Mock

from go1_driver.mock_sdk import MockSdk
from go1_driver.telemetry import TelemetryReader


class TestTelemetry(unittest.TestCase):
    def test_synthetic_frame_uses_si_units_and_ros_quaternion_order(self):
        source = MockSdk()
        sample = TelemetryReader(source.read_frame, lambda: 100).read()
        self.assertEqual(sample.frame.position_rad, tuple(index / 100 for index in range(1, 13)))
        self.assertEqual(sample.frame.velocity_rad_s, tuple(-index / 10 for index in range(1, 13)))
        self.assertEqual(sample.orientation_xyzw, (0.5, -0.5, 0.5, 0.5))
        self.assertEqual(sample.frame.gyro_rad_s, (0.1, -0.2, 0.3))
        self.assertEqual(sample.frame.accel_m_s2, (0.0, 0.0, 9.81))

    def test_repeat_missing_and_out_of_order_frames_preserve_freshness(self):
        source = MockSdk()
        first_frame = source.read_frame()
        next_frame = source.read_frame()
        sdk = Mock(spec_set=["read_frame", "send_command"])
        sdk.read_frame.side_effect = [
            first_frame, first_frame, None, next_frame, first_frame,
        ]
        clock = Mock(side_effect=[100, 120])
        reader = TelemetryReader(sdk.read_frame, clock)

        first = reader.read()
        self.assertEqual(first.stamp_ns, 100)
        self.assertIs(reader.read(), first)
        self.assertIsNone(reader.read())
        self.assertEqual(reader.read().stamp_ns, 120)
        self.assertIsNone(reader.read())
        self.assertEqual(clock.call_count, 2)
        sdk.send_command.assert_not_called()

    def test_new_frames_wait_for_the_ros_clock_to_advance(self):
        source = MockSdk()
        first_frame = source.read_frame()
        frames = iter([first_frame, first_frame] + [source.read_frame() for _ in range(4)])
        clock = iter([0, 100, 90, 100, 120])
        reader = TelemetryReader(frames.__next__, clock.__next__)
        self.assertIsNone(reader.read())
        self.assertIsNone(reader.read())
        self.assertEqual(reader.read().stamp_ns, 100)
        self.assertIsNone(reader.read())
        self.assertIsNone(reader.read())
        self.assertEqual(reader.read().stamp_ns, 120)

    def test_invalid_frames_are_dropped_and_missing_imu_is_preserved(self):
        frame = MockSdk().read_frame()
        invalid_frames = (
            replace(frame, position_rad=frame.position_rad[:-1]),
            replace(frame, velocity_rad_s=(float("nan"),) * 12),
            replace(frame, orientation_wxyz=(0.0,) * 4),
            replace(frame, gyro_rad_s=(0.0, float("inf"), 0.0)),
            replace(frame, accel_m_s2=(0.0, 0.0)),
        )
        for invalid in invalid_frames:
            with self.subTest(frame=invalid):
                self.assertIsNone(TelemetryReader(lambda: invalid, lambda: 100).read())

        missing_imu = replace(frame, orientation_wxyz=None, gyro_rad_s=None, accel_m_s2=None)
        sample = TelemetryReader(lambda: missing_imu, lambda: 100).read()
        self.assertIsNone(sample.orientation_xyzw)
        self.assertIsNone(sample.frame.gyro_rad_s)
        self.assertIsNone(sample.frame.accel_m_s2)
