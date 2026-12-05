from dataclasses import replace
import unittest
from unittest.mock import Mock

from go1_driver.control import BenchControl
from go1_driver.mock_sdk import MockSdk
from go1_driver.telemetry import JOINT_NAMES, TelemetrySample


_ZERO = (0.0, 0.0, 0.0)
_FORWARD = (0.25, 0.0, 0.0)
_TARGET = tuple(float(index) / 10 for index in range(12))


class TestBenchControl(unittest.TestCase):
    def setUp(self):
        self.sdk = MockSdk()
        self.now_ns = 1_000_000_000
        self.ros_ns = 10_000_000_000
        self.control = BenchControl("lowlevel", self.sdk, kp=3.0, kd=0.25)

    def _time(self):
        return {"now_ns": self.now_ns, "ros_ns": self.ros_ns}

    def _advance(self, milliseconds):
        elapsed = milliseconds * 1_000_000
        self.now_ns += elapsed
        self.ros_ns += elapsed

    def _velocity(self, linear=_FORWARD, angular=_ZERO):
        self.control.update_velocity(linear, angular, **self._time())

    def _targets(self, positions=_TARGET, names=JOINT_NAMES, stamp_ns=None):
        stamp = self.ros_ns if stamp_ns is None else stamp_ns
        self.control.update_targets(names, positions, stamp, **self._time())

    def _telemetry(self, sample=None):
        if sample is None:
            sample = TelemetrySample(self.sdk.read_frame(), self.ros_ns, (0.0, 0.0, 0.0, 1.0))
        self.control.update_telemetry(sample, **self._time())
        return sample

    def _step(self):
        self.control.step(**self._time())

    def _start_lowlevel(self):
        self._velocity(_ZERO)
        self._velocity()
        self._advance(1)
        self._telemetry()
        self._targets()
        self._step()
        self.assertEqual(self.sdk.last_command, (_TARGET, 3.0, 0.25))

    def test_highlevel_requires_fresh_zero_and_can_resume_after_normal_stop(self):
        self.control = BenchControl("highlevel", self.sdk)
        self._telemetry()
        self._velocity()
        self._step()
        self.assertEqual(self.sdk.command_count, 0)
        self._velocity(_ZERO)
        self._advance(250)
        self._telemetry()
        self._velocity()
        self._step()
        self.assertEqual(self.sdk.command_count, 0)

        self._velocity(_ZERO)
        self._velocity((0.25, -0.1, 0.0), (0.0, 0.0, 0.2))
        self._step()
        self.assertEqual(self.sdk.last_command, (0.25, -0.1, 0.2))
        self._velocity(_ZERO)
        self.assertEqual(self.sdk.last_stop_reason, "zero_velocity")
        self._step()
        self.assertEqual(self.sdk.command_count, 1)
        self._velocity()
        self._step()
        self.assertEqual(self.sdk.command_count, 2)

    def test_sdk_error_stops_once_and_latches(self):
        self.control = BenchControl("highlevel", self.sdk)
        self.sdk.send_velocity = Mock(side_effect=OverflowError)
        self._telemetry()
        self._velocity(_ZERO)
        self._velocity()
        self._step()
        self.assertEqual(self.sdk.last_stop_reason, "sdk_error")
        self._velocity(_ZERO)
        self._velocity()
        self._step()
        self.sdk.send_velocity.assert_called_once()
        self.assertEqual(self.sdk.stop_count, 1)

    def _assert_failed_stop_latches(self, stop, reason):
        self.control = BenchControl("highlevel", self.sdk)
        self._telemetry()
        self._velocity(_ZERO)
        self._velocity()
        self._step()
        self.sdk.stop = Mock(side_effect=OSError("test stop failure"))

        with self.assertLogs("go1_driver.control", level="ERROR"):
            stop()
        self._telemetry()
        self._velocity(_ZERO)
        self._velocity()
        self._step()

        self.sdk.stop.assert_called_once_with(reason)
        self.assertEqual(self.sdk.command_count, 1)

    def test_failed_normal_stop_latches(self):
        self._assert_failed_stop_latches(lambda: self._velocity(_ZERO), "zero_velocity")

    def test_failed_protective_stop_latches(self):
        def expire_telemetry():
            self._advance(100)
            self._step()

        self._assert_failed_stop_latches(expire_telemetry, "telemetry_timeout")

    def test_shutdown_before_first_command_does_not_write_to_sdk(self):
        self._velocity(_ZERO)
        self._velocity()
        self.control.stop("shutdown")

        self._velocity(_ZERO)
        self._velocity()
        self._advance(1)
        self._telemetry()
        self._targets()
        self._step()
        self.assertEqual(self.sdk.command_count, 0)
        self.assertEqual(self.sdk.stop_count, 0)

    def test_lowlevel_requires_target_computed_after_each_motion_transition(self):
        self._start_lowlevel()
        old_stamp = self.ros_ns
        self._advance(1)
        self._velocity(_ZERO)
        self._velocity((0.25, 0.1, 0.0))
        self._step()
        self.assertEqual(self.sdk.command_count, 1)
        self._velocity()
        self._targets(stamp_ns=old_stamp)
        self._targets()
        self._step()
        self.assertEqual(self.sdk.command_count, 1)
        self._advance(1)
        self._targets(stamp_ns=self.ros_ns + 1)
        self._step()
        self.assertEqual(self.sdk.command_count, 1)
        self._targets()
        self._step()
        self.assertEqual(self.sdk.command_count, 2)

    def test_joint_target_timeout_latches_while_other_inputs_continue(self):
        self._start_lowlevel()
        old_stamp = self.ros_ns
        self._advance(50)
        self._telemetry()
        self._velocity()
        self._targets(stamp_ns=old_stamp)
        self._targets(positions=(*_TARGET[:-1], float("nan")))
        self._targets(names=reversed(JOINT_NAMES))
        self._step()
        self._advance(50)
        self._telemetry()
        self._velocity()
        self._targets()
        self._step()
        self.assertEqual(self.sdk.last_stop_reason, "joint_targets_timeout")
        commands = self.sdk.command_count

        self._advance(1)
        self._velocity(_ZERO)
        self._velocity()
        self._advance(1)
        self._telemetry()
        self._targets()
        self._step()
        self.assertEqual(self.sdk.command_count, commands)
        self.assertEqual(self.sdk.stop_count, 1)

    def test_telemetry_timeout_ignores_duplicates_and_missing_orientation(self):
        self._start_lowlevel()
        repeated = self._telemetry()
        self._advance(50)
        self._telemetry(repeated)
        self._telemetry(replace(repeated, stamp_ns=self.ros_ns, orientation_xyzw=None))
        self._velocity()
        self._targets()
        self._step()
        self._advance(50)
        self._telemetry()
        self._step()
        self.assertEqual(self.sdk.last_stop_reason, "telemetry_timeout")

    def test_cmd_vel_timeout_while_telemetry_and_targets_continue(self):
        self._start_lowlevel()
        for _ in range(4):
            self._advance(50)
            self._telemetry()
            self._targets()
            self._velocity(angular=(0.1, 0.0, 0.0))
            self._step()
        self.assertIsNone(self.sdk.last_stop_reason)

        self._advance(49)
        self._velocity()
        self._step()
        self.assertEqual(self.sdk.last_stop_reason, "cmd_vel_timeout")
