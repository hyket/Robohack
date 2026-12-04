"""Offline regressions for T3 policy commands."""

import unittest
from math import cos, radians, sin
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest.mock import patch

import numpy as np

from controller import MAX_HEADING_YAW_RATE, MAX_PROPOSED_STEP, Controller, PolicyCommandStream
from demo import Episode
from legacy.screen_matrix import discover_checkpoints
from policy import PERIOD_NS, WalkTheseWays
from safety_block import PUBLISH_PERIOD_NS, load_collision_guard
from t2_checks import ManualWorker, publish_at, sample_command
from t2_checks import test_message_type as make_message


class HeadingHoldTest(unittest.TestCase):
    forward = (0.6, 0.0, 0.0)
    home = (0.0, 0.8, -1.5) * 4

    def make_controller(self, gain=None, **overrides):
        # Pin every tuning to its neutral value so a heading-only test stays
        # isolated from the validated (non-zero) code defaults.
        settings = {
            "T3_HEADING_GAIN": "0" if gain is None else gain,
            "T3_FORWARD_BOOST_MPS": "0",
            "T3_START_RAMP_S": "0",
            "T3_LATERAL_BIAS_MPS": "0",
        }
        settings.update(overrides)
        with patch.dict("os.environ", settings, clear=True), patch("controller.WalkTheseWays") as policy:
            policy.return_value.step.return_value = self.home
            return Controller(self.home)

    def command(self, controller, tick, heading, velocity=forward):
        half_angle = radians(heading) / 2
        # Scaled quaternion still represents the same attitude.
        quaternion = (2 * cos(half_angle), 0.0, 0.0, 2 * sin(half_angle))
        observation = quaternion, self.home, (0.0,) * 12
        controller.command(int(tick * PERIOD_NS), observation, velocity)
        return controller.policy.step.call_args.args[-1]

    def test_default_passes_through_and_invalid_gains_are_rejected(self):
        controller = self.make_controller()
        self.assertEqual(self.command(controller, 0, 45), self.forward)
        self.assertEqual(self.command(controller, 1, 90), self.forward)
        for invalid in ("invalid", "inf", "nan", "-0.1", "5.1"):
            with self.subTest(gain=invalid), self.assertRaisesRegex(ValueError, "T3_HEADING_GAIN"):
                self.make_controller(invalid)

    def test_negative_feedback_wraps_and_saturates(self):
        controller = self.make_controller("2")
        self.assertEqual(self.command(controller, 0, 179), self.forward)
        corrected = self.command(controller, 1, -179)
        self.assertEqual(corrected[:2], self.forward[:2])
        self.assertAlmostEqual(corrected[2], -2 * radians(2))
        self.assertEqual(self.command(controller, 2, -140)[2], -MAX_HEADING_YAW_RATE)
        self.assertEqual(self.command(controller, 3, 140)[2], MAX_HEADING_YAW_RATE)

    def test_new_straight_segment_captures_current_heading(self):
        controller = self.make_controller("2")
        self.command(controller, 0, 20)
        turn = (0.6, 0.0, 0.4)
        self.assertEqual(self.command(controller, 1, 35, turn), turn)
        self.assertEqual(self.command(controller, 2, 50), self.forward)

        # A lateral request between actor inference ticks also clears the reference.
        self.command(controller, 2.5, 65, (0.6, 0.1, 0.0))
        self.assertEqual(self.command(controller, 3, 75), self.forward)
        self.command(controller, 4, 90, (0.0, 0.0, 0.0))
        self.assertEqual(self.command(controller, 5, 100), self.forward)
        controller.reset()
        self.assertEqual(self.command(controller, 0, 115), self.forward)

    def test_fast_straight_ramp_keeps_heading_feedback_and_resets_at_stop(self):
        controller = self.make_controller("2.4", T3_FORWARD_BOOST_MPS="0.24", T3_START_RAMP_S="1",
                                          T3_LATERAL_BIAS_MPS="0.045")
        start = self.command(controller, 0, 0)
        self.assertAlmostEqual(start[0], 0.2)
        self.assertAlmostEqual(start[1], 0.045 * 0.2 / 0.84)
        self.assertEqual(start[2], 0)
        middle = self.command(controller, 25, 2)
        self.assertAlmostEqual(middle[0], 0.52)
        self.assertAlmostEqual(middle[2], -2.4 * radians(2))
        final = self.command(controller, 50, 0)
        self.assertAlmostEqual(final[0], 0.84)
        self.assertAlmostEqual(final[1], 0.045)
        self.command(controller, 51, 0, (0.0, 0.0, 0.0))
        self.assertAlmostEqual(self.command(controller, 52, 15)[0], 0.2)

    def test_shape_leaves_low_speed_and_deliberate_turns_unchanged(self):
        controller = self.make_controller("2.4", T3_FORWARD_BOOST_MPS="0.24", T3_START_RAMP_S="0.65",
                                          T3_LATERAL_BIAS_MPS="0.045")
        slow = (0.4, 0.0, 0.0)
        self.assertEqual(self.command(controller, 0, 0, slow), slow)
        turn = (0.6, 0.0, 0.1)
        self.assertEqual(self.command(controller, 50, 10, turn), turn)
        restarted = self.command(controller, 51, 15)
        self.assertAlmostEqual(restarted[0], 0.2)
        self.assertEqual(restarted[2], 0)

    def test_ramp_clock_starts_only_when_shaping_activates(self):
        # A long low-speed segment must not let the ramp "mature" against
        # wall time: the later high-speed step has to restart from initial.
        controller = self.make_controller("2.4", T3_FORWARD_BOOST_MPS="0.24", T3_START_RAMP_S="0.65",
                                          T3_LATERAL_BIAS_MPS="0.06")
        slow = (0.2, 0.0, 0.0)
        for tick in range(100):
            self.assertEqual(self.command(controller, tick, 0, slow), slow)
        started = self.command(controller, 100, 0)
        self.assertAlmostEqual(started[0], 0.2)
        self.assertAlmostEqual(started[1], 0.06 * 0.2 / 0.84)


class ValidatedDefaultsTest(unittest.TestCase):
    home = (0.0, 0.8, -1.5) * 4

    def build(self, environ):
        with patch.dict("os.environ", environ, clear=True), patch("controller.WalkTheseWays") as policy:
            return Controller(self.home)

    def test_no_environment_reproduces_the_validated_public_stand_config(self):
        controller = self.build({})
        self.assertEqual(controller.heading_gain, 2.4)
        self.assertEqual(controller.forward_boost, 0.24)
        self.assertEqual(controller.start_ramp_ns, 650_000_000)
        self.assertEqual(controller.lateral_bias, 0.06)

    def test_environment_can_restore_stock_behaviour(self):
        controller = self.build({"T3_HEADING_GAIN": "0", "T3_FORWARD_BOOST_MPS": "0",
                                 "T3_START_RAMP_S": "0", "T3_LATERAL_BIAS_MPS": "0"})
        self.assertEqual((controller.heading_gain, controller.forward_boost), (0, 0))
        self.assertEqual((controller.start_ramp_ns, controller.lateral_bias), (0, 0))


class PolicyCommandStreamTest(unittest.TestCase):
    def test_reversal_uses_the_latest_accepted_angles(self):
        worker = ManualWorker()
        stream = PolicyCommandStream(make_message, load_collision_guard(), worker)
        home = stream.last_angles
        forward = sample_command(make_message, home)
        reverse = sample_command(make_message, home)
        forward.motor_cmd[0].q += radians(4.5)
        reverse.motor_cmd[0].q -= radians(4.5)

        tick = PUBLISH_PERIOD_NS
        stream.receive(forward, 0)
        publish_at(stream, tick)
        stream.receive(reverse, tick + 1)
        self.assertEqual(stream.last_angles, home)

        worker.finish()
        accepted = publish_at(stream, 2 * tick)
        self.assertEqual(accepted.motor_cmd[0].q, forward.motor_cmd[0].q)

        worker.finish()
        shaped = publish_at(stream, 3 * tick)
        expected_hip = accepted.motor_cmd[0].q - MAX_PROPOSED_STEP
        self.assertAlmostEqual(shaped.motor_cmd[0].q, expected_hip, places=7)
        self.assertEqual(stream.last_angles[1:], home[1:])


class ObservationTest(unittest.TestCase):
    def test_large_finite_quaternion_runs_the_policy(self):
        policy = WalkTheseWays()
        angles = HeadingHoldTest.home
        velocities = (0.0,) * 12
        reference = policy.step((1.0, 0.0, 0.0, 0.0), angles, velocities, HeadingHoldTest.forward)
        policy.reset()
        with np.errstate(over='raise', invalid='raise'):
            actual = policy.step((2e19, 0.0, 0.0, 0.0), angles, velocities, HeadingHoldTest.forward)
        np.testing.assert_array_equal(actual, reference)


class FallThresholdTest(unittest.TestCase):
    def test_fall_requires_more_than_half_a_second(self):
        for final_ns, status in ((16_004_000_000, 'success'), (16_004_000_001, 'fall')):
            with self.subTest(final_ns=final_ns):
                episode = Episode(0.6, 90)
                attitude = (1.0, 0.0, 0.0, 0.0)
                episode.record_ns(14_000_000_000, (0.0, 0.0, 0.2, *attitude), ())
                episode.record_ns(15_504_000_000, (0.0, 0.0, 0.15, *attitude), ())
                episode.record_ns(final_ns, (3.0, 0.0, 0.15, *attitude), ())
                self.assertEqual(episode.result['status'], status)


class LegacyCheckpointTest(unittest.TestCase):
    def test_final_export_uses_last_valid_iteration_after_kl_stop(self):
        with TemporaryDirectory() as temporary:
            run = Path(temporary)
            checkpoints = run / 'checkpoints'
            checkpoints.mkdir()
            early = checkpoints / 'ac_weights_000002.pt'
            early.touch()
            export = run / 'walk_these_ways.npz'
            export.touch()
            (run / 'kl-stop.json').write_text(
                '{"iteration": 6, "last_valid_checkpoint": "/original/checkpoints/ac_weights_000005.pt"}',
                encoding='utf-8',
            )
            self.assertEqual(discover_checkpoints(run, [2, 4, 10]), {2: early, 5: export})


if __name__ == "__main__":
    unittest.main()
