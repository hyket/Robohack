import sys
import unittest
from pathlib import Path

import numpy as np

T4 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(T4))
from metrics import evaluate, evaluate_tf, load


def trajectory(t, x):
    q = np.tile([0., 0., 0., 1.], (len(t), 1))
    return np.c_[t, x, np.zeros((len(t), 2)), q]


class TestMetrics(unittest.TestCase):
    def test_rpe_reports_active_time_and_distance_for_partial_capture(self):
        t = np.linspace(0., 10., 501)
        truth = trajectory(t, t)
        partial = evaluate(truth, truth[t <= 1.], active_start=0., active_end=10.)
        self.assertAlmostEqual(partial['rpe_distance_coverage'], .1)
        self.assertAlmostEqual(partial['rpe_time_coverage'], .1)
        self.assertFalse(partial['rpe_complete'])
        self.assertIsNone(partial['mean_rpe'])
        self.assertEqual(partial['segments'], 1)

        full = evaluate(truth, truth, active_start=0., active_end=10.)
        self.assertTrue(full['rpe_complete'])
        self.assertAlmostEqual(full['rpe_distance_coverage'], 1.)
        self.assertEqual(full['mean_rpe'], 0.)
        self.assertEqual(full['segments'], 10)

    def test_rpe_splits_at_internal_gaps(self):
        t = np.linspace(0., 3., 301)
        truth = trajectory(t, t)
        estimate = truth[(t <= .8) | (t >= 2.2)]
        for ground, odom in ((truth, estimate), (estimate, truth)):
            with self.subTest(ground_count=len(ground)):
                result = evaluate(ground, odom)
                self.assertFalse(result['rpe_complete'])
                self.assertAlmostEqual(result['rpe_time_coverage'], 1.6/3.)
                self.assertEqual(result['segments'], 0)
                self.assertIsNone(result['mean_rpe'])

    def test_drift_requires_coverage_and_rest_throughout_exact_window(self):
        t = np.linspace(0., 12., 601)
        estimate = trajectory(t, np.zeros_like(t))
        moving = trajectory(t, t)
        start = 1.25
        move_result = evaluate(moving, estimate, stationary_start=start)
        self.assertEqual(move_result['drift_status'], 'ground_truth_moving')
        self.assertAlmostEqual(move_result['actual_end_displacement_m'], 10.)
        self.assertIsNone(move_result['drift_pass'])

        out_and_back = trajectory(t, np.maximum(0., 1.-np.abs(t-6.)))
        back_result = evaluate(out_and_back, estimate, stationary_start=start)
        self.assertEqual(back_result['drift_status'], 'ground_truth_moving')
        self.assertEqual(back_result['actual_end_displacement_m'], 0.)

        for partial in (estimate[t < 11.], estimate[(t <= 4.) | (t >= 5.)]):
            result = evaluate(partial, estimate, stationary_start=start)
            self.assertEqual(result['drift_status'], 'incomplete_coverage')
            self.assertLess(result['drift_truth_time_coverage'], 1.)
            self.assertIsNone(result['drift_pass'])

        rest_result = evaluate(estimate, estimate, stationary_start=start)
        self.assertEqual(rest_result['stationary_window_start_s'], 1.25)
        self.assertEqual(rest_result['stationary_window_end_s'], 11.25)
        self.assertTrue(rest_result['drift_pass'])
        self.assertEqual(rest_result['drift_m'], 0.)

    def test_tf_coverage_includes_odom_edges_in_saved_trial(self):
        path = T4/'results/20261122-085857'
        result = evaluate_tf(load(path/'odom.csv'), load(path/'tf.csv'))
        self.assertEqual(result['matching_tf_samples'], 3210)
        self.assertEqual(result['expected_odom_samples'], 3211)
        self.assertEqual(result['matching_tf_fraction'], 3210/3211)
        self.assertEqual(result['matching_tf_fraction_in_overlap'], 1.)
        self.assertTrue(result['tf_pose_matches'])
