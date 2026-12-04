"""Regression checks for onsite scoring, including a real seeded MuJoCo/Safety Block rollout."""

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from T3.training import evaluate_onsite as onsite
from policy import NETWORKS


class Scoring(unittest.TestCase):
    def ideal_path(self, vx, w, sign):
        steps = math.ceil((math.pi / abs(w) if w else 3 / vx) / onsite.DT)
        t = np.minimum(np.arange(steps + 101), steps) * onsite.DT
        yaw = w * t * sign
        xy = (np.column_stack((vx / (w * sign) * np.sin(yaw), vx / (w * sign) * (1 - np.cos(yaw)))) if w
              else np.column_stack((vx * t, 0 * t)))
        samples = np.zeros((len(t), 18))
        samples[:, :2], samples[:, 2], samples[:, 5] = xy, .27, (yaw + math.pi) % (2 * math.pi) - math.pi
        return samples, steps

    def ideal(self, vx, w, sign=1):
        samples, steps = self.ideal_path(vx, w, sign)
        row = onsite.score(samples, steps, vx, w, True)
        row.update(family=onsite.family(vx, w), w=w, fall=None, completed=True, safety_rejections=0,
                   disturbances={'verified': True})
        return row

    def test_signed_turns_and_arc_geometry_across_yaw_wrap(self):
        for vx, w in onsite.COMMANDS:
            row = self.ideal(vx, w)
            self.assertTrue(onsite.passes(row), (vx, w, row))
            if vx and w:
                self.assertAlmostEqual(row['radius_m'], vx / abs(w))
            if w:
                self.assertFalse(onsite.passes(self.ideal(vx, w, sign=-1)))

    def test_short_or_degenerate_path_cannot_pass(self):
        a = np.zeros((400, 18))
        row = onsite.score(a, 200, 0.3, 0.1, True)
        self.assertIsNone(row['radius_m'])
        self.assertAlmostEqual(row['vx_rmse_mps'], .3)
        self.assertIsNone(onsite.score(a[:1], 0, 0, .6, False)['yaw_rmse_radps'])
        self.assertIsNone(onsite.score([], 0, 0, .6, False)['peak_pitch_deg'])

    def test_arc_requires_trajectory_to_remain_near_its_fitted_circle(self):
        vx, w = 0.4, 0.12
        samples, steps = self.ideal_path(vx, w, 1)
        sample = samples[steps // 4, :2]
        sample += 0.6 * (sample - np.array([0., vx / w])) / (vx / w)
        row = onsite.score(samples, steps, vx, w, True)
        row.update(family='arc', w=w, fall=None, completed=True, disturbances={'verified': True})
        self.assertLess(row['radius_error_fraction'], 0.15)
        self.assertGreater(row['radial_residual_max_m'], 0.4)
        self.assertFalse(onsite.passes(row))

    def test_arc_requires_body_yaw_along_the_circle(self):
        vx, w = 0.3, -0.1
        samples, steps = self.ideal_path(vx, w, 1)
        samples[:, 5] = 0
        row = onsite.score(samples, steps, vx, w, True)
        row.update(family='arc', w=w, fall=None, completed=True, disturbances={'verified': True})
        self.assertAlmostEqual(row['radius_m'], vx / abs(w))
        self.assertLess(abs(row['sweep_deg'] + 180), 15)
        self.assertFalse(onsite.passes(row))

    def test_command_line_report_with_analytic_trajectories(self):
        # Exercise aggregation, JSON serialization and Markdown with all paired scenarios.
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'synthetic.npz'
            path.write_bytes(b'synthetic identity for mocked rollout')
            templates = {(vx, w): self.ideal(vx, w) for vx, w in onsite.COMMANDS}

            def simulated(job):
                _, vx, w, stress, seed = job
                return dict(templates[vx, w], vx=vx, w=w, condition='stress' if stress else 'nominal',
                            seed=seed, passed=True, corridor_passed=w == 0, engineering_passed=True)

            for mode, extra, episodes, groups, champion in (
                ('full', [], 220, 22, 'synthetic'), ('screening', ['--screen'], 5, 5, None),
            ):
                with self.subTest(mode=mode):
                    output = Path(tmp) / mode
                    args = ['evaluate_onsite.py', '--weights', str(path), '--output', str(output), *extra]
                    with (patch.object(onsite, 'run', simulated), patch.object(onsite, 'load_policy', return_value={}),
                          patch.object(sys, 'argv', args), patch('builtins.print')):
                        onsite.main()
                    report = json.loads((output / 'report.json').read_text())
                    self.assertEqual(report['mode'], mode)
                    self.assertEqual(report['champion'], champion)
                    self.assertIsNone(report['backup'])
                    self.assertEqual(len((output / 'episodes.jsonl').read_text().splitlines()), episodes)
                    self.assertEqual(len(report['candidates']['synthetic']['groups']), groups)
                    self.assertIn('Engineering pass', (output / 'report.md').read_text())

    def test_seeded_stress_through_real_safety(self):
        rng = np.random.default_rng(42)
        tensors = {}
        for net, sizes in NETWORKS.items():
            for i, (n_in, n_out) in enumerate(zip(sizes, sizes[1:])):
                tensors[f'{net}_{i}_weight'] = rng.normal(0, .0001, (n_out, n_in)).astype('f4')
                tensors[f'{net}_{i}_bias'] = np.zeros(n_out, dtype='f4')
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'synthetic.npz'
            np.savez(path, **tensors)
            row = onsite.run((path, 0., -.6, True, 123))
            replay = onsite.run((path, 0., -.6, True, 123))
        self.assertEqual(row, replay)
        self.assertTrue(row['disturbances']['verified'])
        self.assertGreater(abs(row['disturbances']['push']['impulse_n_s']), 0)
        self.assertTrue(all(row['lowcmd_delay_tick_histogram']))
        self.assertTrue(all(row['delivered_lowcmd_delay_tick_histogram']))
        self.assertGreater(row['disturbances']['command_delay']['delivered_motion_commands'], 0)
        self.assertEqual(row['disturbances']['imu_noise']['observations'],
                         math.ceil(row['motion_duration_s'] / 0.02))
        self.assertGreater(row['imu_noise_rms_per_axis_deg'], 0.8)
        self.assertFalse(row['passed'])
        self.assertGreater(row['angle_error_deg'], 100)
        self.assertEqual(len(onsite.rig()[1].checked_pairs), 655)


if __name__ == '__main__':
    unittest.main()
