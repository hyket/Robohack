#!/usr/bin/env python3
"""CPU-only unit tests for the T3 pilot v2 WTW patch (course tracking + reference-KL gate).

The tests exercise the patched Walk These Ways modules, not a repo copy, so they
must be pointed at a patched WTW checkout via T3_WTW_SOURCE (the tree that
T3/training/walk-these-ways.patch applies to, base commit 0e7236bd).

Run from the repository root with the CPU training venv, e.g.:

    T3_WTW_SOURCE=/path/to/wtw-upstream \
    /path/to/t3venv/bin/python -m unittest discover -s T3 -p 'test_pilot_v2.py' -v

On the team GPU host the same command works with the prepared Python 3.8 env.
No CUDA, Isaac Gym or MuJoCo is needed: the two pilot v2 helper modules are pure
torch/stdlib and are loaded by file path (bypassing isaacgym package imports),
and the PPO/Runner integration tests use a tiny fake CPU environment.
"""

import importlib.util
import json
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path

import torch

WTW_SOURCE = os.environ.get('T3_WTW_SOURCE')
if not WTW_SOURCE:
    raise SystemExit('Set T3_WTW_SOURCE to the patched Walk These Ways checkout '
                     '(see module docstring).')
WTW_SOURCE = Path(WTW_SOURCE).resolve()


def _load_by_path(name, relpath):
    """Import a module by file path, bypassing package __init__ chains that pull isaacgym."""
    spec = importlib.util.spec_from_file_location(name, WTW_SOURCE / relpath)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


course_reward = _load_by_path('t3_course_reward', 'go1_gym/envs/go1/t3_course_reward.py')
kl_guard = _load_by_path('t3_kl_guard', 'go1_gym_learn/ppo_cse/t3_kl_guard.py')

# PPO/ActorCritic/Runner import cleanly on CPU (no isaacgym at module level).
sys.path.insert(0, str(WTW_SOURCE))

SIGMA = 0.25  # COURSE_TRACKING_SIGMA in t3_forward_env.py


class CoursePenaltyShape(unittest.TestCase):
    """Cost 1 - exp(-e^2/sigma): zero at zero error, monotone in |error|, bounded < 1."""

    def test_zero_cost_at_zero_error(self):
        errors = torch.tensor([-0.6, -0.2, -0.05, 0.0, 0.05, 0.2, 0.6])
        values = course_reward.course_tracking_penalty(errors, sigma=SIGMA)
        self.assertEqual(int(values.argmin()), 3)
        self.assertAlmostEqual(float(values[3]), 0.0, places=7)
        self.assertTrue(bool((values[errors != 0] > 0).all()))

    def test_monotone_increasing_in_abs_error(self):
        errors = torch.linspace(0.0, 2.0, 41)
        values = course_reward.course_tracking_penalty(errors, sigma=SIGMA)
        self.assertTrue(bool((values[1:] > values[:-1]).all()))

    def test_sign_symmetry(self):
        errors = torch.tensor([0.05, 0.2, 0.5, 1.3])
        pos = course_reward.course_tracking_penalty(errors, SIGMA)
        neg = course_reward.course_tracking_penalty(-errors, SIGMA)
        self.assertTrue(torch.allclose(pos, neg))

    def test_bounded_below_one(self):
        # Unlike an unbounded quadratic, the per-step cost saturates below 1: a
        # large slip cannot dominate the bounded positive reward terms.
        errors = torch.tensor([0.0, 0.25, 1.0, 10.0, 100.0])
        values = course_reward.course_tracking_penalty(errors, SIGMA)
        # float32 exp underflows for huge errors, so the cost reaches exactly 1.0;
        # the bound that matters is "never exceeds one reward unit per step".
        self.assertTrue(bool((values <= 1.0).all()))
        self.assertTrue(bool((values >= 0.0).all()))
        self.assertGreater(float(values[3]), 0.999)  # e=10 already saturated
        self.assertLess(float(values[1]), 0.5)       # e=sigma/... still small

    def test_sigma_sets_error_scale(self):
        # At |error| = sqrt(sigma) the cost is exactly 1 - 1/e.
        value = course_reward.course_tracking_penalty(torch.tensor([math.sqrt(SIGMA)]), SIGMA)
        self.assertAlmostEqual(float(value[0]), 1.0 - math.exp(-1.0), places=6)
        # Working band sanity: 0.1/0.2/0.3 m/s errors cost ~0.04/0.15/0.30.
        band = course_reward.course_tracking_penalty(torch.tensor([0.1, 0.2, 0.3]), SIGMA)
        for got, want in zip(band.tolist(), [0.0392, 0.1479, 0.3023]):
            self.assertAlmostEqual(got, want, places=3)

    def test_default_sigma_matches_env_constant(self):
        errors = torch.tensor([0.1, 0.3])
        self.assertTrue(torch.allclose(course_reward.course_tracking_penalty(errors),
                                       course_reward.course_tracking_penalty(errors, SIGMA)))


class ReferenceKlGate(unittest.TestCase):
    """Hard accumulated gate predicate: fires strictly above the limit, off at 0."""

    def test_disabled_when_nonpositive(self):
        self.assertFalse(kl_guard.reference_kl_exceeded(1e9, 0.0))
        self.assertFalse(kl_guard.reference_kl_exceeded(1e9, -1.0))

    def test_fires_above_limit(self):
        self.assertTrue(kl_guard.reference_kl_exceeded(0.0500001, 0.05))
        self.assertTrue(kl_guard.reference_kl_exceeded(0.06, 0.05))

    def test_does_not_fire_at_or_below_limit(self):
        self.assertFalse(kl_guard.reference_kl_exceeded(0.05, 0.05))
        self.assertFalse(kl_guard.reference_kl_exceeded(0.049999, 0.05))
        self.assertFalse(kl_guard.reference_kl_exceeded(0.0, 0.05))

    def test_none_kl_does_not_fire(self):
        # No completed optimizer step yet -> nothing to gate on.
        self.assertFalse(kl_guard.reference_kl_exceeded(None, 0.05))

    def test_nonfinite_kl_trips_the_gate(self):
        # NaN/inf means the anchor no longer means anything: fail safe, stop.
        self.assertTrue(kl_guard.reference_kl_exceeded(float('nan'), 0.05))
        self.assertTrue(kl_guard.reference_kl_exceeded(float('inf'), 0.05))
        # ...but a disabled gate stays disabled regardless.
        self.assertFalse(kl_guard.reference_kl_exceeded(float('nan'), 0.0))


def _make_ppo(reference_kl_max=0.0, target_kl=0.0, lr=1e-3, seed=0):
    from go1_gym_learn.ppo_cse.actor_critic import ActorCritic, AC_Args
    from go1_gym_learn.ppo_cse.ppo import PPO
    torch.manual_seed(seed)
    AC_Args.actor_hidden_dims = [16]
    AC_Args.critic_hidden_dims = [16]
    AC_Args.adaptation_module_branch_hidden_dims = [8]
    os.environ['WTW_TARGET_KL'] = str(target_kl)
    os.environ['WTW_REFERENCE_KL_MAX'] = str(reference_kl_max)
    os.environ['WTW_REFERENCE_KL_WEIGHT'] = '0'
    ac = ActorCritic(4, 3, 12, 2)
    ppo = PPO(ac, device='cpu')
    for group in ppo.optimizer.param_groups:
        group['lr'] = lr
    ppo.learning_rate = lr
    ppo.init_storage(4, 3, [4], [3], [12], [2])
    return ppo


def _fill_rollout(ppo, steps=3, reward_scale=5.0, seed=1):
    torch.manual_seed(seed)
    obs = torch.randn(4, 4)
    priv = torch.randn(4, 3)
    hist = torch.randn(4, 12)
    for _ in range(steps):
        ppo.act(obs, priv, hist)
        ppo.process_env_step(torch.randn(4) * reward_scale,
                             torch.zeros(4, dtype=torch.bool),
                             dict(env_bins=torch.zeros(4, 1)))
    ppo.compute_returns(hist, priv)


class PpoReferenceKlIntegration(unittest.TestCase):
    def tearDown(self):
        for key in ('WTW_TARGET_KL', 'WTW_REFERENCE_KL_MAX', 'WTW_REFERENCE_KL_WEIGHT'):
            os.environ.pop(key, None)

    def test_gate_off_keeps_old_behaviour(self):
        ppo = _make_ppo(reference_kl_max=0.0)
        self.assertIsNone(ppo.reference_policy)
        self.assertEqual(ppo.reference_kl_max, 0.0)
        _fill_rollout(ppo)
        ppo.update()
        self.assertIsNone(ppo.last_reference_kl)
        self.assertFalse(ppo.reference_kl_stop)

    def test_reference_policy_frozen_copy(self):
        ppo = _make_ppo(reference_kl_max=1.0)
        self.assertIsNotNone(ppo.reference_policy)
        for p in ppo.reference_policy.parameters():
            self.assertFalse(p.requires_grad)
        before = [p.clone() for p in ppo.reference_policy.parameters()]
        _fill_rollout(ppo)
        ppo.update()
        after = list(ppo.reference_policy.parameters())
        self.assertTrue(all(torch.equal(a, b) for a, b in zip(before, after)))

    def test_reference_kl_grows_with_drift(self):
        # KL is measured against the frozen start-of-training anchor; with a
        # large learning rate the per-update mean KL grows as the policy moves.
        ppo = _make_ppo(reference_kl_max=1e9, lr=0.05)
        kls = []
        for i in range(3):
            _fill_rollout(ppo, seed=i + 1)
            ppo.update()
            self.assertIsNotNone(ppo.last_reference_kl)
            kls.append(ppo.last_reference_kl)
        self.assertGreaterEqual(kls[0], 0.0)
        self.assertGreater(kls[-1], kls[0])
        self.assertFalse(ppo.reference_kl_stop)  # limit 1e9 never trips

    def test_gate_stops_update_and_reports(self):
        ppo = _make_ppo(reference_kl_max=1e-9, lr=0.5)
        _fill_rollout(ppo)
        ppo.update()
        self.assertTrue(ppo.reference_kl_stop)
        self.assertGreater(ppo.last_reference_kl, 1e-9)
        self.assertTrue(ppo.last_update_metrics['ppo_reference_kl_stop'])

    def test_inner_target_kl_guard_still_works_without_reference_gate(self):
        ppo = _make_ppo(reference_kl_max=0.0, target_kl=0.02, lr=0.5)
        _fill_rollout(ppo)
        ppo.update()
        self.assertTrue(ppo.last_kl_stopped)
        self.assertGreater(ppo.last_kl, 0.02)
        self.assertFalse(ppo.reference_kl_stop)


class RunnerKlStopIntegration(unittest.TestCase):
    """The gate must stop the WHOLE run, save a checkpoint and report the reason."""

    def test_run_stops_saves_checkpoint_and_reason(self):
        from ml_logger import logger
        from go1_gym_learn.ppo_cse import Runner, RunnerArgs
        from go1_gym_learn.ppo_cse.actor_critic import AC_Args

        class FakeEnv:
            num_obs, num_privileged_obs, num_obs_history, num_actions = 4, 3, 12, 2
            num_envs = num_train_envs = 4
            max_episode_length = 100
            dt = 0.02

            def __init__(self):
                self.episode_length_buf = torch.zeros(4, dtype=torch.long)

            def reset(self):
                pass

            def get_observations(self):
                return dict(obs=torch.randn(4, 4), privileged_obs=torch.randn(4, 3),
                            obs_history=torch.randn(4, 12))

            def step(self, actions):
                infos = dict(env_bins=torch.zeros(4, 1),
                             forward_velocity=torch.full((4,), 0.3),
                             forward_command=torch.full((4,), 0.4),
                             course_forward_velocity=torch.full((4,), 0.3),
                             lateral_offset=torch.zeros(4),
                             heading_error=torch.zeros(4))
                return self.get_observations(), torch.randn(4), torch.zeros(4, dtype=torch.bool), infos

        torch.manual_seed(0)
        AC_Args.actor_hidden_dims = [16]
        AC_Args.critic_hidden_dims = [16]
        AC_Args.adaptation_module_branch_hidden_dims = [8]
        RunnerArgs.num_steps_per_env = 2
        RunnerArgs.save_video_interval = 0
        os.environ['WTW_REFERENCE_KL_MAX'] = '1e-12'
        os.environ['WTW_TARGET_KL'] = '0'
        try:
            with tempfile.TemporaryDirectory() as tmp:
                logger.configure(prefix='test-kl-stop', root=tmp)
                run_dir = Path(tmp) / 'test-kl-stop'
                runner = Runner(FakeEnv(), device='cpu',
                                checkpoint_dir=run_dir / 'checkpoints')
                events, metrics = [], []
                # scripts/train.py wires this callback to write kl-stop.json.
                def report(event):
                    events.append(event)
                    (run_dir / 'kl-stop.json').write_text(json.dumps(event))
                runner.learn(num_learning_iterations=5,
                             iteration_callback=metrics.append,
                             kl_stop_report=report)
                # Stopped after the first iteration, not after all five.
                self.assertEqual(len(metrics), 1)
                self.assertEqual(runner.current_learning_iteration, 1)
                self.assertEqual(len(events), 1)
                self.assertEqual(events[0]['reason'], 'reference_kl_max_exceeded')
                ckpt_dir = run_dir / 'checkpoints'
                self.assertTrue((ckpt_dir / 'ac_weights_000001.pt').is_file())
                self.assertTrue((ckpt_dir / 'ac_weights_last.pt').is_file())
                stop_log = json.loads((run_dir / 'kl-stop.json').read_text())
                self.assertEqual(stop_log['reason'], 'reference_kl_max_exceeded')
                self.assertEqual(stop_log['reference_kl_max'], 1e-12)
                # Course-frame metric is plumbed through the training ledger.
                self.assertIn('course_forward_velocity_rmse_mps', metrics[0])
        finally:
            os.environ.pop('WTW_REFERENCE_KL_MAX', None)
            os.environ.pop('WTW_TARGET_KL', None)


if __name__ == '__main__':
    unittest.main(verbosity=2)
