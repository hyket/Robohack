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
from unittest.mock import patch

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


def _make_ppo(reference_kl_max=0.0, target_kl=0.0, lr=1e-3, seed=0,
              adaptation_lr=1e-3, reference_kl_weight=0.0):
    from go1_gym_learn.ppo_cse.actor_critic import ActorCritic, AC_Args
    from go1_gym_learn.ppo_cse.ppo import PPO, PPO_Args
    torch.manual_seed(seed)
    AC_Args.actor_hidden_dims = [16]
    AC_Args.critic_hidden_dims = [16]
    AC_Args.adaptation_module_branch_hidden_dims = [8]
    PPO_Args.adaptation_module_learning_rate = adaptation_lr
    os.environ['WTW_TARGET_KL'] = str(target_kl)
    os.environ['WTW_REFERENCE_KL_MAX'] = str(reference_kl_max)
    os.environ['WTW_REFERENCE_KL_WEIGHT'] = str(reference_kl_weight)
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

    def test_single_minibatch_gate_measures_final_weights(self):
        from go1_gym_learn.ppo_cse.ppo import PPO_Args, gaussian_kl_mean

        with patch.multiple(PPO_Args, num_learning_epochs=1, num_mini_batches=1, schedule='fixed'):
            ppo = _make_ppo(reference_kl_max=1e-6, lr=0.01)
            _fill_rollout(ppo)
            histories = ppo.storage.observation_histories.flatten(0, 1)
            ppo.update()
        with torch.no_grad():
            ppo.reference_policy.update_distribution(histories)
            ppo.actor_critic.update_distribution(histories)
            final_kl = gaussian_kl_mean(ppo.reference_policy.action_mean, ppo.reference_policy.action_std,
                                        ppo.actor_critic.action_mean, ppo.actor_critic.action_std).item()
        self.assertGreater(final_kl, ppo.reference_kl_max)
        self.assertAlmostEqual(ppo.last_reference_kl, final_kl, places=6)
        self.assertTrue(ppo.reference_kl_stop)

    def test_inner_target_kl_guard_still_works_without_reference_gate(self):
        ppo = _make_ppo(reference_kl_max=0.0, target_kl=0.02, lr=0.5)
        _fill_rollout(ppo)
        ppo.update()
        self.assertTrue(ppo.last_kl_stopped)
        self.assertGreater(ppo.last_kl, 0.02)
        self.assertFalse(ppo.reference_kl_stop)


class RunnerKlStopIntegration(unittest.TestCase):
    """The gate must stop the WHOLE run, mark the drifted weights REJECTED and
    keep the exported "last" on the last VALID checkpoint."""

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

    def test_gate_before_first_checkpoint_no_last_export(self):
        from ml_logger import logger
        from go1_gym_learn.ppo_cse import Runner, RunnerArgs
        from go1_gym_learn.ppo_cse.actor_critic import ActorCritic, AC_Args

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
                init_weights = Path(tmp) / 'init.pt'
                torch.save(ActorCritic(4, 3, 12, 2).state_dict(), init_weights)
                runner = Runner(self.FakeEnv(), device='cpu', init_weights=init_weights,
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
                rejected = ckpt_dir / 'ac_weights_rejected_000001.pt'
                self.assertTrue(rejected.is_file())
                # Gate tripped before any valid checkpoint: no valid "last"
                # export may exist, and the report says so honestly.
                self.assertFalse((ckpt_dir / 'ac_weights_last.pt').exists())
                self.assertFalse((ckpt_dir / 'body_latest.jit').exists())
                self.assertIsNone(events[0]['last_valid_checkpoint'])
                self.assertFalse(events[0]['last_export_restored'])
                self.assertEqual(events[0]['rejected_checkpoint'], str(rejected))
                self.assertEqual(events[0]['init_weights'], str(init_weights))
                stop_log = json.loads((run_dir / 'kl-stop.json').read_text())
                self.assertEqual(stop_log['reason'], 'reference_kl_max_exceeded')
                self.assertEqual(stop_log['reference_kl_max'], 1e-12)
                self.assertEqual(stop_log['rejected_checkpoint'], str(rejected))
                self.assertIsNone(stop_log['last_valid_checkpoint'])
                # Course-frame metric is plumbed through the training ledger.
                self.assertIn('course_forward_velocity_rmse_mps', metrics[0])
        finally:
            os.environ.pop('WTW_REFERENCE_KL_MAX', None)
            os.environ.pop('WTW_TARGET_KL', None)

    def test_gate_after_valid_checkpoint_restores_last(self):
        """A valid checkpoint exists before the offending iteration: the
        rejected weights get their own file and ac_weights_last.pt rolls back
        byte-for-byte to the last valid checkpoint."""
        from go1_gym_learn.ppo_cse import Runner
        from go1_gym_learn.ppo_cse.actor_critic import ActorCritic, AC_Args

        torch.manual_seed(0)
        AC_Args.actor_hidden_dims = [16]
        AC_Args.critic_hidden_dims = [16]
        AC_Args.adaptation_module_branch_hidden_dims = [8]

        class MinimalEnv:
            num_obs, num_privileged_obs, num_obs_history, num_actions = 4, 3, 12, 2
            num_envs = num_train_envs = 4
            max_episode_length = 100

            def __init__(self):
                self.episode_length_buf = torch.zeros(4, dtype=torch.long)

            def reset(self):
                pass

        with tempfile.TemporaryDirectory() as tmp:
            ckpt_dir = Path(tmp) / 'checkpoints'
            runner = Runner(MinimalEnv(), device='cpu', checkpoint_dir=ckpt_dir)
            valid = runner._save_numbered_checkpoint(1)
            runner._export_local_checkpoint(valid)
            valid_bytes = (ckpt_dir / 'ac_weights_last.pt').read_bytes()
            valid_state = {k: v.clone() for k, v in
                           torch.load(valid, map_location='cpu').items()}
            # Simulate the drifted weights of the offending iteration.
            with torch.no_grad():
                for p in runner.alg.actor_critic.parameters():
                    p.add_(1.0)
            drifted = {k: v.clone() for k, v in
                       runner.alg.actor_critic.state_dict().items()}
            self.assertFalse(all(torch.equal(drifted[k], valid_state[k]) for k in valid_state))

            rejected, last_valid, restored = runner._save_rejected_checkpoint(2)

            self.assertEqual(rejected, ckpt_dir / 'ac_weights_rejected_000002.pt')
            self.assertTrue(rejected.is_file())
            rejected_state = torch.load(rejected, map_location='cpu')
            self.assertTrue(all(torch.equal(rejected_state[k], drifted[k]) for k in drifted))
            self.assertEqual(last_valid, valid)
            self.assertTrue(restored)
            # The public export is the pre-drift checkpoint again, not the rejected one.
            self.assertEqual((ckpt_dir / 'ac_weights_last.pt').read_bytes(), valid_bytes)
            restored_state = torch.load(ckpt_dir / 'ac_weights_last.pt', map_location='cpu')
            self.assertTrue(all(torch.equal(restored_state[k], valid_state[k]) for k in valid_state))
            self.assertTrue((ckpt_dir / 'body_latest.jit').is_file())
            self.assertTrue((ckpt_dir / 'adaptation_module_latest.jit').is_file())

    def test_validation_stop_keeps_rollback_and_reports_export(self):
        from io import StringIO
        from ml_logger import logger
        from go1_gym_learn.ppo_cse import Runner, RunnerArgs
        from go1_gym_learn.ppo_cse.actor_critic import AC_Args

        validation_cls = _load_by_path('t3_training_script', 'scripts/train.py').Validation
        for worker_failed, iterations in ((True, 1), (False, 3)):
            with self.subTest(worker_failed=worker_failed), tempfile.TemporaryDirectory() as tmp, patch.dict(
                os.environ, WTW_TARGET_KL='0', WTW_REFERENCE_KL_WEIGHT='0',
                WTW_REFERENCE_KL_MAX='1e-12' if worker_failed else '100',
            ), patch.multiple(
                AC_Args, actor_hidden_dims=[16], critic_hidden_dims=[16], adaptation_module_branch_hidden_dims=[8],
            ), patch.multiple(
                RunnerArgs, num_steps_per_env=2, save_video_interval=0, save_interval=2,
            ):
                torch.manual_seed(0)
                run_dir = Path(tmp)
                logger.configure(prefix='test-kl-validation', root=tmp)
                runner = Runner(self.FakeEnv(), device='cpu', checkpoint_dir=run_dir / 'checkpoints')
                validation = validation_cls(run_dir=run_dir, stream=StringIO(), every=100, patience=0,
                                            seed=0, num_envs=1, timeout_s=1, straightness_weight=0,
                                            speed_range=(0.1, 0.6))
                if worker_failed:
                    validation.failure = {'reason': 'worker failed'}
                episodes = None if worker_failed else [
                    {'status': 'success', 'time_to_3m_s': 7, 'max_cross_track_m': 0.1},
                ]

                def arm_gate(metrics):
                    if metrics['iteration'] == 2:
                        runner.alg.reference_kl_max = 1e-12

                with patch.object(validation, 'evaluate', return_value=episodes) as evaluate:
                    runner.learn(num_learning_iterations=iterations, iteration_callback=arm_gate,
                                 validation=validation)
                evaluate.assert_called_once()
                checkpoint = runner.last_valid_checkpoint
                self.assertEqual(checkpoint.name, f'ac_weights_{iterations - 1:06d}.pt')
                self.assertEqual((checkpoint.parent / 'ac_weights_last.pt').read_bytes(), checkpoint.read_bytes())
                self.assertTrue(runner.rejected_checkpoint.is_file())
                summary = validation.summary(iterations=runner.current_learning_iteration, requested=iterations,
                                             kl_stop_checkpoint=checkpoint)
                self.assertEqual(summary['selected_iteration'], iterations - 1)
                self.assertEqual(run_dir / summary['selected_checkpoint'], checkpoint)
                self.assertEqual(run_dir / summary['last_trained_checkpoint'], checkpoint)


def _load_forward_env_class():
    """Load T3ForwardEnv on CPU: stub isaacgym and the LeggedRobot base so the
    module imports without Isaac Gym; the methods under test never touch them."""
    import types
    if 'isaacgym' not in sys.modules:
        isaacgym_stub = types.ModuleType('isaacgym')
        torch_utils = types.ModuleType('isaacgym.torch_utils')
        torch_utils.quat_apply = lambda q, v: v
        torch_utils.normalize = lambda v: v / v.norm(dim=-1, keepdim=True).clamp_min(1e-8)
        # legged_robot does `from isaacgym.torch_utils import *`; give the stub
        # an explicit export list so the star import is well-defined.
        torch_utils.__all__ = ['quat_apply', 'normalize']
        isaacgym_stub.torch_utils = torch_utils
        # legged_robot imports these names at module level; the tests never
        # call into them, empty stand-ins are enough.
        isaacgym_stub.gymtorch = types.ModuleType('isaacgym.gymtorch')
        isaacgym_stub.gymapi = types.ModuleType('isaacgym.gymapi')
        isaacgym_stub.gymutil = types.ModuleType('isaacgym.gymutil')
        isaacgym_stub.terrain_utils = types.ModuleType('isaacgym.terrain_utils')
        sys.modules['isaacgym'] = isaacgym_stub
        sys.modules['isaacgym.torch_utils'] = torch_utils
    import go1_gym.envs.base.legged_robot as legged_robot_module
    import go1_gym.envs.go1.velocity_tracking as velocity_tracking_module

    class _StubLeggedRobot:
        def compute_reward(self):
            # Mirror LeggedRobot.compute_reward: zero the buffers, run every
            # registered reward-scale term (scale already includes dt), then
            # clip. The subclass registers course/straightness terms here.
            self.rew_buf[:] = 0.
            self.rew_buf_pos[:] = 0.
            self.rew_buf_neg[:] = 0.
            for name in getattr(self, 'reward_names', []):
                idx = self.reward_names.index(name)
                rew = self.reward_functions[idx]() * self.reward_scales[name]
                self.rew_buf += rew
                if torch.sum(rew) >= 0:
                    self.rew_buf_pos += rew
                else:
                    self.rew_buf_neg += rew
                self.episode_sums[name] += rew
                self.command_sums[name] += rew
            cfg = getattr(self, 'cfg', None)
            rewards_cfg = getattr(cfg, 'rewards', None) if cfg is not None else None
            if rewards_cfg is not None and getattr(rewards_cfg, 'only_positive_rewards', False):
                self.rew_buf[:] = torch.clip(self.rew_buf[:], min=0.)
            elif rewards_cfg is not None and getattr(rewards_cfg, 'only_positive_rewards_ji22_style', False):
                self.rew_buf[:] = self.rew_buf_pos[:] * torch.exp(
                    self.rew_buf_neg[:] / rewards_cfg.sigma_rew_neg)
            self.episode_sums['total'] += self.rew_buf

        def _prepare_reward_function(self):
            # Upstream registers the base reward_scales; the stub has none.
            # The subclass must call this first, then register its own terms.
            return None

        def step(self, actions):
            # Mimic LeggedRobot.step: commands are resampled BEFORE the reward
            # is computed, so self.commands already holds the NEXT command.
            self.commands = self.next_commands
            self.compute_reward()
            return None, None, self.rew_buf.clone(), None, {}

    original_robot = legged_robot_module.LeggedRobot
    original_easy = velocity_tracking_module.VelocityTrackingEasyEnv
    legged_robot_module.LeggedRobot = _StubLeggedRobot
    velocity_tracking_module.VelocityTrackingEasyEnv = _StubLeggedRobot
    try:
        module = _load_by_path('t3_forward_env_under_test', 'go1_gym/envs/go1/t3_forward_env.py')
        return module.T3ForwardEnv
    finally:
        legged_robot_module.LeggedRobot = original_robot
        velocity_tracking_module.VelocityTrackingEasyEnv = original_easy


class PreStepCommandReward(unittest.TestCase):
    """Course-tracking penalty must score the command the robot acted on, not
    the command resampled inside LeggedRobot.step before compute_reward."""

    def _make_env(self, cls, acted_command, next_command, velocity):
        env = cls.__new__(cls)
        env.commands = torch.tensor([[acted_command], [acted_command]])
        env.next_commands = torch.tensor([[next_command], [next_command]])
        env.course_forward_velocity = torch.tensor([velocity, velocity])
        env.rew_buf = torch.zeros(2)
        env.rew_buf_pos = torch.zeros(2)
        env.rew_buf_neg = torch.zeros(2)
        env.episode_sums = {'total': torch.zeros(2)}
        env.course_tracking_weight = 1.0
        env.course_step_weight = 1.0
        env.course_reward_mode = 'post_clip'
        env.course_tracking_sigma = SIGMA
        env.straightness_step_weight = 0.0
        env.straightness_pre_clip = False
        env.command_warmup_active = False
        env._step_forward_command = None
        # Fields T3ForwardEnv.step reads for the rollout ledger / target pacing.
        env.target_substep = 0
        env.target_ticks = 2
        env.extras = {}
        env.env_command_bins = torch.zeros(2)
        env.time_out_buf = torch.zeros(2, dtype=torch.bool)
        env.num_train_envs = 2
        env.base_lin_vel = torch.zeros(2, 3)
        env.base_lin_vel[:, 0] = velocity
        env.lateral_offset = torch.zeros(2)
        env.heading_error = torch.zeros(2)
        # Geometry compute_reward reads: robot on the +x course at the origin,
        # upright, moving at `velocity` along the course.
        env.base_pos = torch.zeros(2, 3)
        env.base_quat = torch.tensor([[0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 1.0]])
        env.forward_vec = torch.tensor([[1.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
        env.course_origin_xy = torch.zeros(2, 2)
        env.course_forward_xy = torch.tensor([[1.0, 0.0], [1.0, 0.0]])
        env.root_states = torch.zeros(2, 13)
        env.root_states[:, 7] = velocity
        env.projected_gravity = torch.tensor([[0.0, 0.0, -1.0], [0.0, 0.0, -1.0]])
        env.validation_active = False
        return env

    def test_penalty_uses_pre_step_command_on_resampling_step(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls, acted_command=0.4, next_command=0.2, velocity=0.4)
        _, _, _, info = env.step(torch.zeros(2, 2))
        # Robot moved exactly at the acted-on command: zero penalty even though
        # self.commands now holds the next (0.2) command.
        self.assertAlmostEqual(float(env.rew_buf[0]), 0.0, places=7)
        self.assertTrue(torch.equal(env._step_forward_command, torch.tensor([0.4, 0.4])))
        # The rollout ledger also reports the acted-on command.
        self.assertTrue(torch.equal(info['forward_command'], torch.tensor([0.4, 0.4])))

    def test_penalty_matches_pre_step_error_not_post_step(self):
        cls = _load_forward_env_class()
        # Acted-on command 0.4, robot at 0.4: zero error. The resampled next
        # command is -0.6, so scoring against it would give error 1.0 (full
        # penalty). The penalty is sign-symmetric, hence the asymmetric setup.
        env = self._make_env(cls, acted_command=0.4, next_command=-0.6, velocity=0.4)
        env.step(torch.zeros(2, 2))
        self.assertAlmostEqual(float(env.rew_buf[0]), 0.0, places=7)
        wrong = course_reward.course_tracking_penalty(torch.tensor([1.0]), SIGMA)[0]
        self.assertGreater(float(wrong), 0.9)
        self.assertNotAlmostEqual(float(env.rew_buf[0]), -float(wrong), places=6)

    def test_fallback_when_no_step_captured(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls, acted_command=0.4, next_command=0.4, velocity=0.3)
        env.compute_reward()  # direct call without step(): fall back to self.commands
        expected = course_reward.course_tracking_penalty(torch.tensor([-0.1]), SIGMA)[0]
        self.assertAlmostEqual(float(env.rew_buf[0]), -float(expected), places=6)


class CourseBonusShape(unittest.TestCase):
    """D2/D4/D6/D9: positive exp(-e^2/sigma) bonus on course-frame speed."""

    def test_bonus_plus_penalty_equals_one(self):
        errors = torch.tensor([-0.6, -0.1, 0.0, 0.05, 0.2, 0.5, 2.0])
        bonus = course_reward.course_tracking_bonus(errors, SIGMA)
        penalty = course_reward.course_tracking_penalty(errors, SIGMA)
        self.assertTrue(torch.allclose(bonus + penalty, torch.ones_like(bonus), atol=1e-6))

    def test_max_at_zero_error_bounded(self):
        errors = torch.linspace(-2.0, 2.0, 81)
        bonus = course_reward.course_tracking_bonus(errors, SIGMA)
        self.assertEqual(int(bonus.argmax()), 40)
        self.assertAlmostEqual(float(bonus[40]), 1.0, places=7)
        self.assertTrue(bool((bonus > 0.0).all()))
        self.assertTrue(bool((bonus <= 1.0).all()))

    def test_monotone_decreasing_in_abs_error(self):
        errors = torch.linspace(0.0, 2.0, 41)
        bonus = course_reward.course_tracking_bonus(errors, SIGMA)
        self.assertTrue(bool((bonus[1:] < bonus[:-1]).all()))

    def test_sign_symmetry_and_default_sigma(self):
        errors = torch.tensor([0.1, 0.3, 0.6])
        self.assertTrue(torch.allclose(course_reward.course_tracking_bonus(errors, SIGMA),
                                       course_reward.course_tracking_bonus(-errors, SIGMA)))
        self.assertTrue(torch.allclose(course_reward.course_tracking_bonus(errors),
                                       course_reward.course_tracking_bonus(errors, SIGMA)))

    def test_wider_sigma_is_flatter_near_zero(self):
        # D9: sigma=0.5 weakens the gradient at small errors vs sigma=0.25.
        small = torch.tensor([0.1])
        narrow = course_reward.course_tracking_bonus(small, 0.25)
        wide = course_reward.course_tracking_bonus(small, 0.5)
        self.assertGreater(float(wide[0]), float(narrow[0]))


class MatrixRewardModes(unittest.TestCase):
    """D1/D2/D3 reward placement in T3ForwardEnv: registered reward-scale terms
    flow through rew_buf_pos/neg BEFORE clipping; post_clip stays pilot v2."""

    def _make_env(self, cls, mode, velocity=0.3, command=0.4, weight=1.0,
                  straightness_weight=0.0, straightness_pre_clip=False,
                  dt=1.0, clip='none'):
        env = cls.__new__(cls)
        env.commands = torch.tensor([[command], [command]])
        env.next_commands = torch.tensor([[command], [command]])
        env.course_forward_velocity = torch.tensor([velocity, velocity])
        env.rew_buf = torch.zeros(2)
        env.rew_buf_pos = torch.zeros(2)
        env.rew_buf_neg = torch.zeros(2)
        env.episode_sums = {'total': torch.zeros(2)}
        env.course_tracking_weight = weight
        env.course_step_weight = weight * dt
        env.course_reward_mode = mode
        env.course_tracking_sigma = SIGMA
        env.straightness_weight = straightness_weight
        env.straightness_step_weight = straightness_weight * dt
        env.straightness_pre_clip = straightness_pre_clip
        env.command_warmup_active = False
        env._step_forward_command = None
        env.target_substep = 0
        env.target_ticks = 2
        env.extras = {}
        env.env_command_bins = torch.zeros(2)
        env.time_out_buf = torch.zeros(2, dtype=torch.bool)
        env.num_train_envs = 2
        env.base_lin_vel = torch.zeros(2, 3)
        env.base_lin_vel[:, 0] = velocity
        env.lateral_offset = torch.zeros(2)
        env.heading_error = torch.zeros(2)
        env.base_pos = torch.zeros(2, 3)
        env.base_quat = torch.tensor([[0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 1.0]])
        env.forward_vec = torch.tensor([[1.0, 0.0, 0.0], [1.0, 0.0, 0.0]])
        env.course_origin_xy = torch.zeros(2, 2)
        env.course_forward_xy = torch.tensor([[1.0, 0.0], [1.0, 0.0]])
        env.root_states = torch.zeros(2, 13)
        env.root_states[:, 7] = velocity
        env.projected_gravity = torch.tensor([[0.0, 0.0, -1.0], [0.0, 0.0, -1.0]])
        env.validation_active = False
        # Register the design-matrix terms exactly as _prepare_reward_function
        # does, so compute_reward exercises the real reward-scale loop.
        env.dt = dt
        env.num_envs = 2
        env.device = 'cpu'
        env.reward_scales = {}
        env.reward_names = []
        env.reward_functions = []
        env.command_sums = {}
        env.episode_sums_eval = {}
        env._prepare_reward_function()
        env.cfg = type('Cfg', (), {})()
        env.cfg.rewards = type('Rewards', (), {})()
        env.cfg.rewards.only_positive_rewards = (clip == 'positive')
        env.cfg.rewards.only_positive_rewards_ji22_style = (clip == 'ji22')
        env.cfg.rewards.sigma_rew_neg = 0.02
        return env

    def test_bonus_mode_adds_positive_term(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls, 'bonus', velocity=0.4, command=0.4)
        env.compute_reward()
        # Zero error -> full bonus; positive, never subtracted post-hoc.
        self.assertAlmostEqual(float(env.rew_buf[0]), 1.0, places=6)
        env2 = self._make_env(cls, 'bonus', velocity=0.2, command=0.4)
        env2.compute_reward()
        expected = course_reward.course_tracking_bonus(torch.tensor([-0.2]), SIGMA)[0]
        self.assertAlmostEqual(float(env2.rew_buf[0]), float(expected), places=6)
        self.assertGreater(float(env2.rew_buf[0]), 0.0)

    def test_pre_clip_mode_penalty_shape_is_positive_magnitude(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls, 'pre_clip', velocity=0.2, command=0.4)
        # The registered scale is negative; the raw term is the POSITIVE
        # penalty magnitude 1-exp so the product is a penalty (no double neg).
        raw = env._reward_course_tracking()
        expected = course_reward.course_tracking_penalty(torch.tensor([-0.2]), SIGMA)
        self.assertTrue(torch.allclose(raw, expected.expand(2), atol=1e-6))
        self.assertTrue(bool((raw >= 0.0).all()))
        self.assertLess(env.reward_scales['course_tracking'], 0.0)

    def test_post_clip_mode_matches_pilot_v2(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls, 'post_clip', velocity=0.2, command=0.4)
        env.compute_reward()
        expected = course_reward.course_tracking_penalty(torch.tensor([-0.2]), SIGMA)[0]
        self.assertAlmostEqual(float(env.rew_buf[0]), -float(expected), places=6)

    def test_off_mode_no_course_term(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls, 'off', velocity=0.2, command=0.4)
        env.compute_reward()
        self.assertAlmostEqual(float(env.rew_buf[0]), 0.0, places=7)

    def test_unknown_mode_rejected(self):
        cls = _load_forward_env_class()
        env = cls.__new__(cls)
        # __init__ validates the mode before touching the simulator, so a bad
        # mode raises without any Isaac Gym setup.
        with self.assertRaises(ValueError):
            env.__init__(course_reward_mode='bogus')
        with self.assertRaises(ValueError):
            env.__init__(course_tracking_sigma=0.0)
        with self.assertRaises(ValueError):
            env.__init__(command_curriculum_iters=5)

    def test_reward_registration_scales_and_ledgers(self):
        cls = _load_forward_env_class()
        env = cls.__new__(cls)
        env.dt = 0.02
        env.num_envs = 2
        env.device = 'cpu'
        env.course_tracking_weight = 1.0
        env.course_reward_mode = 'bonus'
        env.course_tracking_sigma = SIGMA
        env.straightness_weight = 0.25
        env.straightness_pre_clip = True
        env.reward_scales = {}
        env.reward_names = []
        env.reward_functions = []
        env.episode_sums = {}
        env.episode_sums_eval = {}
        env.command_sums = {}
        # Stub the base preparation: the subclass must call it first, then
        # register its own terms with dt applied exactly once.
        called = []
        env_super = cls.__mro__[1]
        original = env_super._prepare_reward_function
        env_super._prepare_reward_function = lambda self: called.append(True)
        try:
            env._prepare_reward_function()
        finally:
            env_super._prepare_reward_function = original
        self.assertEqual(called, [True])
        self.assertAlmostEqual(env.reward_scales['course_tracking'], 1.0 * 0.02, places=9)
        self.assertAlmostEqual(env.reward_scales['straightness'], -0.25 * 0.02, places=9)
        self.assertIn('course_tracking', env.reward_names)
        self.assertIn('straightness', env.reward_names)
        for ledger in (env.episode_sums, env.command_sums):
            self.assertIn('course_tracking', ledger)
            self.assertIn('straightness', ledger)
        self.assertTrue(bool((env.episode_sums_eval['course_tracking'] == -1.0).all()))

    def test_pre_clip_registration_is_negative(self):
        cls = _load_forward_env_class()
        env = cls.__new__(cls)
        env.dt = 0.02
        env.num_envs = 2
        env.device = 'cpu'
        env.course_tracking_weight = 1.0
        env.course_reward_mode = 'pre_clip'
        env.course_tracking_sigma = SIGMA
        env.straightness_weight = 0.0
        env.straightness_pre_clip = False
        env.reward_scales = {}
        env.reward_names = []
        env.reward_functions = []
        env.episode_sums = {}
        env.episode_sums_eval = {}
        env.command_sums = {}
        env_super = cls.__mro__[1]
        original = env_super._prepare_reward_function
        env_super._prepare_reward_function = lambda self: None
        try:
            env._prepare_reward_function()
        finally:
            env_super._prepare_reward_function = original
        self.assertAlmostEqual(env.reward_scales['course_tracking'], -1.0 * 0.02, places=9)
        self.assertNotIn('straightness', env.reward_scales)

    def test_straightness_pre_clip_skips_post_hoc_subtraction(self):
        cls = _load_forward_env_class()
        # compute_reward recomputes lateral_offset from base_pos displacement,
        # so drive the geometry: 0.36 m off the +x course -> lateral_sq=0.36,
        # cost = 1 - 0.5*(1/1.36 + 1) ≈ 0.1324.
        env = self._make_env(cls, 'off', straightness_weight=0.25, straightness_pre_clip=True)
        env.base_pos[:, 1] = 0.36
        env.compute_reward()
        # Pre-clip straightness is a registered reward term (stub loop runs it
        # only if registered); with mode 'off' and pre_clip=True the term IS
        # registered, so it lands in rew_buf via the loop, NOT post-hoc.
        expected = -0.25 * (1 - 0.5 * (1 / 1.36 + 1.0))
        self.assertAlmostEqual(float(env.rew_buf[0]), expected, places=5)
        env2 = self._make_env(cls, 'off', straightness_weight=0.25, straightness_pre_clip=False)
        env2.base_pos[:, 1] = 0.36
        env2.compute_reward()
        # Post-hoc path subtracts the same cost after the (empty) base loop.
        self.assertAlmostEqual(float(env2.rew_buf[0]), expected, places=5)
        self.assertLess(float(env2.rew_buf[0]), 0.0)

    def test_pre_clip_penalty_lands_before_ji22_clipping(self):
        cls = _load_forward_env_class()
        # D1: with ji22 clipping the penalty enters rew_buf_neg and is scaled
        # by exp(neg/sigma_rew_neg) — NOT subtracted raw after the clip.
        env = self._make_env(cls, 'pre_clip', velocity=0.2, command=0.4, clip='ji22')
        env.compute_reward()
        penalty = float(course_reward.course_tracking_penalty(torch.tensor([-0.2]), SIGMA)[0])
        # No positive terms registered: shaped reward = 0 * exp(-penalty/0.02) = 0.
        self.assertAlmostEqual(float(env.rew_buf[0]), 0.0, places=6)
        self.assertAlmostEqual(float(env.rew_buf_neg[0]), -penalty, places=6)
        # Add a positive base-like term and confirm the penalty compresses it
        # multiplicatively (the D1 fix), not subtractively.
        env2 = self._make_env(cls, 'pre_clip', velocity=0.2, command=0.4, clip='ji22')
        env2.reward_scales['walking'] = 1.0
        env2.reward_names.append('walking')
        env2.reward_functions.append(lambda: torch.ones(2))
        env2.episode_sums['walking'] = torch.zeros(2)
        env2.command_sums['walking'] = torch.zeros(2)
        env2.compute_reward()
        self.assertAlmostEqual(float(env2.rew_buf[0]), 1.0 * math.exp(-penalty / 0.02), places=6)

    def test_d1_only_positive_clip_at_zero(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls, 'pre_clip', velocity=0.2, command=0.4, clip='positive')
        env.compute_reward()
        # only_positive_rewards=True: total clipped at zero, no exp compression.
        self.assertAlmostEqual(float(env.rew_buf[0]), 0.0, places=7)


class CommandCurriculum(unittest.TestCase):
    """D5: warmup band [min, max] for the first N iterations, then full range."""

    def _make_env(self, cls, low=0.1, high=0.6, warmup_min=0.4, num_train=2, num_eval=1):
        env = cls.__new__(cls)
        env.cfg = type('Cfg', (), {})()
        env.cfg.commands = type('Commands', (), {})()
        env.cfg.commands.lin_vel_x = [low, high]
        env.command_curriculum_min = warmup_min
        env.command_warmup_active = False
        env.num_train_envs = num_train
        env.num_eval_envs = num_eval
        env.device = 'cpu'
        env.trot_command = torch.zeros(15)
        env.commands = torch.zeros(num_train + num_eval, 15)
        env.command_sums = {'x': torch.zeros(num_train + num_eval)}
        return env

    def test_warmup_samples_fast_band(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls)
        env.set_command_warmup(True)
        self.assertTrue(env.command_warmup_active)
        torch.manual_seed(0)
        env._resample_commands(torch.arange(3))
        train = env.commands[:2, 0]
        self.assertTrue(bool((train >= 0.4 - 1e-6).all()))
        self.assertTrue(bool((train <= 0.6 + 1e-6).all()))
        # Eval lanes keep the validation command regardless of warmup.
        self.assertAlmostEqual(float(env.commands[2, 0]), cls.VALIDATION_SPEED_MPS, places=6)

    def test_warmup_off_samples_full_band(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls)
        env.set_command_warmup(False)
        self.assertFalse(env.command_warmup_active)
        torch.manual_seed(0)
        env._resample_commands(torch.arange(3))
        train = env.commands[:2, 0]
        self.assertTrue(bool((train >= 0.1 - 1e-6).all()))
        self.assertTrue(bool((train <= 0.6 + 1e-6).all()))

    def test_set_command_warmup_requires_min(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls, warmup_min=None)
        env.set_command_warmup(True)
        self.assertFalse(env.command_warmup_active)

    def test_empty_env_ids_noop(self):
        cls = _load_forward_env_class()
        env = self._make_env(cls)
        env.set_command_warmup(True)
        before = env.commands.clone()
        env._resample_commands(torch.zeros(0, dtype=torch.long))
        self.assertTrue(torch.equal(env.commands, before))


class FrozenAdaptation(unittest.TestCase):
    """D6/D8: WTW_ADAPTATION_LR=0 skips the supervised adaptation step entirely."""

    def tearDown(self):
        from go1_gym_learn.ppo_cse.ppo import PPO_Args
        PPO_Args.adaptation_module_learning_rate = 1e-3
        for key in ('WTW_TARGET_KL', 'WTW_REFERENCE_KL_MAX', 'WTW_REFERENCE_KL_WEIGHT'):
            os.environ.pop(key, None)

    def test_zero_lr_skips_adaptation_optimizer(self):
        ppo = _make_ppo(adaptation_lr=0.0, lr=1e-3)
        before = [p.clone() for p in ppo.actor_critic.adaptation_module.parameters()]
        stepped = []
        ppo.adaptation_module_optimizer.step = lambda *a, **k: stepped.append(True)
        _fill_rollout(ppo)
        ppo.update()
        self.assertEqual(stepped, [])
        after = list(ppo.actor_critic.adaptation_module.parameters())
        # PPO gradients still flow through the module, so weights MAY move via
        # the policy optimizer; the supervised pathway must not have stepped.
        self.assertTrue(all(torch.isfinite(p).all() for p in after))

    def test_positive_lr_steps_adaptation_optimizer(self):
        ppo = _make_ppo(adaptation_lr=1e-3, lr=1e-3)
        stepped = []
        original = ppo.adaptation_module_optimizer.step
        def counting_step(*a, **k):
            stepped.append(True)
            return original(*a, **k)
        ppo.adaptation_module_optimizer.step = counting_step
        _fill_rollout(ppo)
        ppo.update()
        self.assertGreater(len(stepped), 0)

    def test_frozen_module_still_produces_latents(self):
        ppo = _make_ppo(adaptation_lr=0.0)
        hist = torch.randn(4, 12)
        latent = ppo.actor_critic.get_student_latent(hist)
        self.assertEqual(tuple(latent.shape), (4, 3))
        self.assertTrue(bool(torch.isfinite(latent).all()))


class SoftReferenceAnchor(unittest.TestCase):
    """D7: reference_kl_weight adds a soft loss term ON TOP of the hard gate."""

    def tearDown(self):
        for key in ('WTW_TARGET_KL', 'WTW_REFERENCE_KL_MAX', 'WTW_REFERENCE_KL_WEIGHT'):
            os.environ.pop(key, None)

    def test_weight_creates_reference_snapshot(self):
        ppo = _make_ppo(reference_kl_max=0.0, reference_kl_weight=0.01)
        self.assertIsNotNone(ppo.reference_policy)
        self.assertEqual(ppo.reference_kl_weight, 0.01)
        self.assertEqual(ppo.reference_kl_max, 0.0)

    def test_weight_and_gate_coexist(self):
        ppo = _make_ppo(reference_kl_max=0.05, reference_kl_weight=0.01, lr=0.05)
        _fill_rollout(ppo)
        ppo.update()
        self.assertIsNotNone(ppo.last_reference_kl)
        self.assertGreaterEqual(ppo.last_reference_kl, 0.0)
        # The gate is per-update (reference_kl_sum resets each update), so a
        # single large-LR update can trip it even though the weight is soft.
        self.assertIn('ppo_reference_kl_stop', ppo.last_update_metrics)

    def test_gate_is_per_update_not_accumulated(self):
        # reference_kl_sum is a local reset to 0 at the start of EVERY update()
        # (ppo.py), so the reported KL measures drift from the frozen anchor
        # within that update only — it never carries a running total across
        # updates. Freeze both optimizers (lr=0, adaptation_lr=0) and drive the
        # policy mean by hand; then the reported KL equals the analytic KL to
        # the anchor averaged over the SAME minibatches the update visits.
        from go1_gym_learn.ppo_cse.ppo import gaussian_kl_mean, PPO_Args
        ppo = _make_ppo(reference_kl_max=1e9, reference_kl_weight=0.0, lr=0.0,
                        adaptation_lr=0.0)

        def report_kl():
            _fill_rollout(ppo, seed=7)
            ppo.update()
            return ppo.last_reference_kl

        def analytic_kl():
            # Reproduce the update's minibatch traversal exactly; with frozen
            # weights the current distribution is identical on every pass.
            total, count = 0.0, 0
            gen = ppo.storage.mini_batch_generator(PPO_Args.num_mini_batches,
                                                   PPO_Args.num_learning_epochs)
            for batch in gen:
                obs_history_batch = batch[3]
                with torch.no_grad():
                    ppo.actor_critic.update_distribution(obs_history_batch)
                    ppo.reference_policy.update_distribution(obs_history_batch)
                    total += gaussian_kl_mean(ppo.reference_policy.action_mean,
                                              ppo.reference_policy.action_std,
                                              ppo.actor_critic.action_mean,
                                              ppo.actor_critic.action_std).item()
                count += 1
            return total / max(1, count)

        # Baseline: policy == anchor -> KL ~ 0.
        kl0 = report_kl()
        self.assertLess(kl0, 1e-4)
        # Shift the policy mean away from the frozen anchor.
        with torch.no_grad():
            for p in ppo.actor_critic.actor_body.parameters():
                p.add_(0.05)
        kl1 = report_kl()
        self.assertGreater(kl1, kl0)
        self.assertAlmostEqual(kl1, analytic_kl(), delta=0.05 * max(kl1, 1e-6))
        # Shift by the SAME amount again: distance to the anchor doubles, so a
        # per-update gate reports ~4x the KL (mean-shift term is quadratic).
        # An accumulated gate would instead report ~2x (kl1 + increment).
        with torch.no_grad():
            for p in ppo.actor_critic.actor_body.parameters():
                p.add_(0.05)
        kl2 = report_kl()
        self.assertGreater(kl2, 3.0 * kl1)
        self.assertAlmostEqual(kl2, analytic_kl(), delta=0.05 * max(kl2, 1e-6))


if __name__ == '__main__':
    unittest.main(verbosity=2)
