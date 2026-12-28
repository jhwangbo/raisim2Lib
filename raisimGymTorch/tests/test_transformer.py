import argparse
from pathlib import Path
import tempfile
import unittest

import numpy as np
import torch

from raisimGymTorch.env.bin import rsg_anymal_terrain, rsg_anymal_transformer
from raisimGymTorch.env.envs.rsg_anymal_transformer.runner import Rollout
from raisimGymTorch.env.envs.rsg_anymal_transformer.transformer import (
    TransformerActor, advance, load_actor, make_env, student_features,
)


class TransformerTest(unittest.TestCase):
    def make_group(self, n, offset=0):
        args = argparse.Namespace(envs=n, threads=1, seed=11, command=None, render=False)
        env, dt = make_env(args, 'feet', offset=offset)
        self.addCleanup(env.close)
        self.assertEqual(dt, .01)
        env.reset()
        return env

    def test_native_student_and_teacher_observations(self):
        env = self.make_group(4)
        self.assertIsInstance(env.wrapper, rsg_anymal_transformer.RaisimGymEnv)
        self.assertNotIsInstance(env.wrapper, rsg_anymal_terrain.RaisimGymEnv)
        self.assertEqual((env.num_obs, env.num_critic_obs, env.num_acts), (100, 103, 12))
        for _ in range(10):
            _, _, obs = env.step_and_observe(np.zeros((4, 12), dtype=np.float32), False)
            np.testing.assert_allclose(obs, student_features(env.observe_critic()), atol=1e-6)
        self.assertGreater(np.linalg.norm(env.observe_critic()[:, 15:18]), .01)

    def test_overlap_partitions_match_the_single_group(self):
        whole = self.make_group(4)
        groups = [self.make_group(2), self.make_group(2, offset=2)]
        for _ in range(2):
            expected = whole.observe_critic()
            np.testing.assert_array_equal(np.concatenate([g.observe_critic() for g in groups]), expected)
            self.assertFalse(np.array_equal(expected[:2], expected[2:]))
            for env in [whole, *groups]:
                env.curriculum_callback()
                env.reset()

    def test_reset_replaces_only_the_terminated_history(self):
        history = torch.arange(12).view(2, 3, 2)
        obs = torch.tensor([[12, 13], [14, 15]])
        result = advance(history, obs, torch.tensor([True, False]))
        torch.testing.assert_close(result[0], obs[0].expand(3, -1))
        torch.testing.assert_close(result[1, :-1], history[1, 1:])
        torch.testing.assert_close(result[1, -1], obs[1])

    def test_uses_history(self):
        torch.manual_seed(1)
        actor = TransformerActor(100, 12, width=32)
        x = torch.randn(2, 8, 100)
        original = actor(x)
        x[0, :-1, :] = 0
        changed = actor(x)
        self.assertFalse(torch.allclose(changed[0], original[0]))
        torch.testing.assert_close(changed[1], original[1])

    def test_checkpoint_and_original_velocity_layout(self):
        for legacy in (False, True):
            cfg = dict(obs_dim=100, act_dim=12, history=8, width=32, expansion=2)
            actor = TransformerActor(**cfg)
            if legacy:
                cfg.pop('expansion')
                cfg['obs_dim'] = 103
            x = torch.randn(1, 8, 100)
            mean = torch.arange(cfg['obs_dim'], dtype=torch.float32)
            with tempfile.TemporaryDirectory() as tmp:
                path = Path(tmp) / 'actor.pt'
                torch.save(dict(model=actor.state_dict(), config=cfg, mean=mean, var=torch.ones_like(mean)), path)
                loaded, state = load_actor(path, 'cpu')
                self.assertEqual(state['mean'].shape, (100,))
                self.assertEqual(state['mean'][15], 18 if legacy else 15)
                torch.testing.assert_close(loaded(x), actor(x))

    @unittest.skipUnless(torch.cuda.is_available(), 'CUDA required for graph replay')
    def test_replayed_teacher_retains_normalization(self):
        env = self.make_group(2)
        cfg = dict(obs_dim=100, act_dim=12, history=8, width=32)
        actor = TransformerActor(**cfg).cuda()
        teacher = torch.nn.Linear(103, 12).cuda()
        stats = [np.full(103, x, dtype=np.float32) for x in (.2, 4.)]
        share = torch.zeros((), device='cuda')
        group = Rollout(env, actor, teacher, stats, cfg, share, torch.device('cuda'))
        group.reset(0)
        windows = torch.empty(2, 8, 100, device='cuda')
        labels = torch.empty(2, 12, device='cuda')
        for step in range(3):
            raw = torch.tensor(env.observe_critic(), device='cuda')
            expected = teacher((raw - .2) / 2.)
            share.fill_(float(step > 0))
            group.launch(windows, labels)
            group.step()
            torch.testing.assert_close(labels, expected)
            prediction = actor(windows) if step else expected
            torch.testing.assert_close(group.action, prediction.cpu())
