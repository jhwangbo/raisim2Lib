"""Temporal ANYmal policy and simulator construction shared by runner and tester."""

import io
from pathlib import Path

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from ruamel.yaml import YAML


TASK = Path(__file__).resolve().parent
BODY_VELOCITY = slice(15, 18)


def settings():
    return YAML(typ='safe').load((TASK / 'cfg.yaml').read_text())


def student_features(x):
    return np.concatenate((x[..., :BODY_VELOCITY.start], x[..., BODY_VELOCITY.stop:]), axis=-1)


class Block(nn.Module):
    def __init__(self, width, expansion):
        super().__init__()
        self.norm = nn.LayerNorm(width)
        self.qkv = nn.Linear(width, 3 * width)
        self.out = nn.Linear(width, width)
        self.ff = nn.Sequential(nn.LayerNorm(width), nn.Linear(width, expansion * width),
                                nn.GELU(approximate='tanh' if expansion == 4 else 'none'), nn.Linear(expansion * width, width))

    def forward(self, x):
        n, steps, width = x.shape
        q, k, v = self.qkv(self.norm(x)).view(n, steps, 3, 4, width // 4).permute(2, 0, 3, 1, 4).unbind()
        y = F.scaled_dot_product_attention(q, k, v, is_causal=True)
        x = x + self.out(y.transpose(1, 2).reshape(n, steps, width))
        return x + self.ff(x)


class TransformerActor(nn.Module):
    """Map an oldest-first window of normalized measurements to joint target offsets."""

    def __init__(self, obs_dim, act_dim, history=8, width=256, expansion=4):
        super().__init__()
        self.embed = nn.Linear(obs_dim, width)
        self.position = nn.Parameter(torch.randn(history, width) * 0.04)
        self.blocks = nn.Sequential(Block(width, expansion), Block(width, expansion))
        self.head = nn.Linear(width, act_dim)

    def forward(self, history):
        encoded = self.blocks(self.embed(history) + self.position)
        return self.head(encoded[:, -1])


def advance(history, obs, done):
    """Pad with the reset observation so no token belongs to a previous episode."""
    shifted = torch.cat((history[:, 1:], obs[:, None]), dim=1)
    return torch.where(done[:, None, None], obs[:, None], shifted)


def make_env(args, scan, level=None, offset=0):
    from raisimGymTorch.env.RaisimGymVecEnv import RaisimGymVecEnv
    from raisimGymTorch.env.bin import rsg_anymal_transformer

    yaml = YAML(typ="safe")
    cfg = settings()['environment']
    cfg.update(num_envs=args.envs, num_threads=args.threads, render=args.render, height_scan=scan)
    cfg['terrain']['seed'] = args.seed
    if level is None:
        cfg['terrain'].update(levels=1, randomize_every_n=1)
    elif not 0 <= level < cfg['terrain']['levels']:
        raise ValueError(f"Terrain level must be in [0, {cfg['terrain']['levels'] - 1}]")
    else:
        cfg['terrain_state'] = dict(level=level)
    if args.command is not None:
        cfg['command']['fixed'] = dict(zip(('forward', 'lateral', 'yaw_rate'), args.command))
    stream = io.StringIO()
    yaml.default_flow_style = False
    yaml.dump(cfg, stream)
    impl = rsg_anymal_transformer.RaisimGymEnv(str(TASK.parents[4] / 'rsc'), stream.getvalue())
    return RaisimGymVecEnv(impl, seed=args.seed + offset), cfg['control_dt']


def load_actor(path, device):
    state = torch.load(path, weights_only=True, map_location='cpu')
    config = state['config']
    if 'expansion' not in config:
        # The original actor removed body velocity inside forward().
        config.update(obs_dim=config['obs_dim'] - 3, expansion=2)
        for key in ('mean', 'var'):
            state[key] = torch.from_numpy(student_features(state[key].numpy()))
    actor = TransformerActor(**config)
    actor.load_state_dict(state['model'])
    return actor.to(device).eval(), state
