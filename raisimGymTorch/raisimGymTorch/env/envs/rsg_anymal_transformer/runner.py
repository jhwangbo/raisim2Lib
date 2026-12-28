"""Distill a terrain PPO teacher into a temporal ANYmal policy."""

import argparse
from contextlib import ExitStack
import copy
from pathlib import Path
import time

from raisimGymTorch.env.openmp import configure_threads

if __name__ == '__main__':
    configure_threads('rsg_anymal_transformer')

import numpy as np
import torch
from torch import nn
from torch.nn import functional as F
from raisimGymTorch.env.envs.rsg_anymal_transformer.transformer import (
    TransformerActor, advance, make_env, settings, student_features,
)


def teacher_policy(path, device):
    from raisimGymTorch.algo.ppo.module import MLP
    data = torch.load(path, weights_only=True, map_location="cpu")
    weights = data['actor_architecture_state_dict']
    matrices = [w for w in weights.values() if w.ndim == 2]
    actor = MLP([w.shape[0] for w in matrices[:-1]], nn.LeakyReLU, matrices[0].shape[1], matrices[-1].shape[0])
    actor.load_state_dict(weights)
    return actor.architecture.eval().to(device), data.get('height_scan', 'grid')


def scaling(path, size):
    iteration = int(path.stem.split('_')[-1])
    stats = [np.loadtxt(path.parent / f'{name}{iteration}.csv', dtype=np.float32, ndmin=1)
             for name in ('mean', 'var')]
    if any(x.shape != (size,) or not np.isfinite(x).all() for x in stats) or (stats[1] < 0).any():
        raise ValueError("Invalid terrain teacher normalization")
    return stats


class Rollout:
    """One simulation group, with its own history and asynchronous action transfer."""

    def __init__(self, env, actor, teacher, stats, config, share, device):
        self.env, self.device = env, device
        self.accelerated = device.type == 'cuda'
        self.ready = torch.cuda.Event() if self.accelerated else None
        self.env.wrapper.setObStatistics(*(student_features(x) for x in stats), 1e5)
        self.mean, var = [torch.as_tensor(x, device=device) for x in stats]
        self.std = (var + 1e-8).sqrt()
        n = env.num_envs

        def host(*dims, dtype=torch.float32):
            return torch.zeros(n, *dims, pin_memory=self.accelerated, dtype=dtype)

        self.obs = host(env.num_obs)
        self.privileged = host(env.num_critic_obs)
        self.action = host(env.num_acts)
        self.done = host(dtype=torch.bool)
        self.reward = host()
        self.history = torch.zeros(n, config['history'], env.num_obs, device=device)
        self.label = torch.zeros(n, env.num_acts, device=device)

        @torch.no_grad()
        def infer():
            x = self.obs.to(device, non_blocking=True)
            done = self.done.to(device, non_blocking=True)
            self.history.copy_(advance(self.history, x, done))
            raw = self.privileged.to(device, non_blocking=True)
            self.label.copy_(teacher((raw - self.mean) / self.std))
            predicted = actor(self.history.to(dtype=next(actor.parameters()).dtype)).float()
            self.action.copy_(torch.lerp(self.label, predicted, share), non_blocking=True)

        self.infer = infer
        if self.accelerated:
            for _ in range(3):
                infer()
            torch.cuda.synchronize()
            self.graph = torch.cuda.CUDAGraph()
            with torch.cuda.graph(self.graph):
                infer()
            self.infer = self.graph.replay

    def reset(self, epoch):
        if epoch:
            self.env.curriculum_callback()
        self.env.reset()
        self.env.wrapper.observe(self.obs.numpy(), False)
        self.done.fill_(True)

    def launch(self, windows, targets):
        self.env.wrapper.observeCritic(self.privileged.numpy())
        self.infer()
        windows.copy_(self.history)
        targets.copy_(self.label)
        if self.ready is not None:
            self.ready.record()

    def step(self):
        if self.ready is not None:
            self.ready.synchronize()
        action = self.action.numpy()
        if not np.isfinite(action).all():
            raise RuntimeError("Non-finite action")
        self.env.wrapper.stepAndObserve(action, self.reward.numpy(), self.done.numpy(), self.obs.numpy(), False)
        return int(self.done.numpy().sum())


class Learner:
    def __init__(self, actor, master, args, device):
        self.actor = actor
        self.weights = list(actor.parameters())
        self.master = list(master.parameters())
        self.lr = torch.tensor(args.learning_rate, device=device)
        self.cuda = device.type == 'cuda'
        self.opt = torch.optim.AdamW(self.master, lr=self.lr, fused=self.cuda, capturable=self.cuda)
        self.indices = torch.zeros(args.batch, dtype=torch.long, device=device)
        self.graph = None
        self.steps = 0

    def update(self, windows, targets):
        self.actor.zero_grad(set_to_none=True)
        batch = windows.index_select(0, self.indices).to(self.weights[0].dtype)
        loss = F.mse_loss(self.actor(batch).float(), targets.index_select(0, self.indices))
        loss.backward()
        for p, m in zip(self.weights, self.master):
            m.grad = p.grad.float()
        nn.utils.clip_grad_norm_(self.master, 1.)
        self.opt.step()
        if self.weights[0] is not self.master[0]:
            with torch.no_grad():
                torch._foreach_copy_(self.weights, self.master)
        return loss.detach()

    def run(self, windows, targets, size, count, lr):
        self.lr.fill_(lr)
        total = self.lr.new_zeros(())
        for _ in range(count):
            self.indices.random_(size)
            if self.cuda and self.steps == 5:
                self.graph = torch.cuda.CUDAGraph()
                with torch.cuda.graph(self.graph):
                    self.loss = self.update(windows, targets)
            if self.graph is None:
                total.add_(self.update(windows, targets))
            else:
                self.graph.replay()
                total.add_(self.loss)
            self.steps += 1
        value = total.item() / count
        if not np.isfinite(value):
            raise RuntimeError('Non-finite training loss')
        return value


def train(args, cfg):
    device = torch.device(args.device)
    teacher, scan = teacher_policy(args.teacher, device)
    arch = cfg['transformer']
    if args.backend == 'raisimDl' and (arch['width'] != 256 or arch['expansion'] != 4
                                      or not 1 <= arch['history'] <= 32):
        raise ValueError('raisimDl requires width 256, expansion 4 and 1 to 32 history frames')
    count = 2 if args.schedule == 'overlap' else 1
    group = argparse.Namespace(**vars(args))
    group.envs = args.envs // count
    with ExitStack() as stack:
        envs = []
        for i in range(count):
            env, dt = make_env(group, scan, offset=i * group.envs)
            stack.callback(env.close)
            envs.append(env)

        stats = scaling(args.teacher, env.num_critic_obs)
        config = dict(obs_dim=env.num_obs, act_dim=env.num_acts, **cfg['transformer'])
        master = TransformerActor(**config).to(device)
        if args.backend == 'raisimDl':
            try:
                import raisim_dl
            except ImportError as exc:
                raise RuntimeError('Install raisimDl as described in raisimDl/README.md or use --backend torch') from exc
            model = copy.deepcopy(master).bfloat16()
            inference_backend = raisim_dl.Backend()
            training_backend = raisim_dl.Backend()
            policy = torch.compile(model, backend=inference_backend, fullgraph=True, dynamic=False)
            train_model = torch.compile(model, backend=training_backend, fullgraph=True, dynamic=False)
        else:
            policy = train_model = master
        learner = Learner(train_model, master, args, device)
        share = torch.zeros((), device=device)
        groups = [Rollout(e, policy, teacher, stats, config, share, device) for e in envs]
        if args.backend == 'raisimDl':
            print("raisimDl rollout", inference_backend.counts, flush=True)
            if inference_backend.counts.get('ff') != 2:
                raise RuntimeError('Expected two raisimDl feed-forward blocks')

        per_round = args.envs * args.steps
        capacity = min(8, args.rounds) * per_round
        windows = torch.empty(capacity, config['history'], env.num_obs, device=device)
        targets = torch.empty(capacity, env.num_acts, device=device)
        timings = []
        for epoch in range(args.rounds):
            start = time.perf_counter()
            fraction = min(1., epoch / max(1, min(10, args.rounds // 2)))
            share.fill_(fraction)
            base = (epoch * per_round) % capacity

            def launch(step, j):
                i = base + step * args.envs + j * group.envs
                groups[j].launch(windows[i:i + group.envs], targets[i:i + group.envs])

            resets = 0
            for j, rollout in enumerate(groups):
                rollout.reset(epoch)
                launch(0, j)
            for step in range(args.steps):
                for j, rollout in enumerate(groups):
                    resets += rollout.step()
                    if step + 1 < args.steps:
                        launch(step + 1, j)
            collected = time.perf_counter()
            size = min(capacity, (epoch + 1) * per_round)
            lr = args.learning_rate * max(.08, 1. - epoch / args.rounds)
            loss = learner.run(windows, targets, size, args.updates, lr)
            end = time.perf_counter()
            if epoch == 0 and args.backend == 'raisimDl':
                print('raisimDl training', training_backend.counts, flush=True)
                if training_backend.counts.get('packed_attention') != 2:
                    raise RuntimeError('Expected two raisimDl packed attention blocks')
            timings.append([collected - start, end - collected, end - start])
            print(f"Round {epoch + 1}/{args.rounds}  student {fraction:.0%}  resets {resets}  "
                  f"loss {loss:.5f}  rollout {collected-start:.3f}s  total {end-start:.3f}s", flush=True)
        warmup = min(10, args.rounds - 1)
        avg = np.mean(timings[warmup:], axis=0)
        print(f'{args.backend} {args.schedule} {args.envs} worlds, excluding {warmup} warmup rounds, '
              f'rollout {avg[0]:.4f}s, learning {avg[1]:.4f}s, total {avg[2]:.4f}s')
        args.output.parent.mkdir(parents=True, exist_ok=True)
        mean, var = [torch.from_numpy(student_features(x)) for x in stats]
        torch.save(dict(model=master.state_dict(), config=config, height_scan=scan, control_dt=dt,
                        mean=mean, var=var, rounds=args.rounds), args.output)


def main():
    cfg = settings()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--teacher', type=Path, required=True, help='terrain PPO full_N.pt beside meanN.csv and varN.csv')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--schedule', choices=['single', 'overlap'])
    parser.add_argument('--device', choices=['cpu', 'cuda'], default='cuda' if torch.cuda.is_available() else 'cpu')
    parser.add_argument('--backend', choices=['raisimDl', 'torch'])
    parser.add_argument('--seed', type=int, default=cfg['seed'])
    parser.add_argument('--envs', type=int, default=cfg['environment']['num_envs'])
    parser.add_argument('--threads', type=int, default=cfg['environment']['num_threads'])
    parser.add_argument('--learning-rate', type=float, default=cfg['training']['learning_rate'])
    for key in ('steps', 'batch', 'updates', 'rounds'):
        parser.add_argument('--' + key, type=int, default=cfg['training'][key])
    parser.set_defaults(render=False, command=None)
    args = parser.parse_args()
    if args.schedule is None:
        args.schedule = cfg['training']['schedule'] if args.device == 'cuda' and args.envs % 2 == 0 else 'single'
    if args.backend is None:
        args.backend = 'raisimDl' if args.device == 'cuda' else 'torch'
    if args.backend == 'raisimDl' and (args.device != 'cuda' or not torch.cuda.is_bf16_supported()):
        parser.error('raisimDl requires a BF16 CUDA device')
    if min(args.envs, args.threads, args.steps, args.batch, args.updates, args.rounds) < 1:
        parser.error('all training counts must be positive')
    if args.schedule == 'overlap' and (args.device != 'cuda' or args.envs % 2):
        parser.error('overlap needs CUDA and an even number of environments')
    if not 0 < args.learning_rate < float('inf'):
        parser.error('learning rate must be positive and finite')
    if args.output.exists():
        parser.error('use a new output filename')
    if not 0 <= args.seed <= 2**31 - args.envs:
        parser.error('invalid seed')
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    torch.set_float32_matmul_precision('high')
    train(args, cfg)


if __name__ == '__main__':
    main()
