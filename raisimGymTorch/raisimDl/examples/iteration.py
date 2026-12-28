"""Paired, headless ANYmal PPO iterations."""

import argparse
import io
import json
import sys
import time
from contextlib import ExitStack
from pathlib import Path


def parse():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument(
        "--lib", type=Path, default=Path(__file__).resolve().parents[3], help="raisim2Lib root"
    )
    p.add_argument("--rounds", type=int, default=32)
    p.add_argument("--threads", type=int, default=6)
    p.add_argument(
        "--sweep-threads",
        type=int,
        nargs="+",
        help="Compare OpenMP team sizes on the overlapped raisimDl iteration.",
    )
    p.add_argument(
        "--continuous",
        action="store_true",
        help="Carry simulator, model and optimizer state across the measured iterations of one method.",
    )
    p.add_argument("--out", default="iteration.json")
    p.add_argument("--schedule", choices=["single", "overlap", "both"], default="both")
    p.add_argument("--methods", nargs="+", choices=["torch", "rdl"], default=["torch", "rdl"])
    return p.parse_args()


if __name__ == "__main__":
    args = parse()
    sys.path.insert(0, str(args.lib.resolve() / "raisimGymTorch"))
    from raisimGymTorch.env.openmp import configure_threads

    configure_threads("rsg_anymal_terrain")

import numpy as np
import torch
import triton
import triton.language as tl
from torch import nn

from bench import Backend, capture, configure
from raisim_dl.optimizer import adam_update
from policies import TransformerPolicy, new_cache

B = 100
T = 400
L = 25
M = 400
EPOCHS = 4
SPLITS = 4
assert T * B == SPLITS * M * L
GAMMA = 0.996
LAM = 0.95


@triton.jit
def _gae(
    V, R, D, A, STEPS: tl.constexpr, COUNT: tl.constexpr, G: tl.constexpr, LAMBDA: tl.constexpr
):
    i = tl.program_id(0) * 32 + tl.arange(0, 32)
    live = i < COUNT
    a = tl.full((32,), 0.0, tl.float32)
    next_v = tl.load(V + STEPS * COUNT + i, live, 0.0)
    for k in range(STEPS):
        j = (STEPS - 1 - k) * COUNT + i
        v = tl.load(V + j, live, 0.0)
        r = tl.load(R + j, live, 0.0)
        end = tl.load(D + j, live, 0)
        a = r - v + tl.where(end, 0.0, G * (next_v + LAMBDA * a))
        tl.store(A + j, a, live)
        next_v = v


def advantages(values, rewards, done):
    a = torch.empty_like(rewards)
    _gae[(triton.cdiv(B, 32),)](values, rewards, done, a, T, B, GAMMA, LAM, num_warps=1)
    return a


def sequences(x):
    return x.reshape(T // L, L, B, *x.shape[2:]).transpose(1, 2).reshape(-1, L, *x.shape[2:])


def attention_mask(done):
    # done[t] ends the episode after t. A new context starts at t + 1.
    end = sequences(done)
    ids = torch.nn.functional.pad(end[:, :-1].int().cumsum(1, dtype=torch.int32), (1, 0))
    return (ids[:, :, None] == ids[:, None, :]).tril().unsqueeze(1)


def gpu(*shape, dtype=torch.float32):
    return torch.zeros(shape, device="cuda", dtype=dtype)


def pinned(*shape, dtype=torch.float32):
    return torch.zeros(shape, pin_memory=True, dtype=dtype)


class Iteration:
    def __init__(self, method, groups=1):
        self.method = method
        self.groups = groups
        self.slices = [slice(i * B // groups, (i + 1) * B // groups) for i in range(groups)]
        torch.manual_seed(55)
        self.model = TransformerPolicy().cuda().bfloat16()
        self.critic = nn.Sequential(
            nn.Linear(103, 128),
            nn.LeakyReLU(),
            nn.Linear(128, 128),
            nn.LeakyReLU(),
            nn.Linear(128, 1),
        ).cuda()
        self.weights = list(self.model.parameters())
        self.master = [x.detach().float().requires_grad_() for x in self.weights]
        self.opt = torch.optim.Adam(self.master, lr=1.0e-5, capturable=True, fused=True)
        self.copt = torch.optim.Adam(
            self.critic.parameters(), lr=5.0e-4, capturable=True, fused=True
        )
        self.initial = [p.detach().clone() for p in self.master + list(self.critic.parameters())]
        self.obs = pinned(T + 1, B, 103)
        self.reward = pinned(T, B)
        self.done = pinned(T, B, dtype=torch.bool)
        self.stage = pinned(B, 103)
        self.pos = pinned(B, dtype=torch.int32)
        self.action = pinned(B, 12)
        self.noise = gpu(T, B, 12)
        self.actions = gpu(T, B, 12)
        self.index = gpu(groups, dtype=torch.long)
        self.rollout = [self.build_rollout(i, sl) for i, sl in enumerate(self.slices)]
        self.ready = [torch.cuda.Event() for _ in self.slices]
        self.obs.zero_()
        self.order = gpu(EPOCHS * SPLITS, M, dtype=torch.long)
        self.prepare = capture(self.prepare_batch)
        self.batch = self.prepare()
        self.which = gpu(1, dtype=torch.long)
        self.losses = gpu(EPOCHS * SPLITS, 2)
        self.update = self.build_update()
        self.reset_parameters()

    @torch.no_grad()
    def reset_parameters(self):
        torch._foreach_copy_(self.master + list(self.critic.parameters()), self.initial)
        torch._foreach_copy_(self.weights, self.master)
        for opt in (self.opt, self.copt):
            for state in opt.state.values():
                for tensor in state.values():
                    tensor.zero_()

    @torch.no_grad()
    def build_rollout(self, i, sl):
        batch = B // self.groups
        mem = new_cache(batch, length=32)
        local_index = self.index[i : i + 1]
        noise = self.noise[:, sl]
        actions = self.actions[:, sl]
        backend = Backend()
        net = (
            self.model
            if self.method == "torch"
            else torch.compile(self.model, backend=backend, fullgraph=True, dynamic=False)
        )

        def step():
            x = self.stage[sl].to("cuda", non_blocking=True)
            pos = self.pos[sl].to("cuda", non_blocking=True)
            mu = net(x[:, None, :].bfloat16(), mem, pos).reshape(batch, 12).float()
            a = mu + noise.index_select(0, local_index)[0]
            actions.index_copy_(0, local_index, a[None])
            local_index.add_(1)
            self.action[sl].copy_(a, non_blocking=True)

        replay = capture(step)
        if self.method != "torch":
            assert backend.counts["decode"] == 2
        return replay

    @torch.no_grad()
    def prepare_batch(self):
        x = self.obs.to("cuda", non_blocking=True)
        r = self.reward.to("cuda", non_blocking=True)
        done = self.done.to("cuda", non_blocking=True)
        values = self.critic(x).squeeze(-1)
        adv = advantages(values, r, done)
        returns = adv + values[:-1]
        adv = (adv - adv.mean()) / (adv.std() + 1.0e-8)
        old = -0.5 * self.noise.square().sum(-1)
        # The graph owns the shuffled indices in a separate long-lived buffer.
        self.order.copy_(torch.rand(EPOCHS, M * SPLITS, device="cuda").argsort(1).reshape(-1, M))
        return (
            sequences(x[:-1]),
            sequences(self.actions),
            sequences(old),
            sequences(adv),
            sequences(returns),
            attention_mask(done),
        )

    def build_update(self):
        backend = "inductor" if self.method == "torch" else Backend()

        def objective(obs, action, old, adv, mask):
            mu = self.model(obs.bfloat16(), mask=mask).float()
            ratio = torch.exp(-0.5 * (action - mu).square().sum(-1) - old)
            return -torch.minimum(adv * ratio, adv * ratio.clamp(0.8, 1.2)).mean()

        def value_loss(obs, ret):
            return 0.5 * (self.critic(obs).squeeze(-1) - ret).square().mean()

        actor = torch.compile(objective, backend=backend, dynamic=False, fullgraph=True)
        critic = torch.compile(value_loss, backend="inductor", dynamic=False, fullgraph=True)

        def train():
            idx = self.order.index_select(0, self.which)[0]
            obs, action, old, adv, ret, mask = [a.index_select(0, idx) for a in self.batch]
            self.model.zero_grad(set_to_none=True)
            self.opt.zero_grad(set_to_none=True)
            self.copt.zero_grad(set_to_none=True)
            loss = actor(obs, action, old, adv, mask)
            loss.backward()
            if self.method != "torch" and self.opt.state:
                adam_update(self.weights, self.opt)
            else:
                for p, m in zip(self.weights, self.master, strict=True):
                    m.grad = p.grad.float()
                torch.nn.utils.clip_grad_norm_(self.master, 1.0)
                self.opt.step()
                with torch.no_grad():
                    torch._foreach_copy_(self.weights, self.master)
            val = critic(obs, ret)
            val.backward()
            torch.nn.utils.clip_grad_norm_(self.critic.parameters(), 1.0)
            self.copt.step()
            self.losses.index_copy_(0, self.which, torch.stack([loss.detach(), val.detach()])[None])
            self.which.add_(1)

        replay = capture(train)
        if self.method == "rdl":
            print("lowering", backend.counts)
            assert (
                backend.counts["norm"] == 4
                and backend.counts["gelu"] == backend.counts["packed_attention"] == 2
            )
        return replay

    def trial(self, envs, seed, prior_iterations=0):
        if not prior_iterations:
            self.reset_parameters()
            for j, env in enumerate(envs):
                env.seed(seed + j * (B // self.groups))
                env.reset()
        torch.manual_seed(seed)
        obs, action, reward, done, position, stage = [
            t.numpy() for t in (self.obs, self.action, self.reward, self.done, self.pos, self.stage)
        ]
        st = torch.cuda.current_stream()
        st.synchronize()
        start = time.perf_counter()
        self.noise.normal_()
        self.index.zero_()

        def launch(i, j, sl):
            pos = position[sl]
            if i % L == 0:
                pos.fill(0)
            else:
                pos += 1
                pos[done[i - 1, sl]] = 0
            np.copyto(stage[sl], obs[i, sl])
            self.rollout[j]()
            self.ready[j].record(st)

        for j, (sl, env) in enumerate(zip(self.slices, envs, strict=True)):
            env.wrapper.observe(obs[0, sl], False)
            launch(0, j, sl)
        simulation = 0.0
        for i in range(T):
            for j, sl in enumerate(self.slices):
                self.ready[j].synchronize()
                before = time.perf_counter()
                envs[j].wrapper.stepAndObserve(
                    action[sl], reward[i, sl], done[i, sl], obs[i + 1, sl], False
                )
                simulation += time.perf_counter() - before
                if i + 1 < T:
                    launch(i + 1, j, sl)
        collected = time.perf_counter()
        self.prepare()
        self.which.zero_()
        st.synchronize()
        prepared = time.perf_counter()
        for _ in range(EPOCHS * SPLITS):
            self.update()
        st.synchronize()
        finish = time.perf_counter()
        assert torch.isfinite(self.losses).all() and self.which.item() == SPLITS * EPOCHS
        assert (self.index == T).all()
        for opt in (self.opt, self.copt):
            assert all(
                step["step"].item() == (prior_iterations + 1) * SPLITS * EPOCHS
                for step in opt.state.values()
            )
        for p, ref in [
            (self.master[-1], self.initial[len(self.master) - 1]),
            (list(self.critic.parameters())[-1], self.initial[-1]),
        ]:
            assert not torch.equal(p, ref) and torch.isfinite(p).all()
        return {
            "seed": seed,
            "optimizer_step": (prior_iterations + 1) * SPLITS * EPOCHS,
            "total_ms": (finish - start) * 1000,
            "rollout_ms": (collected - start) * 1000,
            "simulation_ms": simulation * 1000,
            "exposed_ms": (collected - start - simulation) * 1000,
            "prepare_ms": (prepared - collected) * 1000,
            "updates_ms": (finish - prepared) * 1000,
            "terminals": int(done.sum()),
            "reward": float(reward.mean()),
            "losses": self.losses.cpu().tolist(),
        }


def run(args):
    from raisimGymTorch.env.bin import rsg_anymal_terrain
    from raisimGymTorch.env.RaisimGymVecEnv import RaisimGymVecEnv
    from ruamel.yaml import YAML

    if args.continuous and (
        args.schedule == "both" or len(args.methods) != 1 or args.sweep_threads
    ):
        raise ValueError("continuous mode needs one method and one schedule")
    if args.rounds < 1 or args.threads < 1:
        raise ValueError("positive rounds and threads required")
    if args.sweep_threads:
        if min(args.sweep_threads) < 1:
            raise ValueError("invalid thread count")
        args.methods = ["rdl"]
        args.schedule = "overlap"
    configure()
    yaml = YAML(typ="safe")
    cfg = yaml.load(
        args.lib / "raisimGymTorch/raisimGymTorch/env/envs/rsg_anymal_terrain/cfg.yaml"
    )["environment"]
    schedules = {"single": [1], "overlap": [2], "both": [1, 2]}[args.schedule]
    cfg.update(num_threads=args.threads, render=False)
    with ExitStack() as stack:
        worlds = {}
        for groups in schedules:
            cfg["num_envs"] = B // groups
            stream = io.StringIO()
            yaml.default_flow_style = False
            yaml.dump(cfg, stream)
            worlds[groups] = []
            for _ in range(groups):
                env = RaisimGymVecEnv(
                    rsg_anymal_terrain.RaisimGymEnv(
                        str(args.lib.resolve() / "rsc"), stream.getvalue()
                    )
                )
                stack.callback(env.close)
                worlds[groups].append(env)
                assert env.num_obs == 103 and env.num_acts == 12
        engines = {
            f"{name}_{groups}": Iteration(name, groups)
            for groups in schedules
            for name in args.methods
        }
        for groups, envs in worlds.items():
            for env in envs:
                stack.enter_context(env.training_solver(cfg))
                env.set_num_threads(args.threads)
                assert env.wrapper.getNumThreads() == args.threads
        # Freeze and share a single warmed observation scale across all schedules.
        warm = worlds[schedules[0]][0]
        warm.seed(77)
        warm.reset()
        warm.observe()
        for i in range(64):
            warm.step_and_observe(np.zeros((warm.num_envs, 12), np.float32))
        warm.wrapper.getObStatistics(warm.mean, warm.var, warm.count)
        for envs in worlds.values():
            for env in envs:
                env.wrapper.setObStatistics(warm.mean, warm.var, float(warm.num_envs * 65))
        if args.sweep_threads:
            rng = np.random.default_rng(2026)
            rows = {c: [] for c in args.sweep_threads}
            for r in range(-1, args.rounds):
                for count in rng.permutation(args.sweep_threads):
                    for env in worlds[2]:
                        env.set_num_threads(int(count))
                        assert env.wrapper.getNumThreads() == count
                    result = engines["rdl_2"].trial(worlds[2], 1234 + r)
                    if r >= 0:
                        rows[count].append(result["total_ms"])
            print({k: round(float(np.median(t)), 3) for k, t in rows.items()})
            Path(args.out).write_text(json.dumps(rows, indent=2) + "\n")
            return
        rows = {n: [] for n in engines}
        order = list(engines)
        # Balance positions within each group of four rounds.
        order_rng = np.random.default_rng(44)
        for r in range(-2, args.rounds):
            if r % len(order) == 0:
                order_rng.shuffle(order)
            start = r % len(order)
            for method in order[start:] + order[:start]:
                engine = engines[method]
                row = engine.trial(
                    worlds[engine.groups], r + 1234, r if args.continuous and r > 0 else 0
                )
                print(
                    r,
                    method,
                    *[
                        round(row[k], 2)
                        for k in [
                            "total_ms",
                            "rollout_ms",
                            "exposed_ms",
                            "prepare_ms",
                            "updates_ms",
                        ]
                    ],
                    row["terminals"],
                )
                if r >= 0:
                    rows[method].append(row)
        results = {
            "groups": schedules,
            "continuous": args.continuous,
            "gpu": torch.cuda.get_device_name(),
            "torch": torch.__version__,
            "threads": args.threads,
            "steps": T,
            "worlds": B,
            "context": L,
            "epochs": EPOCHS,
            "minibatches": SPLITS,
            "samples": rows,
        }
        for name, group in rows.items():
            print(
                name,
                {
                    k: round(float(np.median([r[k] for r in group])), 3)
                    for k in group[0]
                    if k.endswith("_ms")
                },
            )
        Path(args.out).write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    run(args)
