"""Captured PPO actor minibatch with synthetic on-policy samples and fused Adam."""

import argparse
import json
from pathlib import Path

import torch

from bench import Backend, build, capture, cell_reference, configure, timing
from raisim_dl.optimizer import adam_update


def policy_output(net, args):
    y = net(*args)
    return y[0] if isinstance(y, tuple) else y


def make_update(case, batch, method, *, capture_graph=True, seed=75):
    # Recreate the same initial state for every implementation.
    torch.manual_seed(seed)
    model, args = build(case, batch)
    with torch.no_grad():
        ref = policy_output(model, args).float()
        noise = torch.randn_like(ref)
        action = ref + noise
        # Unit diagonal Gaussian. The normalization constants cancel in the ratio.
        old_logp = -0.5 * noise.square().sum(-1)
        advantage = torch.randn_like(old_logp)
    # For BF16, keep FP32 optimizer parameters and moments in every variant.
    params = list(model.parameters())
    low_precision = params[0].dtype == torch.bfloat16
    master = [p.detach().float().requires_grad_() for p in params] if low_precision else params
    opt = torch.optim.Adam(master, lr=1.0e-5, fused=True, capturable=True)
    whole = low_precision and method in ("rdl", "previous", "full_inductor", "hybrid")
    optimized = method in ("rdl", "previous") and low_precision

    def ppo_loss(mean):
        mean = mean.float()
        logp = -0.5 * (action - mean).square().sum(-1)
        ratio = torch.exp(logp - old_logp)
        return -torch.minimum(advantage * ratio, advantage * ratio.clamp(0.8, 1.2)).mean()

    def objective(*obs):
        return ppo_loss(policy_output(model, obs))

    if whole:
        backend = "inductor" if method == "full_inductor" else Backend(fast=method != "previous")
        net = torch.compile(objective, backend=backend, dynamic=False, fullgraph=True)
    elif method == "cell_graph":
        net = cell_reference(model)
    elif method == "torch_graph":
        net = model
    else:
        backend = (
            Backend(optimize_training=False)
            if method == "legacy"
            else Backend()
            if method in ("network", "rdl")
            else "inductor"
        )
        net = torch.compile(model, backend=backend, dynamic=False, fullgraph=True)

    def step():
        opt.zero_grad(set_to_none=True)
        if low_precision:
            model.zero_grad(set_to_none=True)
        if whole:
            loss = net(*args)
        else:
            loss = ppo_loss(policy_output(net, args))
        loss.backward()
        if optimized and opt.state:
            adam_update(params, opt)
            return loss
        if low_precision:
            for p, m in zip(params, master):
                m.grad = p.grad.float()
        torch.nn.utils.clip_grad_norm_(master, 1.0)
        opt.step()
        if low_precision:
            with torch.no_grad():
                torch._foreach_copy_(params, master)
        return loss

    replay = capture(step) if capture_graph else step
    if capture_graph and method == "rdl":
        assert sum(backend.counts.values()) > 0

    # Retain all non-graph buffers including optimizer moment tensors.
    def run():
        return replay()

    run.owners = (model, net, args, opt, action, advantage, old_logp, master, params)
    return run


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--batches", nargs="+", type=int, default=[100])
    parser.add_argument("--rounds", type=int, default=25)
    parser.add_argument("--cases", nargs="+", default=["gru_train", "transformer_train"])
    parser.add_argument("--out", default="actor_update.json")
    args = parser.parse_args()
    configure()
    results = {}
    for batch in args.batches:
        for case in args.cases:
            key = case if batch == 100 else f"{case}_{batch}"
            print(case, batch)
            methods = (
                ["torch_graph", "inductor", "cell_graph", "rdl"]
                if case == "gru_train"
                else [
                    "torch_graph",
                    "legacy",
                    "inductor",
                    "full_inductor",
                    "previous",
                    "network",
                    "hybrid",
                    "rdl",
                ]
            )
            fs = {name: make_update(case, batch, name) for name in methods}
            before = {k: f().item() for k, f in fs.items()}
            print("pre-timing loss", before)
            results[key] = timing(fs, args.rounds, 6)
            after = {k: f().item() for k, f in fs.items()}
            print("post-timing loss", after)
            for k in methods:
                assert after[k] < before[k] and abs(after[k] - after["torch_graph"]) < 0.01
                results[key][k].update(before=before[k], after=after[k])
            Path(args.out).write_text(json.dumps(results, indent=2) + "\n")
            del fs
