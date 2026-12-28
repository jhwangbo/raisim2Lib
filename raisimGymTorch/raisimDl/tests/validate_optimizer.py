"""Verify Adam with dynamic gradients, clipping, optimizer buffers, and graph replay."""

import json
from pathlib import Path

import torch

from bench import build, capture, configure
from raisim_dl.optimizer import adam_update
from validate import diff


def flattened(ts):
    return torch.cat([t.detach().reshape(-1) for t in ts])


def test_adam():
    model, _ = build("transformer_train", 100)
    params = list(model.parameters())
    masters = [[p.detach().float().clone().requires_grad_() for p in params] for _ in range(2)]
    opts = [torch.optim.Adam(m, lr=1e-5, fused=True, capturable=True) for m in masters]
    start = flattened(masters[0])
    for p in params:
        p.grad = torch.randn_like(p)

    def reference(i):
        m = masters[i]
        for src, dst in zip(params, m, strict=True):
            dst.grad = src.grad.float()
        torch.nn.utils.clip_grad_norm_(m, 1.0)
        opts[i].step()

    reference(0)
    reference(1)
    opts[1].zero_grad(set_to_none=True)

    def custom_step():
        adam_update(params, opts[1])

    # capture() runs 5 warmup updates before the actual capture.
    replay = capture(custom_step)
    for _ in range(5):
        reference(0)
    metrics = []
    for i in range(40):
        scale = [0.0, 1e-6, 1.0e-4, 0.01, 1.0, 10.0][i % 6]
        for p in params:
            p.grad.normal_().mul_(scale)
        replay()
        reference(0)
        for p, m in zip(params, masters[1], strict=True):
            torch.testing.assert_close(p, m.bfloat16(), rtol=0, atol=0)
        metrics.append(
            {
                "delta_rel": diff(flattened(masters[1]) - start, flattened(masters[0]) - start),
                "max_abs": float((flattened(masters[1]) - flattened(masters[0])).abs().max()),
            }
        )
        for key in ("exp_avg", "exp_avg_sq", "step"):
            states = [
                flattened([opt.state[p][key] for p in row]) for opt, row in zip(opts, masters)
            ]
            metrics[-1][key] = diff(states[1], states[0])
    worst = {k: max(entry[k] for entry in metrics) for k in metrics[0]}
    print("Adam", worst)
    assert worst["step"] == 0 and worst["max_abs"] < 1.0e-6 and worst["delta_rel"] < 0.001
    assert max(worst["exp_avg"], worst["exp_avg_sq"]) < 1.0e-5
    return worst


if __name__ == "__main__":
    configure()
    Path("adam_check.json").write_text(json.dumps(test_adam(), indent=2) + "\n")
