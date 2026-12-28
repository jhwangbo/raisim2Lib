"""Compare compiled actor gradients and real changes to the FP32 masters over multiple updates."""

import json
from pathlib import Path

import torch

from actor_update import make_update
from bench import configure
from validate import diff
from validate_optimizer import flattened


def check(seed, batch):
    functions = [
        make_update("transformer_train", batch, kind, seed=seed, capture_graph=False)
        for kind in ("full_inductor", "rdl")
    ]

    def weights(fn):
        return flattened(fn.owners[-2])

    start = weights(functions[0])
    assert torch.equal(start, weights(functions[1]))
    # Mix samples on either side of the ratio bounds with on-policy samples.
    for fn in functions:
        old = fn.owners[6]
        old[:, ::3] += 0.5
        old[:, 1::3] -= 0.5
    metrics = []
    for step in range(6):
        a, b = [fn().detach() for fn in functions]
        ga, gb = [flattened([p.grad for p in fn.owners[-1]]) for fn in functions]
        wa, wb = [weights(fn) - start for fn in functions]
        row = {
            "loss_abs": float(abs(a - b)),
            "grad_relative_l2": diff(gb, ga),
            "delta_relative_l2": diff(wb, wa),
            "max_abs_weight": float((wb - wa).abs().max()),
        }
        metrics.append(row)
    print(batch, seed, {k: max(r[k] for r in metrics) for k in metrics[0]})
    return metrics


if __name__ == "__main__":
    configure()
    data = {f"{batch}_{seed}": check(seed, batch) for batch in [100, 256] for seed in [75, 88, 130]}
    Path("actor_check.json").write_text(json.dumps(data, indent=2) + "\n")
    for run in data.values():
        assert max(row["grad_relative_l2"] for row in run) < 0.015
        assert max(row["delta_relative_l2"] for row in run) < 0.05
        assert max(row["loss_abs"] for row in run) < 0.001
