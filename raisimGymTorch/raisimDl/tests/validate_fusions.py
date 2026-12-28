"""Exercise new gradient kernels with fresh data, strided inputs and graph replay."""

import json
from pathlib import Path

import torch

from bench import capture, configure
from raisim_dl.residual_norm import pre_norm
from raisim_dl.train_gradients import weight_bias
from validate import diff


def check_linear(m, k, n):
    kw = {"device": "cuda", "dtype": torch.bfloat16}
    x = torch.randn(m, k, **kw)
    g = torch.randn(m, n, **kw)
    f = capture(lambda: weight_bias(x, g))
    # Rebind the cached descriptor to different addresses, then replay the first graph.
    x1 = torch.randn_like(x)
    g1 = torch.randn_like(g)
    old = weight_bias(x1, g1)
    snap = [v.clone() for v in old]
    worst = [0.0, 0.0]
    for _ in range(3):
        x.normal_()
        g.normal_()
        for a, b in [(f(), (g.T @ x, g.sum(0))), (old, (g1.T @ x1, g1.sum(0)))]:
            worst = [max(prev, diff(new, ref)) for prev, new, ref in zip(worst, a, b, strict=True)]
        torch.testing.assert_close(old, tuple(snap), atol=0, rtol=0)
    # Contiguous but unaligned storage must take the standard path.
    offset = torch.randn(m * k + 1, **kw)[1:].view(m, k)
    torch.testing.assert_close(weight_bias(offset, g), (g.T @ offset, g.sum(0)), atol=0, rtol=0)
    assert max(worst) < 0.01, worst
    return worst


def check_norm(batch):
    kw = {"device": "cuda", "dtype": torch.bfloat16, "requires_grad": True}
    x = torch.randn(24, batch, 256, **kw).transpose(0, 1)
    w, b = [torch.randn(256, **kw) for _ in range(2)]
    g, r = torch.randn_like(x), torch.randn_like(x)
    y, skip = pre_norm(x, w, b, 1e-5)
    actual = torch.autograd.grad((y, skip), (x, w, b), (g, r))
    expected = torch.autograd.grad(
        (torch.nn.functional.layer_norm(x.float(), (256,), w.float(), b.float()).bfloat16(), x),
        (x, w, b),
        (g, r),
    )
    errors = [diff(test, ref) for test, ref in zip(actual, expected, strict=True)]
    assert max(errors) < 0.01, errors
    return errors


if __name__ == "__main__":
    configure()
    data = {}
    for batch in (100, 256):
        data[f"norm_{batch}"] = check_norm(batch)
        for k, n in [(256, 768), (256, 1024), (1024, 256)] + ([(256, 256)] if batch == 256 else []):
            data[f"linear_{batch}_{k}_{n}"] = check_linear(batch * 24, k, n)
    print(data)
    Path("fusion_check.json").write_text(json.dumps(data, indent=2) + "\n")
