"""Validate model, state, K/V writes, input and parameter gradients on CUDA."""

import json
from pathlib import Path

import torch

from bench import build, capture, configure
from raisim_dl import Backend


def diff(test, ref):
    a, b = test.float(), ref.float()
    assert torch.isfinite(a).all() and torch.isfinite(b).all()
    return float((a - b).norm() / b.norm().clamp_min(1.0e-8))


def validate_train(case, batch):
    m, inputs = build(case, batch)
    is_gru = case == "gru_train"
    if is_gru:
        inputs[2][0, :4] = 0
        inputs[2][1, :2] = 0
        inputs[2][-1, 4:8] = 0
    for a in inputs[:2]:
        a.requires_grad_(True)
    target = torch.randn(*inputs[0].shape[:2], 12, device="cuda")
    backend = Backend()
    fn = torch.compile(m, backend=backend, fullgraph=True, dynamic=False)

    def run(f):
        m.zero_grad(set_to_none=True)
        for a in inputs[:2]:
            a.grad = None
        out = f(*inputs)
        y, h = out if is_gru else (out, None)
        loss = (y.float() - target).square().mean()
        if is_gru:
            loss = loss + h.square().mean()
        loss.backward()
        grads = [a.grad for a in (*inputs[:2], *m.parameters())]
        return y.detach(), loss.detach(), [g.clone() for g in grads]

    y0, l0, g0 = run(m)
    y1, l1, g1 = run(fn)
    assert backend.counts["gru"] == 1 if is_gru else backend.counts["packed_attention"] == 2
    if not is_gru:
        assert backend.counts["square"] == 2 and backend.counts["norm"] == 4
        assert backend.counts["project"] == backend.counts["gelu"] == 2
    if is_gru:
        torch.testing.assert_close(g1, g0, atol=1e-6, rtol=1e-4)
    err = [diff(a, b) for a, b in zip(g1, g0)]
    result = {
        "output_relative_l2": diff(y1, y0),
        "loss_relative_error": diff(l1, l0),
        "max_tensor_gradient_relative_l2": max(err),
        "gradient_relative_l2": diff(*[torch.cat([v.flatten() for v in g]) for g in (g1, g0)]),
    }
    assert result["output_relative_l2"] < (0.0001 if is_gru else 0.02)
    assert result["gradient_relative_l2"] < (0.0001 if is_gru else 0.02)
    # A new optimizer step must be visible through the compiled wrapper.
    torch.optim.Adam(m.parameters(), lr=1.0e-4).step()
    ref = run(m)[0]
    test = run(fn)[0]
    result["after_update_relative_l2"] = diff(test, ref)
    assert result["after_update_relative_l2"] < (0.0001 if is_gru else 0.02)
    return result


@torch.no_grad()
def validate_rollout(case, batch):
    m, (x, state, mask) = build(case, batch)
    is_gru = case == "gru"
    backend = Backend()
    fn = torch.compile(m, backend=backend, fullgraph=True, dynamic=False)

    def bind(net):
        mem = state.clone()

        def call():
            out = net(x, mem, mask)
            if is_gru:
                mem.copy_(out[1])
                return out[0]
            return out

        graph = capture(call)
        mem.copy_(state)
        return graph, mem

    ref, r = bind(m)
    test, t = bind(fn)
    assert backend.counts["gru"] == 1 if is_gru else backend.counts["decode"] == 2
    errors = []
    maxabs = 0.0
    if not is_gru:
        mask.zero_()
        # Poison unused entries differently. Future or stale entries must not leak.
        r.normal_()
        t.normal_()
    for step in range(128):
        x.normal_()
        if is_gru:
            mask.copy_(torch.rand_like(mask) > 0.06)
        elif step:
            # First half reaches 64 tokens. Remaining worlds reset independently.
            mask.add_(1).remainder_(64)
            mask[batch // 2 :].masked_fill_(torch.rand(batch - batch // 2, device="cuda") < 0.06, 0)
        y0, y1 = ref(), test()
        errors.append(diff(y1, y0))
        maxabs = max(maxabs, (y1 - y0).abs().max().item())
        if is_gru:
            torch.testing.assert_close(t, r, atol=8.0e-6, rtol=2.0e-4)
            assert (t * (1 - mask)).abs().max().item() == 0.0
        else:
            # The first layer depends exclusively on the fresh input.
            idx = torch.arange(batch, device="cuda")
            torch.testing.assert_close(
                t[0, :, idx, :, mask.long()], r[0, :, idx, :, mask.long()], atol=0, rtol=0
            )
    assert max(errors) < (0.0001 if is_gru else 0.02)
    return {"steps": len(errors), "max_step_relative_l2": max(errors), "max_abs_error": maxabs}


def check_attention():
    from raisim_dl.short_attention import short_causal_fwd

    tests = {}
    for t in (1, 2, 15, 16, 24, 31, 32):
        x = torch.randn(7, t, 768, device="cuda", dtype=torch.bfloat16, requires_grad=True)
        q, k, v = x.view(7, t, 3, 4, 64).permute(2, 0, 3, 1, 4).unbind()
        ref = (
            torch.nn.functional.scaled_dot_product_attention(q, k, v, is_causal=True)
            .transpose(1, 2)
            .reshape(7, t, 256)
        )
        out = short_causal_fwd(x)[0]
        dy = torch.randn_like(out)
        actual = torch.autograd.grad(out, x, dy)[0]
        expected = torch.autograd.grad(ref, x, dy)[0]
        tests[str(t)] = {
            "out": diff(out.detach(), ref.detach()),
            "backward": diff(actual, expected),
        }
        assert max(tests[str(t)].values()) < 0.01
        # Perturb later inputs to check that future tokens have no effect.
        test = x.detach().clone()
        test[:, t // 2 + 1 :].normal_(std=10.0)
        torch.testing.assert_close(
            short_causal_fwd(test)[0][:, : t // 2 + 1], out[:, : t // 2 + 1], atol=0, rtol=0
        )
    return tests


@torch.no_grad()
def check_decode_writes():
    for mode in ("partial", "snapshot", "batch_axis", "flat", "strided", "position"):
        def policy(x, keys, values, pos):
            packed = x.view(3, 1, 3, 4, 64).permute(2, 0, 3, 1, 4)
            q, k, v = packed.unbind(1) if mode == "batch_axis" else packed.unbind()
            index = pos.long().view(3, 1, 1, 1).expand_as(k[:, :1] if mode == "partial" else k)
            if mode == "position":
                pos.add_(1)
            keys.scatter_(2, index, k)
            values.scatter_(2, index, v)
            snapshot = keys.clone() if mode == "snapshot" else None
            valid = torch.arange(32, device=x.device) <= pos[:, None]
            result = torch.nn.functional.scaled_dot_product_attention(
                q, keys, values, attn_mask=valid[:, None, None, :]
            )
            return result.transpose(1, 2).reshape(3, 1, 256), snapshot, keys, values

        x = torch.randn(3, 1, 768, device="cuda", dtype=torch.bfloat16)
        if mode == "flat":
            x = x.flatten(1)
        if mode == "strided":
            x = x.repeat_interleave(2, dim=-1)[..., ::2]
        pos = torch.zeros(3, dtype=torch.int32, device=x.device)
        keys = x.new_zeros(3, 4, 32, 64)
        values = keys.clone()
        backend = Backend()
        compiled = torch.compile(policy, backend=backend, fullgraph=True, dynamic=False)
        expected = policy(x, keys.clone(), values.clone(), pos.clone())
        torch.testing.assert_close(compiled(x, keys, values, pos), expected)
        assert backend.counts["decode"] == 0


@torch.no_grad()
def check_mutation_order():
    for mode in ("relu", "input", "hidden"):
        def policy(x, weight, bias, residual, up, offset):
            if mode == "hidden":
                x = torch.nn.functional.gelu(torch.nn.functional.linear(x, up, offset), approximate="tanh")
                x.add_(1.)
            y = torch.nn.functional.linear(x, weight, bias)
            if mode == "relu":
                y.relu_()
            if mode == "input":
                x.add_(1.)
            return residual + y

        x = -torch.ones(4, 256, device="cuda", dtype=torch.bfloat16)
        width = 1024 if mode == "hidden" else 256
        args = [x.new_ones(256, width), x.new_zeros(256), x.new_zeros(x.shape),
                x.new_ones(1024, 256), x.new_zeros(1024)]
        backend = Backend()
        compiled = torch.compile(policy, backend=backend, fullgraph=True, dynamic=False)
        expected = policy(x.clone(), *args)
        actual = compiled(x.clone(), *args)
        torch.testing.assert_close(actual, expected)
        assert backend.counts["ff"] == backend.counts["projection"] == 0


def check_gru_fallback():
    from policies import GRUPolicy

    class Mutated(GRUPolicy):
        def forward(self, x, hidden, keep):
            y, hidden = self.gru(x[0:1], hidden)
            hidden = hidden * keep[0]
            y.relu_()
            return torch.cat([y]), hidden

    class EarlyRead(GRUPolicy):
        def forward(self, x, hidden, keep):
            y, hidden = self.gru(x[0:1], hidden)
            result = torch.cat([y]).sum()
            return result, hidden * keep[0]

    class ScaledHead(GRUPolicy):
        def forward(self, x, hidden, keep):
            y, hidden = self.gru(x[0:1], hidden)
            hidden = hidden * keep[0]
            action = torch.nn.functional.linear(torch.cat([y]), self.head.weight * .5, self.head.bias)
            return action, hidden

    x = torch.randn(1, 4, 103, device="cuda", requires_grad=True)
    h = x.new_zeros(1, 4, 128)
    keep = x.new_ones(1, 4, 1)
    for variant in (Mutated, EarlyRead):
        model = variant(width=128).cuda().eval()
        backend = Backend()
        compiled = torch.compile(model, backend=backend, fullgraph=True, dynamic=False)
        with torch.no_grad():
            torch.testing.assert_close(compiled(x, h, keep), model(x, h, keep))
        assert backend.counts["gru"] == 0

    for training, model in [(True, GRUPolicy(width=128)), (False, ScaledHead(width=128))]:
        model.cuda().train(training)
        backend = Backend()
        compiled = torch.compile(model, backend=backend, fullgraph=True, dynamic=False)
        with torch.set_grad_enabled(training):
            expected = model(x, h, keep)
            actual = compiled(x, h, keep)
            assert backend.counts["gru"] == 1
            torch.testing.assert_close(actual, expected)
            if training:
                torch.testing.assert_close(
                    torch.autograd.grad(actual[0].sum(), x), torch.autograd.grad(expected[0].sum(), x)
                )


if __name__ == "__main__":
    configure()
    check_decode_writes()
    check_mutation_order()
    check_gru_fallback()
    report = {}
    for b in [100, 256]:
        for case in ("gru", "transformer"):
            for task, fn in [(case, validate_rollout), (case + "_train", validate_train)]:
                result = fn(task, b)
                print(task, b, result)
                report[task + "_" + str(b)] = result
    report["short_attention"] = check_attention()
    Path("validation.json").write_text(json.dumps(report, indent=2) + "\n")
