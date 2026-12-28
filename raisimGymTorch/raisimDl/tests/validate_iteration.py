"""Numerical checks for episode-correct Transformer rollout, GAE and complete PPO updates."""

import json
from pathlib import Path

import torch
import torch.nn.functional as F

from bench import Backend, configure
from iteration import (
    GAMMA,
    LAM,
    B,
    Iteration,
    L,
    M,
    T,
    advantages,
    attention_mask,
    sequences,
)
from raisim_dl.short_attention import masked_fwd
from validate import diff


def gae_test():
    r = torch.randn(T, B, device="cuda")
    d = torch.rand(T, B, device="cuda") < 0.05
    d[:, 0] = True
    d[:, 1] = False
    v = torch.randn(T + 1, B, device="cuda")
    ref = torch.empty_like(r)
    a = 0.0
    for i in reversed(range(T)):
        alive = (~d[i]).float()
        a = r[i] + GAMMA * v[i + 1] * alive - v[i] + GAMMA * LAM * alive * a
        ref[i] = a
    out = advantages(v, r, d)
    torch.testing.assert_close(out, ref, rtol=2e-5, atol=5e-6)
    return diff(out, ref)


def check_mask():
    x = torch.randn(5, L, 768, device="cuda", dtype=torch.bfloat16, requires_grad=True)
    mask = torch.rand(5, 1, L, L, device="cuda") < 0.6
    mask[:, 0, 4, :] = False
    y = masked_fwd(x, mask)[0]
    q, k, v = x.view(5, L, 3, 4, 64).permute(2, 0, 3, 1, 4).unbind()
    ref = F.scaled_dot_product_attention(q, k, v, attn_mask=mask).transpose(1, 2).reshape(5, L, 256)
    dy = torch.randn_like(y)
    err = diff(y.detach(), ref.detach())
    grad = diff(torch.autograd.grad(y, x, dy)[0], torch.autograd.grad(ref, x, dy)[0])
    assert max(err, grad) < 0.01 and y[:, 4].count_nonzero() == 0
    return [err, grad]


def check_policy():
    ref = Iteration("torch")
    custom = Iteration("rdl", 2)
    obs = torch.randn_like(ref.obs)
    done = torch.rand(T, B) < 0.05
    done[:, 0] = True
    done[:, 1] = False
    done[11, 2] = True
    rewards = torch.randn(T, B)
    noise = torch.randn_like(ref.noise)
    with torch.no_grad():
        for f in (ref, custom):
            f.obs.copy_(obs)
            f.done.copy_(done)
            f.reward.copy_(rewards)
            f.noise.copy_(noise)
            f.index.zero_()
            for i in range(T):
                if i % L == 0:
                    f.pos.zero_()
                else:
                    f.pos.add_(1)
                    f.pos[done[i - 1]] = 0
                f.stage.copy_(obs[i])
                for launch in f.rollout:
                    launch()
                torch.cuda.synchronize()
            assert (f.index == T).all()
        action_error = diff(custom.actions - noise, ref.actions - noise)
        assert action_error < 0.015
        obs_seq = sequences(obs[:-1].cuda()).bfloat16()
        mask = attention_mask(done.cuda())
        mu = ref.model(obs_seq, mask=mask)
        replay_error = diff(sequences(custom.actions - noise), mu)
        assert replay_error < 0.015
        assert not mask[2, 0, 12, 11].item() and mask[2, 0, 12, 12].item()
    # Compare the actual masked training graph and gradients to stock BF16.
    net = torch.compile(custom.model, backend=Backend(), dynamic=False, fullgraph=True)

    def act(fn, x):
        return fn(x, mask=mask[:M])

    def run(model, fn):
        model.zero_grad(set_to_none=True)
        x = obs_seq[:M].clone().requires_grad_()
        y = act(fn, x)
        y.float().square().mean().backward()
        return y.detach(), torch.cat([v.grad.reshape(-1) for v in (x, *model.parameters())])

    y, g = run(ref.model, ref.model)
    z, h = run(custom.model, net)
    grad_error = diff(h, g)
    out_error = diff(z, y)
    assert max(grad_error, out_error) < 0.02
    # A changed prefix cannot affect outputs beyond a reset.
    poisoned = obs_seq[:M].clone()
    poisoned[2, :12].normal_(std=3.0)
    torch.testing.assert_close(act(net, poisoned)[2, 12:], z[2, 12:], atol=0, rtol=0)
    for f in (ref, custom):
        f.actions.copy_(ref.actions)
        torch.manual_seed(77)
        f.prepare()
        f.which.zero_()
        for _ in range(16):
            f.update()
    for a, b in zip(ref.batch, custom.batch, strict=True):
        torch.testing.assert_close(a, b, atol=0, rtol=0)
    assert torch.equal(ref.order, custom.order)
    assert torch.equal(
        ref.order.reshape(4, -1).sort(1).values, torch.arange(1600, device="cuda").expand(4, -1)
    )
    torch.testing.assert_close(ref.losses[:, 1], custom.losses[:, 1], atol=1e-6, rtol=1e-6)
    error = (ref.losses - custom.losses).abs().amax(0)
    assert error[0] < 0.003

    def delta(f):
        return torch.cat([(p.detach() - i).flatten() for p, i in zip(f.master, f.initial)])

    change = diff(delta(custom), delta(ref))
    assert change < 0.06
    return {
        "cached_means": action_error,
        "replay_vs_masked": replay_error,
        "out": out_error,
        "gradient": grad_error,
        "actor_loss_max_abs": error[0].item(),
        "critic_loss_max_abs": error[1].item(),
        "actor_parameter_change": change,
    }


if __name__ == "__main__":
    configure()
    report = {"gae": gae_test(), "masked_attention": check_mask()}
    print(report)
    report.update(check_policy())
    print(report)
    Path("iteration_check.json").write_text(json.dumps(report, indent=2) + "\n")
