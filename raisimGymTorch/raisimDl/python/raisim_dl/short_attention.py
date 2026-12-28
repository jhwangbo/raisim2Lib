"""Packed causal BF16 training attention. One program owns a complete head."""

import torch
import triton
import triton.language as tl

FWD_WARPS = 2
BWD_WARPS = 2


@triton.jit
def _train_attn(QKV, OUT, PROBS, T: tl.constexpr, S: tl.constexpr, MASK=None):
    pid = tl.program_id(0)
    row = tl.arange(0, S)
    d = tl.arange(0, 64)
    ix = ((pid // 4) * T + row[:, None]) * 256
    h = (pid % 4) * 64 + d[None, :]
    off = 3 * ix + h
    valid = row[:, None] < T
    q = tl.load(QKV + off, valid, 0.0)
    k = tl.load(QKV + off + 256, valid, 0.0)
    v = tl.load(QKV + off + 512, valid, 0.0)
    s = tl.dot(q, tl.trans(k)) * 0.125
    tri = (row[:, None] >= row[None, :]) & (row[None, :] < T)
    if MASK is not None:
        off_mask = (pid // 4 * T + row[:, None]) * T + row[None, :]
        tri = tl.load(MASK + off_mask, (row[:, None] < T) & (row[None, :] < T), 0).to(tl.int1)
        # Fully masked rows return zero, including the padding rows.
        active = tl.sum(tri.to(tl.int32), axis=1) > 0
        s = tl.where(active[:, None], tl.where(tri, s, -float("inf")), 0.0)
    else:
        s = tl.where(tri, s, -float("inf"))
    p = tl.exp2(s * 1.4426950408889634 - tl.max(s, axis=1)[:, None] * 1.4426950408889634)
    # Round unnormalized weights before the tensor-core product, as in flash attention.
    inv = 1.0 / tl.sum(p, axis=1)[:, None]
    if MASK is not None:
        p = tl.where(active[:, None], p, 0.0)
    y = tl.dot(p.to(tl.bfloat16), v) * inv
    p = p * inv
    tl.store(PROBS + pid * S * S + row[:, None] * S + row[None, :], p)
    tl.store(OUT + ix + h, y, valid)


@triton.jit
def _back_attn(QKV, PROBS, OUT, DY, DQKV, T: tl.constexpr, S: tl.constexpr):
    pid = tl.program_id(0)
    row = tl.arange(0, S)
    d = tl.arange(0, 64)
    ix = ((pid // 4) * T + row[:, None]) * 256
    h = (pid % 4) * 64 + d[None, :]
    off = 3 * ix + h
    valid = row[:, None] < T
    dy = tl.load(DY + ix + h, valid, 0.0)
    v = tl.load(QKV + off + 512, valid, 0.0)
    p = tl.load(PROBS + pid * S * S + row[:, None] * S + row[None, :])
    dp = tl.dot(dy, tl.trans(v))
    dv = tl.dot(tl.trans(p.to(tl.bfloat16)), dy)
    tl.store(DQKV + off + 512, dv, valid)
    # Padded rows of dY are zero. Causality is encoded by exact zeros in p.
    out = tl.load(OUT + ix + h, valid, 0.0)
    delta = tl.sum(dy.to(tl.float32) * out.to(tl.float32), axis=1)
    ds = (p * (dp - delta[:, None]) * 0.125).to(tl.bfloat16)
    q = tl.load(QKV + off, valid, 0.0)
    k = tl.load(QKV + off + 256, valid, 0.0)
    dq = tl.dot(ds, k)
    dk = tl.dot(tl.trans(ds), q)
    tl.store(DQKV + off, dq, valid)
    tl.store(DQKV + off + 256, dk, valid)


@torch.library.custom_op("raisimdl::short_causal_fwd", mutates_args=())
def short_causal_fwd(x: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
    b, t, c = x.shape
    if x.dtype != torch.bfloat16 or c != 768 or not x.is_cuda or not 0 < t <= 32:
        raise ValueError("requires packed BF16 QKV [batch,1..32,768] on CUDA")
    y, p = _fake(x)
    with torch.cuda.device(x.device):
        _train_attn[(4 * b,)](x.contiguous(), y, p, t, 32, num_warps=FWD_WARPS)
    return y, p


@short_causal_fwd.register_fake
def _fake(x):
    b, t, _c = x.shape
    return x.new_empty((b, t, 256)), x.new_empty((b * 4, 32, 32), dtype=torch.float32)


@torch.library.custom_op("raisimdl::short_causal_bwd", mutates_args=())
def short_causal_bwd(
    x: torch.Tensor, p: torch.Tensor, out: torch.Tensor, dy: torch.Tensor
) -> torch.Tensor:
    b, t, c = x.shape
    if not (
        out.shape == dy.shape == (b, t, 256)
        and x.device == p.device == out.device == dy.device
        and x.is_cuda
        and c == 768
        and p.shape == (b * 4, 32, 32)
        and p.dtype == torch.float32
        and x.dtype == out.dtype == dy.dtype == torch.bfloat16
        and 0 < t <= 32
    ):
        raise ValueError("invalid attention gradients")
    dx = x.new_empty(x.shape)
    with torch.cuda.device(x.device):
        _back_attn[(4 * b,)](
            x.contiguous(),
            p.contiguous(),
            out.contiguous(),
            dy.contiguous(),
            dx,
            t,
            32,
            num_warps=BWD_WARPS,
        )
    return dx


@short_causal_bwd.register_fake
def _fake_back(x, p, out, dy):
    return x.new_empty(x.shape)


def _context(ctx, inputs, output):
    ctx.save_for_backward(inputs[0], output[1], output[0])
    ctx.mark_non_differentiable(output[1])


def _backward(ctx, dy, _):
    x, p, out = ctx.saved_tensors
    return short_causal_bwd(x, p, out, dy)


short_causal_fwd.register_autograd(_backward, setup_context=_context)


@torch.library.custom_op("raisimdl::masked_fwd", mutates_args=())
def masked_fwd(x: torch.Tensor, mask: torch.Tensor) -> tuple[torch.Tensor, torch.Tensor]:
    b, t, c = x.shape
    if not (
        x.dtype == torch.bfloat16
        and c == 768
        and x.is_cuda
        and 0 < t <= 32
        and b > 0
        and mask.dtype == torch.bool
        and mask.shape == (b, 1, t, t)
        and mask.device == x.device
    ):
        raise ValueError("requires packed BF16 QKV and a [batch,1,time,time] CUDA boolean mask")
    y, p = _fake(x)
    with torch.cuda.device(x.device):
        _train_attn[(4 * b,)](x.contiguous(), y, p, t, 32, mask.contiguous(), num_warps=FWD_WARPS)
    return y, p


@masked_fwd.register_fake
def _fake_mask(x, mask):
    return _fake(x)


def _masked_backward(ctx, dy, dp):
    return _backward(ctx, dy, dp), None


masked_fwd.register_autograd(_masked_backward, setup_context=_context)
