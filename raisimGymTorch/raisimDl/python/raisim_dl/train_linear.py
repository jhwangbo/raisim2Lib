import torch as t
import torch.nn.functional as F
import triton
import triton.language as L
from triton.language.extra.cuda import libdevice


@triton.jit
def _project(
    X,
    W,
    Bias,
    Y,
    Z,
    M: L.constexpr,
    N: L.constexpr,
    K: L.constexpr,
    BW: L.constexpr,
    BM: L.constexpr,
    BN: L.constexpr,
    BK: L.constexpr,
    FAST: L.constexpr = False,
):
    pid = L.program_id(0)
    i = (pid // (N // BN)) * BM + L.arange(0, BM)
    ii = i % M
    j = (pid % (N // BN)) * BN + L.arange(0, BN)
    k = L.arange(0, BK)
    acc = L.full((BM, BN), 0.0, L.float32)
    for r in range(K // BK):
        kk = r * BK + k
        a = L.load(X + ii[:, None] * K + kk[None, :])
        if BW:
            b = L.load(W + kk[:, None] * N + j[None, :])
        else:
            b = L.load(W + kk[:, None] + j[None, :] * K)
        acc = L.dot(a, b, acc)
    address = i[:, None] * N + j[None, :]
    valid = i[:, None] < M
    if N == 768 or N == 256:
        # QKV and attention output projections.
        result = acc + L.load(Bias + j)[None, :]
        L.store(Y + address, result, mask=valid)
    else:
        if BW:
            v = L.load(Z + address, valid, 0.0).to(L.float32)
        else:
            z = (acc + L.load(Bias + j)[None, :]).to(L.bfloat16)
            L.store(Z + address, z, mask=valid)
            v = z.to(L.float32)
        u = (v + (v * v * v) * 0.044715) * 0.7978845608028654
        # Evaluate tanh with a non-positive exponent for the fast derivative.
        # Keep the forward rounding of libdevice for reproducible activations.
        if FAST:
            e = L.exp2(-2.8853900817779268 * L.abs(u))
            g = L.where(u >= 0, 1.0 - e, e - 1.0) / (1.0 + e)
        else:
            g = libdevice.tanh(u)
        if BW:
            derivative = 0.5 * (1.0 + g) + (0.5 * v * (1.0 - g * g)) * (
                (1.0 + (v * v) * 0.134145) * 0.7978845608028654
            )
            result = derivative * acc.to(L.bfloat16).to(L.float32)
        else:
            result = v * (0.5 * (1.0 + g))
        L.store(Y + address, result, mask=valid)


def _dispatch(x, w, bias=None, aux=None, n=1024, back=False, fast=False):
    m = x.numel() // 256
    if not (
        x.is_cuda
        and x.dtype == w.dtype == t.bfloat16
        and w.device == x.device
        and x.shape[-1] == 256
        and m > 0
        and n in (256, 768, 1024)
        and w.shape == ((256, n) if back else (n, 256))
    ):
        raise ValueError("invalid projection inputs")
    if back:
        if (
            n != 1024
            or aux is None
            or aux.shape != (*x.shape[:-1], n)
            or aux.dtype != x.dtype
            or aux.device != x.device
        ):
            raise ValueError("invalid GELU input")
    elif (
        bias is None
        or (
            n == 1024
            and (
                aux is None
                or aux.shape != (*x.shape[:-1], n)
                or not aux.is_contiguous()
                or aux.device != x.device
                or aux.dtype != x.dtype
            )
        )
        or bias.shape != (n,)
        or bias.dtype != x.dtype
        or bias.device != x.device
    ):
        raise ValueError("invalid projection bias")
    y = x.new_empty((*x.shape[:-1], n))
    # The 256-wide output projection needs more blocks at batch 100.
    bm = 32 if n == 256 else 64
    wide = m == 10000 and n in (768, 1024) and not back
    bn = 128 if wide else 64
    with t.cuda.device(x.device):
        _project[(triton.cdiv(m, bm) * (n // bn),)](
            x.contiguous(),
            w.contiguous(),
            bias,
            y,
            aux,
            m,
            n,
            256,
            back,
            bm,
            bn,
            32,
            FAST=fast,
            num_warps=8 if wide or (back and not fast) else 4,
            num_stages=3,
        )
    return y


@t.library.custom_op("raisimdl::train_project", mutates_args=())
def train_project(x: t.Tensor, w: t.Tensor, bias: t.Tensor) -> t.Tensor:
    return _dispatch(x, w, bias.contiguous(), n=768)


@train_project.register_fake
def _fake(x, w, bias):
    return x.new_empty((*x.shape[:-1], 768))


def _ctx(ctx, inputs, output):
    ctx.save_for_backward(inputs[0], inputs[1])


def _grad(ctx, dy):
    x, w = ctx.saved_tensors
    g = dy.reshape(-1, w.shape[0])
    return dy @ w, g.T @ x.reshape(-1, w.shape[1]), g.sum(0)


train_project.register_autograd(_grad, setup_context=_ctx)


@t.library.custom_op("raisimdl::gelu_block", mutates_args=())
def gelu_block(
    x: t.Tensor, up: t.Tensor, b1: t.Tensor, down: t.Tensor, b2: t.Tensor
) -> tuple[t.Tensor, t.Tensor, t.Tensor]:
    aux = x.new_empty((*x.shape[:-1], 1024))
    mid = _dispatch(x, up, b1.contiguous(), aux)
    return F.linear(mid, down, b2), mid, aux


@gelu_block.register_fake
def _fake_gelu(x, up, b1, down, b2):
    aux = x.new_empty((*x.shape[:-1], 1024))
    return x.new_empty(x.shape), t.empty_like(aux), aux


@t.library.custom_op("raisimdl::gelu_grad", mutates_args=())
def gelu_grad(dy: t.Tensor, w: t.Tensor, aux: t.Tensor) -> t.Tensor:
    return _dispatch(dy, w, aux=aux.contiguous(), back=True)


@gelu_grad.register_fake
def _fake_gelu_grad(dy, w, aux):
    return t.empty_like(aux)


def _ctx_gelu(ctx, inputs, output):
    ctx.save_for_backward(inputs[0], inputs[1], inputs[3], output[1], output[2])
    ctx.mark_non_differentiable(output[1], output[2])


def _grad_gelu(ctx, dy, _a, _b):
    x, up, down, mid, aux = ctx.saved_tensors
    dg = gelu_grad(dy, down, aux).view(-1, 1024)
    g = dy.reshape(-1, 256)
    return (
        (dg @ up).view_as(x),
        dg.T @ x.reshape(-1, 256),
        dg.sum(0),
        g.T @ mid.reshape(-1, 1024),
        g.sum(0),
    )


gelu_block.register_autograd(_grad_gelu, setup_context=_ctx_gelu)
