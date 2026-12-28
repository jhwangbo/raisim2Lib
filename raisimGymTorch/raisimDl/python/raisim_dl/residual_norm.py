"""Pre-norm residual block with one coordinated input and affine backward pass."""

import torch
import triton
import triton.language as tl


@triton.jit
def _ln(X, G, R, W, M, I, Y, PART, ROWS: tl.constexpr):
    pid = tl.program_id(0)
    j = tl.arange(0, 256)
    i = pid * ROWS + tl.arange(0, ROWS)
    off = i[:, None] * 256 + j[None, :]
    x = tl.load(X + off).to(tl.float32)
    dy = tl.load(G + off).to(tl.float32)
    skip = tl.load(R + off).to(tl.float32)
    w = tl.load(W + j).to(tl.float32)
    mu = tl.load(M + i)
    inv = tl.load(I + i)
    h = (x - mu[:, None]) * inv[:, None]
    g = dy * w[None, :]
    d1 = tl.sum(g, 1)
    d2 = tl.sum(g * h, 1)
    dx = skip + inv[:, None] * ((g * 256.0 - d1[:, None]) - h * d2[:, None]) * (1.0 / 256)
    tl.store(Y + off, dx)
    tl.store(PART + pid * 512 + j, tl.sum(dy * h, 0))
    tl.store(PART + pid * 512 + 256 + j, tl.sum(dy, 0))


@triton.jit
def _finish(P, W, B, N: tl.constexpr, TILE: tl.constexpr, WIDTH: tl.constexpr):
    j = tl.program_id(0) * WIDTH + tl.arange(0, WIDTH)
    i = tl.arange(0, TILE)
    both = tl.sum(tl.load(P + i[:, None] * 512 + j[None, :], i[:, None] < N, 0.0), 0)
    if tl.program_id(0) < 256 // WIDTH:
        tl.store(W + j, both)
    else:
        tl.store(B + j - 256, both)


def run(x, dy, res, w, mean, inv, rows=8, warps=2, width=16):
    m = x.numel() // 256
    dx, dw, db = fake(x, dy, res, w, mean, inv)
    p = x.new_empty((m // rows, 512), dtype=torch.float32)
    _ln[(m // rows,)](x, dy, res, w, mean, inv, dx, p, rows, num_warps=warps)
    _finish[(512 // width,)](
        p, dw, db, m // rows, triton.next_power_of_2(m // rows), width, num_warps=4
    )
    return dx, dw, db


@torch.library.custom_op("raisimdl::norm_grad", mutates_args=())
def norm_grad(
    x: torch.Tensor,
    dy: torch.Tensor,
    res: torch.Tensor,
    w: torch.Tensor,
    mean: torch.Tensor,
    inv: torch.Tensor,
) -> tuple[torch.Tensor, torch.Tensor, torch.Tensor]:
    if not (
        x.shape == dy.shape == res.shape
        and x.shape[-1] == 256
        and w.shape == (256,)
        and x.numel() // 256 in (2400, 6144, 10000)
        and x.device.type == "cuda"
        and mean.shape == inv.shape == (*x.shape[:-1], 1)
        and all(
            v.device == x.device and v.dtype == (torch.bfloat16 if k < 4 else torch.float32)
            for k, v in enumerate((x, dy, res, w, mean, inv))
        )
    ):
        raise ValueError("unsupported normalization backward layout")
    with torch.cuda.device(x.device):
        return run(*(t.contiguous() for t in (x, dy, res, w, mean, inv)))


@norm_grad.register_fake
def fake(x, dy, res, w, mean, inv):
    return x.new_empty(x.shape), w.new_empty(w.shape), w.new_empty(w.shape)


class PreNorm(torch.autograd.Function):
    @staticmethod
    def forward(ctx, x, w, b, eps):
        xf = x.float()
        var, mu = torch.var_mean(xf, dim=-1, correction=0, keepdim=True)
        inv = torch.rsqrt(var + eps)
        ctx.save_for_backward(x, w, mu, inv)
        return (((xf - mu) * inv) * w + b).bfloat16(), x.clone()

    @staticmethod
    def backward(ctx, dy, res):
        x, w, mu, inv = ctx.saved_tensors
        return (*norm_grad(x, dy, res, w, mu, inv), None)


def pre_norm(x, w, b, eps):
    return PreNorm.apply(x, w, b, eps)
