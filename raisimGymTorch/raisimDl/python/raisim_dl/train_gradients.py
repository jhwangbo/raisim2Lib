"""Fused bias and weight gradients for the two fixed training workloads."""

import ctypes as ct

import torch as t

from .backend import check, lib, ptr
from .train_linear import (
    _ctx,
    _ctx_gelu,
    _dispatch,
    _fake,
    _fake_gelu,
    gelu_block,
    train_project,
)

lib.weight_bias_grad.argtypes = [ptr] + [ct.c_int] * 3 + [ptr] * 5 + [ct.c_size_t, ct.c_int]


@t.library.custom_op("raisimdl::weight_bias", mutates_args=())
def weight_bias(x: t.Tensor, g: t.Tensor) -> tuple[t.Tensor, t.Tensor]:
    m, k = x.shape
    n = g.size(1)
    if not (
        g.shape == (m, n)
        and m in (2400, 6144, 10000)
        and (k, n) in ((256, 768), (256, 1024), (1024, 256), (256, 256))
        and x.dtype == g.dtype == t.bfloat16
        and x.device == g.device
        and x.is_cuda
    ):
        raise ValueError("unexpected inputs to weight_bias")
    x, g = x.contiguous(), g.contiguous()
    if x.data_ptr() % 256 or g.data_ptr() % 256:
        return g.T @ x, g.sum(0)
    w, b = _fake_wb(x, g)
    choice = 2 if m == 2400 and max(k, n) == 1024 else 0
    if m == 10000 and n == 768:
        choice = 4
    with t.cuda.device(x.device):
        ws = t.empty(4194304, dtype=t.uint8, device=x.device)
        ret = lib.weight_bias_grad(
            t.cuda.current_stream().cuda_stream,
            m,
            k,
            n,
            g.data_ptr(),
            x.data_ptr(),
            b.data_ptr(),
            w.data_ptr(),
            ws.data_ptr(),
            ws.numel(),
            choice,
        )
        if ret == -1:
            return g.T @ x, g.sum(0)
        check(ret)
    return w, b


@weight_bias.register_fake
def _fake_wb(x, g):
    return x.new_empty((g.shape[1], x.shape[1])), x.new_empty((g.shape[1],))


@t.library.custom_op("raisimdl::fast_qkv", mutates_args=())
def fast_qkv(x: t.Tensor, w: t.Tensor, b: t.Tensor) -> t.Tensor:
    return train_project(x, w, b)


fast_qkv.register_fake(_fake)


def _grad_qkv(ctx, dy):
    x, w = ctx.saved_tensors
    return dy @ w, *weight_bias(x.reshape(-1, 256), dy.reshape(-1, 768))


fast_qkv.register_autograd(_grad_qkv, setup_context=_ctx)


@t.library.custom_op("raisimdl::fast_ff", mutates_args=())
def fast_ff(
    x: t.Tensor, up: t.Tensor, b1: t.Tensor, down: t.Tensor, b2: t.Tensor
) -> tuple[t.Tensor, t.Tensor, t.Tensor]:
    return gelu_block(x, up, b1, down, b2)


fast_ff.register_fake(_fake_gelu)


@t.library.custom_op("raisimdl::fast_activation_grad", mutates_args=())
def gelu_grad(dy: t.Tensor, w: t.Tensor, aux: t.Tensor) -> t.Tensor:
    return _dispatch(dy, w, aux=aux.contiguous(), back=True, fast=True)


@gelu_grad.register_fake
def _fake_grad(dy, w, aux):
    return t.empty_like(aux)


def _grad_ff(ctx, dy, _a, _b):
    x, up, down, mid, aux = ctx.saved_tensors
    dg = gelu_grad(dy, down, aux).view(-1, 1024)
    return (
        (dg @ up).view_as(x),
        *weight_bias(x.reshape(-1, 256), dg),
        *weight_bias(mid.reshape(-1, 1024), dy.reshape(-1, 256)),
    )


fast_ff.register_autograd(_grad_ff, setup_context=_ctx_gelu)


@t.library.custom_op("raisimdl::square_projection", mutates_args=())
def square_projection(x: t.Tensor, w: t.Tensor, b: t.Tensor) -> t.Tensor:
    if x.numel() in (6144 * 256, 10000 * 256):
        return t.nn.functional.linear(x, w, b)
    return _dispatch(x, w, b.contiguous(), n=256)


@square_projection.register_fake
def _fake_square(x, w, b):
    return x.new_empty(x.shape)


def _square_grad(ctx, dy):
    x, w = ctx.saved_tensors
    g = dy.reshape(-1, 256)
    a = x.reshape(-1, 256)
    if g.shape[0] in (6144, 10000):
        return dy @ w, *weight_bias(a, g)
    return dy @ w, g.T @ a, g.sum(0)


square_projection.register_autograd(_square_grad, setup_context=_ctx)
