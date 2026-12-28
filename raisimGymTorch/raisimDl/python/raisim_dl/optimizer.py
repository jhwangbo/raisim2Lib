"""CUDA graph path for dense BF16 model gradients and the FP32 Adam master copy."""

import ctypes as ct

import torch

from .backend import check, lib, ptr


class _Entry(ct.Structure):
    _fields_ = [(k, ptr) for k in ("grad", "model", "master", "first", "second", "step")] + [
        ("size", ct.c_int),
        ("offset", ct.c_int),
    ]


lib.update_adam.argtypes = [
    ptr,
    ct.POINTER(_Entry),
    ct.c_int,
    ptr,
    ct.c_int,
    ct.c_float,
    ct.c_double,
    ct.c_double,
    ct.c_float,
    ct.c_float,
]


@torch.no_grad()
def adam_update(params, opt, max_norm=1.0):
    """Update from model grads after backward. Run the first step via torch to initialize state."""
    if type(opt) != torch.optim.Adam or len(opt.param_groups) != 1:
        raise ValueError("requires a single Adam parameter group")
    group = opt.param_groups[0]
    master = group["params"]
    if not (
        0 < len(params) == len(master) <= 32
        and group["fused"]
        and group["capturable"]
        and not any(group.get(k) for k in ("maximize", "amsgrad", "weight_decay", "differentiable"))
        and isinstance(group["lr"], float)
        and max_norm > 0
    ):
        raise ValueError("unsupported Adam options")
    entries = (_Entry * len(params))()
    blocks = 0
    for i, (p, m) in enumerate(zip(params, master, strict=True)):
        state = opt.state[m]
        if not state:
            raise ValueError("initialize Adam state before capture")
        tensors = (p.grad, p, m, state["exp_avg"], state["exp_avg_sq"], state["step"])
        if (
            p.numel() % 4
            or p.numel() == 0
            or p.numel() > 2**30
            or any(
                a is None
                or a.device != params[0].device
                or not a.is_cuda
                or not a.is_contiguous()
                or a.dtype != (torch.bfloat16 if j < 2 else torch.float32)
                or (a.numel() != 1 if j == 5 else a.shape != p.shape)
                or a.data_ptr() % (8 if j < 2 else 16 if j < 5 else 4)
                for j, a in enumerate(tensors)
            )
        ):
            raise ValueError("unsupported tensor layout")
        entries[i] = _Entry(*(v.data_ptr() for v in tensors), p.numel(), 0)
        blocks += (p.numel() + 1023) // 1024
    with torch.cuda.device(params[0].device):
        scratch = torch.empty(max(blocks, 65), device=params[0].device, dtype=torch.float32)
        check(
            lib.update_adam(
                torch.cuda.current_stream().cuda_stream,
                entries,
                len(params),
                scratch.data_ptr(),
                scratch.numel(),
                group["lr"],
                *group["betas"],
                group["eps"],
                max_norm,
            )
        )
