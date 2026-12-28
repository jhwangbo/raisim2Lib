"""Recognize packed QKV causal attention and compile the surrounding graph with Inductor."""

import operator

import torch
from torch.fx import Node
from torch.nn import functional as F

from . import short_attention  # noqa: F401  Registers the custom ops.


def op(node, kind, target):
    return isinstance(node, Node) and node.op == kind and node.target == target


def match(a):
    if (
        not op(a, "call_function", F.scaled_dot_product_attention)
        or len(a.args) != 3
        or (a.kwargs != {"is_causal": True} and set(a.kwargs) != {"attn_mask"})
    ):
        return
    q, k, v = a.args
    if not all(
        op(n, "call_function", operator.getitem) and n.args[1] == i for i, n in enumerate((q, k, v))
    ):
        return
    u = q.args[0]
    if (
        k.args[0] != u
        or v.args[0] != u
        or not op(u, "call_method", "unbind")
        or len(u.args) != 1
        or u.kwargs
    ):
        return
    perm = u.args[0]
    if not op(perm, "call_method", "permute") or perm.args[1:] != (2, 0, 3, 1, 4):
        return
    view = perm.args[0]
    if not op(view, "call_method", "view") or view.args[3:] != (3, 4, 64):
        return
    x = view.args[0]
    val = x.meta.get("example_value")
    if (
        not isinstance(val, torch.Tensor)
        or not val.is_cuda
        or val.dtype != torch.bfloat16
        or val.ndim != 3
    ):
        return
    b, t, d = val.shape
    if (
        not all(type(s) == int for s in (b, t, d))
        or d != 768
        or not 0 < t <= 32
        or not b
        or view.args[1:3] != (b, t)
    ):
        return
    if len(a.users) != 1:
        return
    trans = next(iter(a.users))
    if (
        not op(trans, "call_method", "transpose")
        or trans.args[1:] != (1, 2)
        or len(trans.users) != 1
    ):
        return
    flat = next(iter(trans.users))
    if not op(flat, "call_method", "reshape") or flat.args[1:] != (b, t, 256):
        return
    mask = a.kwargs.get("attn_mask")
    if "attn_mask" in a.kwargs:
        if not isinstance(mask, Node):
            return
        mv = mask.meta.get("example_value")
        if not (
            isinstance(mv, torch.Tensor)
            and mv.dtype == torch.bool
            and mv.device == val.device
            and mv.shape == (b, 1, t, t)
        ):
            return
    return x, flat, mask


def lower_training(graph, counts, fast=True):
    pairs = [m for n in graph.nodes if (m := match(n)) is not None]
    if not pairs:
        return
    for x, flat, mask in pairs:
        with graph.inserting_before(flat):
            if mask is None:
                packed = graph.call_function(torch.ops.raisimdl.short_causal_fwd.default, (x,))
            else:
                packed = graph.call_function(torch.ops.raisimdl.masked_fwd.default, (x, mask))
            out = graph.call_function(operator.getitem, (packed, 0))
        out.meta.update(flat.meta)
        flat.replace_all_uses_with(out)
    counts["packed_attention"] = len(pairs)
    from . import train_gradients  # noqa: F401
    from . import train_linear  # noqa: F401

    qkv_op = (
        torch.ops.raisimdl.fast_qkv.default if fast else torch.ops.raisimdl.train_project.default
    )
    ff_op = torch.ops.raisimdl.fast_ff.default if fast else torch.ops.raisimdl.gelu_block.default

    def linear(n, k, d):
        if not (
            op(n, "call_function", F.linear)
            and len(n.args) == 3
            and not n.kwargs
            and all(isinstance(v, Node) for v in n.args)
        ):
            return False
        x, w, b = [v.meta.get("example_value") for v in n.args]
        return (
            all(
                isinstance(t, torch.Tensor) and t.dtype == torch.bfloat16 and t.is_cuda
                for t in (x, w, b)
            )
            and w.shape == (d, k)
            and b.shape == (d,)
            and x.shape[-1] == k
            and all(type(t) == int for t in x.shape)
            and x.numel() // k in (2400, 6144, 10000)
        )

    for n in list(graph.nodes):
        if fast and linear(n, 256, 256):
            n.target = torch.ops.raisimdl.square_projection.default
            counts["square"] = counts.get("square", 0) + 1
        if linear(n, 256, 768):
            n.target = qkv_op
            counts["project"] = counts.get("project", 0) + 1
        if linear(n, 1024, 256):
            g = n.args[0]
            if (
                op(g, "call_function", F.gelu)
                and g.kwargs == {"approximate": "tanh"}
                and len(g.users) == 1
                and linear(g.args[0], 256, 1024)
                and len(g.args[0].users) == 1
            ):
                with graph.inserting_before(n):
                    block = graph.call_function(ff_op, (*g.args[0].args, *n.args[1:]))
                    y = graph.call_function(operator.getitem, (block, 0))
                n.replace_all_uses_with(y)
                counts["gelu"] = counts.get("gelu", 0) + 1
    if fast:
        counts["norm"] = lower_norm(graph)


def lower_norm(graph):
    from .residual_norm import pre_norm

    count = 0
    for n in list(graph.nodes):
        if not op(n, "call_function", F.layer_norm) or len(n.args) != 5 or n.kwargs:
            continue
        x, shape, w, b, eps = n.args
        if not (
            shape == (256,)
            and type(eps) == float
            and all(isinstance(v, Node) for v in (x, w, b))
            and len(x.users) == 2
        ):
            continue
        xv, wv, bv = [t.meta.get("example_value") for t in (x, w, b)]
        if not (
            all(
                isinstance(t, torch.Tensor) and t.dtype == torch.bfloat16 and t.is_cuda
                for t in (xv, wv, bv)
            )
            and all(type(i) == int for i in xv.shape)
            and xv.shape in ((100, 24, 256), (256, 24, 256), (400, 25, 256))
            and wv.shape == bv.shape == (256,)
        ):
            continue
        residual = next(u for u in x.users if u is not n)
        if (
            not op(residual, "call_function", operator.add)
            or residual.args[0] != x
            or not n < residual
            or residual.kwargs
            or len(residual.args) != 2
            or not isinstance(residual.args[1], Node)
        ):
            continue
        with graph.inserting_before(n):
            norm = graph.call_function(pre_norm, (x, w, b, eps))
            y = graph.call_function(operator.getitem, (norm, 0))
            skip = graph.call_function(operator.getitem, (norm, 1))
        residual.replace_input_with(x, skip)
        n.replace_all_uses_with(y)
        graph.erase_node(n)
        count += 1
    return count
