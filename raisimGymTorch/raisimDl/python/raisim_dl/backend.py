"""torch.compile backend for fixed-shape GRU and Transformer policies."""

import ctypes as ct
import operator
from pathlib import Path

import torch
from torch._dynamo import register_backend
from torch.fx import Node
from torch.nn import functional as F

try:
    lib = ct.CDLL(str(Path(__file__).with_name("_native.so")))
except OSError as exc:
    raise ImportError(
        f"Cannot load the raisimDl CUDA module. Build raisimDl with CMake and use "
        f"the installed package or build/python. {exc}"
    ) from exc
ptr = ct.c_void_p
for fn, count in [(lib.gru_f, 9), (lib.gru_b, 7), (lib.attention, 5)]:
    fn.argtypes = [ptr, ct.c_int] + [ptr] * count
lib.attention.argtypes += [ct.c_int] * 2


def check(code):
    if code:
        raise RuntimeError(f"CUDA launch error {code}")


def use_native(tensors, dtype):
    if torch.is_autocast_enabled("cuda"):
        return False
    return all(
        x.is_cuda
        and x.device.index == torch.cuda.current_device()
        and x.is_contiguous()
        and x.dtype == dtype
        and x.data_ptr() % 16 == 0
        for x in tensors
    )


class _MaskedGRU(torch.autograd.Function):
    @staticmethod
    def forward(ctx, x, h, keep, wi, wh, bi, bh, save):
        stream = torch.cuda.current_stream().cuda_stream
        t, b, _ = x.shape
        xp = F.linear(x, wi)
        out = h.new_empty((t, b, 256))
        states = h.new_empty((t, b, 256)) if t > 1 else None
        aux = h.new_empty((t, b, 1024)) if save else None
        prev = h[0]
        for i in range(t):
            hp = F.linear(prev, wh)
            nxt = states[i] if states is not None else torch.empty_like(prev)
            check(
                lib.gru_f(
                    stream,
                    b,
                    xp[i].data_ptr(),
                    hp.data_ptr(),
                    bi.data_ptr(),
                    bh.data_ptr(),
                    prev.data_ptr(),
                    keep[i].data_ptr(),
                    out[i].data_ptr(),
                    nxt.data_ptr(),
                    aux[i].data_ptr() if save else None,
                )
            )
            prev = nxt
        if save:
            ctx.save_for_backward(x, h, keep, wi, wh, aux, states)
        return out, prev.unsqueeze(0)

    @staticmethod
    @torch.autograd.function.once_differentiable
    def backward(ctx, dy, dh):
        x, h, keep, wi, wh, aux, states = ctx.saved_tensors
        t, b, d = x.shape
        stream = torch.cuda.current_stream().cuda_stream
        dy = dy.contiguous()
        dh = dh[0].clone(memory_format=torch.contiguous_format)
        gx = x.new_empty((t, b, 768))
        gh = torch.empty_like(gx)
        for i in reversed(range(t)):
            prev = states[i - 1] if i else h[0]
            check(
                lib.gru_b(
                    stream,
                    b,
                    aux[i].data_ptr(),
                    prev.data_ptr(),
                    keep[i].data_ptr(),
                    dy[i].data_ptr(),
                    dh.data_ptr(),
                    gx[i].data_ptr(),
                    gh[i].data_ptr(),
                )
            )
            dh.addmm_(gh[i], wh)
        xp, hp = gx.view(-1, 768), gh.view(-1, 768)
        prevs = torch.cat((h, states[:-1])) if t > 1 else h
        return (
            gx @ wi,
            dh.unsqueeze(0),
            None,
            xp.T @ x.view(-1, d),
            hp.T @ prevs.view(-1, 256),
            xp.sum(0),
            hp.sum(0),
            None,
        )


def masked_gru(x, h, keep, wi, wh, bi, bh, training=False):
    t, b, d = x.shape
    if (
        t
        and b
        and wi.shape == (768, d)
        and wh.shape == (768, 256)
        and bi.shape == bh.shape == (768,)
        and h.shape == (1, b, 256)
        and keep.shape == (t, b, 1)
        and not keep.requires_grad
        and use_native((x, h, keep, wi, wh, bi, bh), torch.float32)
    ):
        return _MaskedGRU.apply(x, h, keep, wi, wh, bi, bh, torch.is_grad_enabled())
    ys = []
    for i in range(t):
        y, h = torch.gru(x[i : i + 1], h, [wi, wh, bi, bh], True, 1, 0.0, training, False, False)
        h = h * keep[i]
        ys.append(y)
    return torch.cat(ys), h


def attention(qkv, keys, values, pos, warps):
    b = qkv.shape[0]
    if not (
        b
        and qkv.shape == (b, 1, 768)
        and keys.shape == values.shape
        and keys.shape in ((b, 4, 64, 64), (b, 4, 32, 64))
        and not torch.is_grad_enabled()
        and use_native((qkv, keys, values), torch.bfloat16)
        and pos.shape == (b,)
        and use_native((pos,), torch.int32)
    ):
        raise ValueError(
            "Expected contiguous BF16 decode buffers and int32 positions on current CUDA device"
        )
    out = qkv.new_empty((b, 1, 256))
    check(
        lib.attention(
            torch.cuda.current_stream().cuda_stream,
            b,
            qkv.data_ptr(),
            keys.data_ptr(),
            values.data_ptr(),
            pos.data_ptr(),
            out.data_ptr(),
            warps,
            keys.shape[2],
        )
    )
    return out


def is_op(n, target):
    return isinstance(n, Node) and n.target == target


def lower_recurrence(graph, fuse):
    """Match cat([gru(x[i:i+1], h_i)[0], ...]) with post-step reset masks."""
    for cat in list(graph.nodes):
        if not is_op(cat, torch.cat) or len(cat.args) != 1 or cat.kwargs:
            continue
        ys = cat.args[0]
        if not ys or not all(
            is_op(y, operator.getitem) and y.args[1] == 0 and is_op(y.args[0], torch.gru)
            for y in ys
        ):
            continue
        calls = [y.args[0] for y in ys]
        first = calls[0]
        if len(first.args) != 9 or not is_op(first.args[0], operator.getitem):
            continue
        x, h, weights = first.args[0].args[0], first.args[1], first.args[2]
        if (
            first.args[3:6] != (True, 1, 0.0)
            or first.args[7:] != (False, False)
            or len(weights) != 4
            or x.meta["example_value"].size(0) != len(ys)
        ):
            continue
        if any(len(y.users) != 1 for y in ys):
            continue
        matched = set(calls) | set(ys) | {n.args[0] for n in calls}
        prev = h
        for i, n in enumerate(calls):
            if (
                n.args[1] != prev
                or n.args[2:] != first.args[2:]
                or not is_op(n.args[0], operator.getitem)
                or n.args[0].args != (x, slice(i, i + 1))
            ):
                break
            hs = [u for u in n.users if is_op(u, operator.getitem) and u.args[1] == 1]
            if len(hs) != 1 or len(hs[0].users) != 1:
                break
            prev = next(iter(hs[0].users))
            if (
                not is_op(prev, operator.mul)
                or prev.args[0] != hs[0]
                or not is_op(prev.args[1], operator.getitem)
            ):
                break
            if i == 0:
                keep = prev.args[1].args[0]
            if prev.args[1].args != (keep, i):
                break
            matched.update((hs[0], prev, prev.args[1]))
        else:
            if not prev < cat or any(node not in matched for node in graph.nodes if first < node < cat):
                continue
            args = (x, h, keep, *weights)
            fn = masked_gru
            target = cat
            if fuse and len(ys) == 1 and len(cat.users) == 1 and not torch.is_grad_enabled():
                head = next(iter(cat.users))
                if (
                    is_op(head, F.linear)
                    and cat.next is head
                    and head.args[0] == cat
                    and len(head.args) == 3
                    and head.args[2] is not None
                    and all(isinstance(arg, Node) and arg < prev for arg in head.args[1:])
                ):
                    fn = gru_head
                    args += head.args[1:]
                    target = head
            if fn is masked_gru:
                args += (first.args[6],)
            with graph.inserting_before(prev):
                result = graph.call_function(fn, args)
                outputs = graph.call_function(operator.getitem, (result, 0))
                state = graph.call_function(operator.getitem, (result, 1))
            target.replace_all_uses_with(outputs)
            prev.replace_all_uses_with(state)
            return 1
    return 0


def lower_attention(graph, warps):
    """Exact static cache-write + masked SDPA pattern. Reject other mask semantics."""
    count = 0
    for a in list(graph.nodes):
        if (
            not is_op(a, F.scaled_dot_product_attention)
            or len(a.args) != 3
            or set(a.kwargs) != {"attn_mask"}
        ):
            continue
        q, k, v = a.args
        if not is_op(q, operator.getitem) or q.args[1] != 0 or not is_op(q.args[0], "unbind"):
            continue
        unbind = q.args[0]
        if len(unbind.args) != 1 or unbind.kwargs:
            continue
        perm = unbind.args[0]
        if not is_op(perm, "permute"):
            continue
        view = perm.args[0]
        if (
            perm.args[1:] != (2, 0, 3, 1, 4)
            or not is_op(view, "view")
            or view.args[2:] != (1, 3, 4, 64)
        ):
            continue
        if (
            k.meta["example_value"].shape[1:] not in ((4, 64, 64), (4, 32, 64))
            or k.meta["example_value"].dtype != torch.bfloat16
            or not k.meta["example_value"].is_cuda
        ):
            continue
        scatters = [u for node in (k, v) for u in node.users if is_op(u, "scatter_")]
        if len(scatters) != 2 or any(
            u.users or len(u.args) != 4 or u.kwargs or not u < a for u in scatters
        ):
            continue
        idx = scatters[0].args[2]
        if not all(
            s.args[:3] == (dest, 2, idx)
            and is_op(s.args[3], operator.getitem)
            and s.args[3].args == (unbind, j)
            for j, (s, dest) in enumerate(zip(scatters, (k, v)), 1)
        ):
            continue
        if (
            not is_op(idx, "expand_as")
            or len(idx.args) != 2
            or idx.args[1] is not scatters[0].args[3]
            or not is_op(idx.args[0], "view")
            or idx.args[0].args[2:] != (1, 1, 1)
        ):
            continue
        cast = idx.args[0].args[0]
        if not is_op(cast, "long"):
            continue
        pos = cast.args[0]
        packed, keys, values, positions = (
            n.meta.get("example_value") for n in (view.args[0], k, v, pos)
        )
        if any(t is None or not t.is_contiguous() or t.device != keys.device
               for t in (keys, packed, values, positions)):
            continue
        if (
            packed.shape != (keys.shape[0], 1, 768)
            or packed.dtype != torch.bfloat16
            or values.shape != keys.shape
            or values.dtype != keys.dtype
            or positions.shape != (keys.shape[0],)
            or positions.dtype != torch.int32
        ):
            continue
        mask = a.kwargs["attn_mask"]
        if not is_op(mask, operator.getitem) or mask.args[1] != (
            slice(None),
            None,
            None,
            slice(None),
        ):
            continue
        valid = mask.args[0]
        if (
            not is_op(valid, operator.le)
            or not is_op(valid.args[0], torch.arange)
            or valid.args[0].args != (k.meta["example_value"].shape[2],)
            or not is_op(valid.args[1], operator.getitem)
            or valid.args[1].args != (pos, (slice(None), None))
        ):
            continue
        if len(a.users) != 1:
            continue
        trans = next(iter(a.users))
        if len(trans.users) != 1:
            continue
        flat = next(iter(trans.users))
        if (
            not is_op(trans, "transpose")
            or trans.args[1:] != (1, 2)
            or not is_op(flat, "reshape")
            or flat.args[2:] != (1, 256)
        ):
            continue
        # The fused operation writes both caches at SDPA. Only move those
        # writes across the mask calculation, never across another cache user.
        allowed = {idx.args[0], idx, *scatters, mask, valid, *valid.args}
        if any(node not in allowed for node in graph.nodes if cast < node < a):
            continue
        with graph.inserting_before(a):
            new = graph.call_function(attention, (view.args[0], k, v, pos, warps))
        flat.replace_all_uses_with(new)
        for s in scatters:
            graph.erase_node(s)
        count += 1
    return count


class Backend:
    """Use with torch.compile(..., backend=Backend(), dynamic=False)."""

    def __init__(
        self, warps=4, algos=(1, 1, 1), proj=1, fuse=True, optimize_training=True, fast=True
    ):
        if (
            (algos is not None and len(algos) != 3)
            or warps not in (2, 4, 8)
            or any(not 0 <= i < 8 for i in [*(algos or ()), *([] if proj is None else [proj])])
        ):
            raise ValueError("invalid tuning configuration")
        self.proj = proj
        self.fuse = fuse
        self.algos = algos
        self.fast = fast
        self.optimize_training = optimize_training
        self.warps = warps
        self.counts = {}

    def __call__(self, gm, inputs):
        # Native pointers assume explicit dtypes. Keep AMP graphs in PyTorch.
        self.counts.clear()
        if torch.is_autocast_enabled("cuda") or not any(
            isinstance(t, torch.Tensor) and t.is_cuda for t in inputs
        ):
            return gm.forward
        graph = gm.graph
        # FX may classify an in-place method like cache.scatter_ as pure.
        # Only prune nodes made redundant by our own rewrites.
        leaves = {n for n in graph.nodes if not n.users}

        def preserve(n):
            return n in leaves or n.is_impure() or (
                n.op == "call_method" and n.target.endswith("_")
            )

        if (
            self.optimize_training
            and torch.is_grad_enabled()
            and any(n.target == F.scaled_dot_product_attention for n in gm.graph.nodes)
        ):
            from .train_compiler import lower_training

            lower_training(graph, self.counts, self.fast)
        if not self.counts.get("packed_attention"):
            self.counts["gru"] = lower_recurrence(graph, self.fuse)
            self.counts["decode"] = 0 if torch.is_grad_enabled() else lower_attention(graph, self.warps)
            if self.algos is not None:
                self.counts["ff"] = lower_ff(graph, self.algos)
            if self.proj is not None:
                self.counts["projection"] = lower_proj(graph, self.proj)
        if not any(self.counts.values()):
            return gm.forward
        graph.eliminate_dead_code(is_impure_node=preserve)
        graph.lint()
        gm.recompile()
        if self.counts.get("packed_attention"):
            return torch._inductor.compile(gm, inputs)
        return gm.forward


lib.ff.argtypes = [ptr, ct.c_int, ct.c_int] + [ptr] * 7 + [ct.c_size_t, ct.c_int]


def ff_gemm(mode, x, w, bias=None, aux=None, residual=None, algo=0):
    y = x.new_empty((*x.shape[:-1], 256 if mode >= 3 else 1024))
    ws = torch.empty(4 * 1024 * 1024, device=x.device, dtype=torch.uint8)
    code = lib.ff(
        torch.cuda.current_stream().cuda_stream,
        x.numel() // x.size(-1),
        mode,
        x.data_ptr(),
        w.data_ptr(),
        bias.data_ptr() if bias is not None else None,
        aux.data_ptr() if aux is not None else None,
        residual.data_ptr() if residual is not None else None,
        y.data_ptr(),
        ws.data_ptr(),
        ws.numel(),
        algo,
    )
    if code:
        raise RuntimeError(f"cuBLASLt mode {mode}, line {code // 100}, status {code % 100}")
    return y


class _FF(torch.autograd.Function):
    @staticmethod
    def forward(ctx, x, w1, b1, w2, b2, res, save, algos):
        aux = x.new_empty((*x.shape[:-1], 1024)) if save else None
        mid = ff_gemm(int(save), x, w1, b1, aux, algo=algos[0])
        y = ff_gemm(3, mid, w2, b2, residual=res, algo=algos[1])
        if save:
            ctx.save_for_backward(x, w1, w2, mid, aux)
            ctx.algo = algos[2]
        return y

    @staticmethod
    @torch.autograd.function.once_differentiable
    def backward(ctx, dy):
        x, w1, w2, mid, aux = ctx.saved_tensors
        gy = dy.contiguous().view(-1, 256)
        gmid = ff_gemm(2, gy, w2, aux=aux, algo=ctx.algo)
        return (
            (gmid @ w1).view_as(x),
            gmid.T @ x.view(-1, 256),
            gmid.sum(0),
            gy.T @ mid.view(-1, 1024),
            gy.sum(0),
            dy,
            None,
            None,
        )


def feed_forward(x, w1, b1, w2, b2, res, algos):
    if (
        isinstance(res, torch.Tensor)
        and x.shape == res.shape
        and x.size(-1) == 256
        and w1.shape == (1024, 256)
        and w2.shape == (256, 1024)
        and b1.shape == (1024,)
        and b2.shape == (256,)
        and use_native((x, w1, b1, w2, b2, res), torch.bfloat16)
    ):
        return _FF.apply(x, w1, b1, w2, b2, res, torch.is_grad_enabled(), algos)
    return res + F.linear(F.gelu(F.linear(x, w1, b1), approximate="tanh"), w2, b2)


def single_use_chain(*nodes):
    # Recomputing at the residual add must not cross an in-place update, even through an alias.
    return all(left.next is right and len(left.users) == 1 for left, right in zip(nodes, nodes[1:]))


def lower_ff(graph, algos):
    count = 0
    for add in list(graph.nodes):
        if not is_op(add, operator.add) or add.kwargs:
            continue
        res, down = add.args
        if not isinstance(res, Node) or not is_op(down, F.linear) or len(down.args) != 3:
            continue
        gelu = down.args[0]
        if not is_op(gelu, F.gelu) or gelu.kwargs.get("approximate") != "tanh":
            continue
        up = gelu.args[0]
        if (
            not is_op(up, F.linear)
            or len(up.args) != 3
            or up.args[2] is None
            or down.args[2] is None
            or not single_use_chain(up, gelu, down, add)
        ):
            continue
        with graph.inserting_before(add):
            ff = graph.call_function(feed_forward, (*up.args, *down.args[1:], res, algos))
        add.replace_all_uses_with(ff)
        count += 1
    return count


lib.gru_head.argtypes = [ptr, ct.c_int] + [ptr] * 10


def gru_head(x, h, keep, wi, wh, bi, bh, head, bias):
    _, b, d = x.shape
    if (
        b
        and x.shape == (1, b, d)
        and h.shape == (1, b, 256)
        and keep.shape == (1, b, 1)
        and wi.shape == (768, d)
        and wh.shape == (768, 256)
        and bi.shape == bh.shape == (768,)
        and head.shape == (12, 256)
        and bias.shape == (12,)
        and not torch.is_grad_enabled()
        and use_native((x, h, keep, wi, wh, bi, bh, head, bias), torch.float32)
    ):
        xp = F.linear(x[0], wi)
        hp = F.linear(h[0], wh)
        a = x.new_empty((1, b, 12))
        n = torch.empty_like(h)
        check(
            lib.gru_head(
                torch.cuda.current_stream().cuda_stream,
                b,
                xp.data_ptr(),
                hp.data_ptr(),
                bi.data_ptr(),
                bh.data_ptr(),
                h.data_ptr(),
                keep.data_ptr(),
                head.data_ptr(),
                bias.data_ptr(),
                a.data_ptr(),
                n.data_ptr(),
            )
        )
        return a, n
    y, n = masked_gru(x, h, keep, wi, wh, bi, bh)
    return F.linear(y, head, bias), n


class _Projection(torch.autograd.Function):
    @staticmethod
    def forward(ctx, x, w, b, res, algo):
        ctx.save_for_backward(x, w)
        return ff_gemm(4, x, w, b, residual=res, algo=algo)

    @staticmethod
    @torch.autograd.function.once_differentiable
    def backward(ctx, dy):
        x, w = ctx.saved_tensors
        grad = dy.reshape(-1, 256)
        return dy @ w, grad.T @ x.reshape(-1, 256), grad.sum(0), dy, None


def projection(x, w, b, res, algo):
    if (
        isinstance(res, torch.Tensor)
        and x.shape == res.shape
        and x.size(-1) == 256
        and w.shape == (256, 256)
        and b.shape == (256,)
        and use_native((x, w, b, res), torch.bfloat16)
    ):
        return _Projection.apply(x, w, b, res, algo)
    return res + F.linear(x, w, b)


def lower_proj(graph, algo):
    count = 0
    for add in list(graph.nodes):
        if not is_op(add, operator.add) or add.kwargs:
            continue
        res, linear = add.args
        if (
            not is_op(linear, F.linear)
            or len(linear.args) != 3
            or linear.args[2] is None
            or not single_use_chain(linear, add)
            or not isinstance(res, Node)
        ):
            continue
        if linear.args[1].meta["example_value"].shape != (256, 256):
            continue
        with graph.inserting_before(add):
            proj = graph.call_function(projection, (*linear.args, res, algo))
        add.replace_all_uses_with(proj)
        count += 1
    return count


@register_backend(name="raisimDl")
def raisim_backend(gm, example_inputs):
    """Explicit opt-in for the supported fixed shapes. Capture for repeated execution."""
    return Backend()(gm, example_inputs)
