"""Head-to-head steady state timings with pinned shapes and identical inputs."""

import argparse
import json
import random
import statistics
import time
from pathlib import Path

import torch

from policies import GRUPolicy, TransformerPolicy, new_cache
from raisim_dl import Backend


def capture(fn):
    # PyTorch owns the captured intermediates. Inputs, weights, outputs stay live.
    for _ in range(5):
        fn()
    torch.cuda.synchronize()
    graph = torch.cuda.CUDAGraph()
    with torch.cuda.graph(graph, stream=torch.cuda.current_stream()):
        out = fn()

    def replay():
        graph.replay()
        return out

    replay.owners = (fn, graph, out)
    return replay


def timing(funcs, rounds=21, repeat=50):
    order = list(funcs)
    rng = random.Random(52)
    data = {name: [] for name in order}
    for idx in range(rounds + 3):
        rng.shuffle(order)
        for name in order:
            f = funcs[name]
            f()
            torch.cuda.synchronize()
            start = time.perf_counter_ns()
            for _ in range(repeat):
                f()
            torch.cuda.synchronize()
            if idx >= 3:
                data[name].append((time.perf_counter_ns() - start) / (1000 * repeat))
    result = {}
    for name, values in data.items():
        q = statistics.quantiles(values, n=4, method="inclusive")
        print(f"{name:25s} {q[1]:9.2f} us    IQR {q[0]:.2f} - {q[2]:.2f}", flush=True)
        result[name] = {"median_us": q[1], "q1_us": q[0], "q3_us": q[2], "samples_us": values}
    return result


def build(case, batch):
    cuda = {"device": "cuda"}
    is_gru = case.startswith("gru")
    train = case.endswith("train")
    n = 24 if train else 1
    dtype = torch.float32 if is_gru else torch.bfloat16
    model = (
        (GRUPolicy() if is_gru else TransformerPolicy()).to(device="cuda", dtype=dtype).train(train)
    )
    if is_gru:
        inputs = (
            torch.randn(n, batch, 103, **cuda),
            torch.randn(1, batch, 256, **cuda),
            (torch.rand(n, batch, 1, **cuda) > 0.04).float(),
        )
    else:
        inputs = (torch.randn(batch, n, 103, dtype=dtype, **cuda),)
        if not train:
            inputs += (
                torch.randn_like(new_cache(batch)),
                torch.full((batch,), 63, **cuda, dtype=torch.int32),
            )
    return model, inputs


def make_step(model, inputs, fn, train):
    if not train:
        return lambda: fn(*inputs)
    target = torch.randn(
        *inputs[0].shape[:2],
        12,
        device="cuda",
        generator=torch.Generator(device="cuda").manual_seed(25),
    )

    def step():
        model.zero_grad(set_to_none=True)
        y = fn(*inputs)
        if isinstance(y, tuple):
            y = y[0]
        loss = (y.float() - target).square().mean()
        loss.backward()
        return loss

    return step


def cell_reference(model):
    # Same weights and masks as the nn.GRU loop, without repeated cuDNN calls.
    def run(obs, h, keep):
        y = []
        state = h[0]
        for t in range(obs.size(0)):
            state = torch.gru_cell(obs[t], state, *model.gru.parameters())
            y.append(state)
            state = state * keep[t]
        return model.head(torch.stack(y)), state.unsqueeze(0)

    return run


def compare(case, batch, args):
    print(case, batch, flush=True)
    train = case.endswith("train")
    model, inputs = build(case, batch)
    with torch.set_grad_enabled(train):
        eager = make_step(model, inputs, model, train)
        funcs = {"eager": eager, "torch_graph": capture(eager)}
        if case.startswith("gru"):
            funcs["cell_graph"] = capture(make_step(model, inputs, cell_reference(model), train))
        if args.inductor:
            ind = torch.compile(model, backend="inductor", fullgraph=True, dynamic=False)
            step = make_step(model, inputs, ind, train)
            funcs["inductor_graph"] = capture(step)
        for label, backend in variants(case, args):
            comp = torch.compile(model, backend=backend, fullgraph=True, dynamic=False)
            candidate = make_step(model, inputs, comp, train)
            funcs[label] = capture(candidate)
            print(label, backend.counts)
            assert sum(backend.counts.values()) > 0
        # Different activation graphs may allocate different grad buffers. Check
        # captured losses / predictions for the exact functions that we timed.
        ref = funcs["torch_graph"]()
        for key, f in funcs.items():
            y = f()
            if isinstance(y, tuple):
                torch.testing.assert_close(y, ref, rtol=1e-4, atol=1e-5)
            else:
                err = (y.float() - ref.float()).norm() / ref.float().norm().clamp_min(1e-8)
                assert err.item() < (1e-4 if case.startswith("gru") else 0.02), (key, err)
        return timing(funcs, args.rounds, args.train_reps if train else args.reps)


def variants(case, args):
    if not args.tune and case == "transformer_train":
        return [
            ("legacy", Backend(optimize_training=False)),
            ("previous", Backend(fast=False)),
            ("rdl", Backend()),
        ]
    if args.tune and case == "gru":
        return [("rdl_base", Backend(fuse=False)), ("rdl_head", Backend())]
    if args.tune and case.startswith("transformer"):
        group = (
            [(f"attention_{w}", Backend(w, None, None)) for w in (2, 4, 8)]
            if case == "transformer"
            else []
        )
        group += [
            (f"ff_{i}", Backend(4, (i, i, i), None, optimize_training=False)) for i in range(4)
        ]
        return group + [
            (f"proj_{i}", Backend(4, (1, 1, 1), i, optimize_training=False)) for i in range(4)
        ]
    return [("rdl", Backend())]


def configure():
    if not torch.cuda.is_available():
        raise SystemExit("CUDA device unavailable")
    torch.set_num_threads(1)
    torch.manual_seed(34)
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False
    torch._dynamo.config.allow_rnn = True
    torch._dynamo.config.recompile_limit = 64
    torch.cuda.set_stream(torch.cuda.Stream())


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument(
        "--cases", nargs="+", default=["gru", "gru_train", "transformer", "transformer_train"]
    )
    p.add_argument("--batches", type=int, nargs="+", default=[100])
    p.add_argument("--tune", action="store_true")
    p.add_argument("--inductor", action="store_true")
    p.add_argument("--reps", type=int, default=100)
    p.add_argument("--train-reps", type=int, default=6)
    p.add_argument("--rounds", type=int, default=21)
    p.add_argument("--out", default="results.json")
    args = p.parse_args()
    configure()
    result = {
        "settings": vars(args),
        "torch": torch.__version__,
        "gpu": torch.cuda.get_device_name(),
        "cases": {},
    }
    for b in args.batches:
        for case in args.cases:
            result["cases"][case + "_" + str(b)] = compare(case, b, args)
            Path(args.out).write_text(json.dumps(result, indent=2) + "\n")
