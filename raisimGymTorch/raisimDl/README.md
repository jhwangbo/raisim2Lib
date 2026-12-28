# raisimDl

An optional CUDA backend for PyTorch policies in raisimGymTorch. The standalone
CMake target builds a small native library and stages the `raisim_dl` Python
package. PyTorch owns the model, tensors, autograd and optimizer state.
The backend recognizes specific GRU and Transformer graphs and uses CUDA,
cuBLASLt and Triton for selected operations.

## Build and test

Use Linux, CMake 3.24+, a C++17 compiler, the NVIDIA CUDA toolkit including
nvcc and cuBLASLt, and Python 3.10+ with CUDA PyTorch and Triton. The
Transformer path needs BF16 hardware support. Development used an RTX 5070,
CUDA toolkit 13.1, PyTorch 2.14.1+cu130 and Triton 3.8.0. The compiler uses
internal PyTorch interfaces, so run the tests when changing versions.

From this directory with the [Gym virtual environment](../README.md) available,
run the following commands.

```bash
source ../.venv/bin/activate
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DPython_EXECUTABLE="$(command -v python)"
cmake --build build --parallel
ctest --test-dir build --output-on-failure
cmake --install build --prefix "$VIRTUAL_ENV"
```

CMake targets the visible GPU by default. On a build host without a visible
GPU, pass an explicit architecture such as `-DCMAKE_CUDA_ARCHITECTURES=120`
for the RTX 5070. Set `CUDACXX=/path/to/nvcc` before configuring to choose
a compiler. For development, you can skip installation and export
`PYTHONPATH="$PWD/build/python${PYTHONPATH:+:$PYTHONPATH}"`. Rebuild after
editing Python or CUDA sources and repeat the install step if using the
installed package.

The tests run against the build tree. They check backend registration,
in-place updates, outputs and gradients against PyTorch, recurrent resets,
attention cache writes, CUDA graph replay, Adam, and a synthetic PPO update.
The CUDA tests skip when PyTorch cannot see a GPU. Only the simulator
example needs an installed RaiSim SDK and a built Gym environment.

## Use with PyTorch

Importing `raisim_dl` registers the name `raisimDl`. Compile a normal PyTorch
module with fixed shapes. Run this example from the raisimDl directory.

```python
import torch
import raisim_dl
from examples.policies import TransformerPolicy

model = TransformerPolicy().cuda().bfloat16()
policy = torch.compile(model, backend="raisimDl", fullgraph=True, dynamic=False)
obs = torch.randn(100, 24, 103, device="cuda", dtype=torch.bfloat16)
model.zero_grad(set_to_none=True)
policy(obs).float().square().mean().backward()
```

For `nn.GRU`, enable recurrent tracing before calling the compiled model.
The GRU kernels use PyTorch matrix products for projections, while eager
PyTorch can use cuDNN. For a close FP32 comparison disable TF32 in both.
The package leaves these process-wide settings unchanged.

```python
import torch
import raisim_dl
from examples.policies import GRUPolicy

torch._dynamo.config.allow_rnn = True
torch.backends.cudnn.allow_tf32 = False
torch.backends.cuda.matmul.allow_tf32 = False
model = GRUPolicy().cuda()
policy = torch.compile(model, backend="raisimDl", fullgraph=True, dynamic=False)
obs = torch.randn(24, 100, 103, device="cuda")
hidden = torch.zeros(1, 100, 256, device="cuda")
keep = torch.ones(24, 100, 1, device="cuda")
actions, next_hidden = policy(obs, hidden, keep)
actions.square().mean().backward()
```

To inspect which patterns matched, create `backend = raisim_dl.Backend()`,
pass it to `torch.compile` and check `backend.counts` after the first call.

## Supported policies

See [policies.py](examples/policies.py) for the exact PyTorch expressions.
Use explicit dtypes, contiguous buffers, one CUDA device, and first-order
gradients. CPU graphs and CUDA autocast use the original graph. Other
unmatched operations use PyTorch or Inductor. Test new policy structures
against eager PyTorch before relying on their results.

- **GRU** — one FP32 layer with 256 hidden units and time-major observations.
  A keep mask of shape `[time, batch, 1]` resets hidden state after the current
  action. A 12-output linear head can be fused during one-step inference.
- **Transformer** — BF16, width 256, four heads, tanh GELU and no dropout.
  Training handles causal sequences of 1–32 tokens and explicit boolean masks
  of shape `[batch, 1, time, time]`. Additional projection and normalization
  kernels target 100 × 24, 256 × 24 and 400 × 25 batches. For cached inference
  use `torch.no_grad()`, 32 or 64 cache slots, and one valid zero-based int32
  position per world. Reset positions on termination and before reaching capacity.
- **Optimizer** — ordinary PyTorch optimizers work with the compiled model.
  The PPO examples also exercise a specialized Adam update for one fused,
  capturable parameter group with BF16 gradients and FP32 master parameters.
  It bypasses optimizer hooks and version bookkeeping. Use it only after
  backward with no retained graph, fixed hyperparameters and live buffers
  throughout replay. See [optimizer.py](python/raisim_dl/optimizer.py) for
  tensor and parameter-group checks.

## Run the benchmarks

```bash
python examples/bench.py --inductor --out build/policies.json
python examples/actor_update.py --out build/actor.json
python examples/iteration.py --threads 6 --rounds 10 --schedule both --out build/iteration.json
```

The first two commands time policy operations and a synthetic PPO actor
minibatch. The third runs headless ANYmal terrain simulation and needs
`rsg_anymal_terrain` built against the current SDK. It uses the enclosing
raisim2Lib checkout by default. Pass `--lib /path/to/raisim2Lib` to select
another build.

Each full iteration collects 400 steps per world, calculates GAE and runs
16 actor and critic updates. The single schedule uses 100 worlds together.
The overlap schedule alternates two groups of 50, allowing CPU simulation
of one group while the GPU evaluates the other. Both use frozen observation
statistics and learn from the rollout just collected. Paired timings reset
weights and worlds before each trial. To carry training state forward, use
`--methods rdl --schedule overlap --continuous`. These benchmarks measure
execution time and do not establish convergence.
