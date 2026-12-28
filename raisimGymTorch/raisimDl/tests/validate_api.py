"""Exercise the registered name without changing Dynamo settings."""

import torch
from torch import nn

import raisim_dl


def check_api(device):
    model = nn.Linear(256, 256, device=device)

    def policy(x, steps):
        # The counter has no downstream consumers in the FX graph.
        steps.add_(1)
        return x + model(x)

    x = torch.randn(4, 256, device=device, requires_grad=True)
    counter = torch.zeros((), device=device)
    expected = policy(x, counter)
    counter.zero_()
    compiled = torch.compile(policy, backend="raisimDl", fullgraph=True, dynamic=False)
    actual = compiled(x, counter)
    assert counter.item() == 1
    torch.testing.assert_close(actual, expected)
    args = (x, *model.parameters())
    torch.testing.assert_close(
        torch.autograd.grad(actual.sum(), args), torch.autograd.grad(expected.sum(), args)
    )


if __name__ == "__main__":
    assert torch._dynamo.lookup_backend("raisimDl") is raisim_dl.raisim_backend
    check_api("cpu")
    if torch.cuda.is_available():
        check_api("cuda")
