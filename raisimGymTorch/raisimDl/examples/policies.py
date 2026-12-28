"""Reference policies written entirely in PyTorch. Time-major GRU, batch-major Transformer."""

import torch
import torch.nn.functional as F
from torch import nn


class GRUPolicy(nn.Module):
    def __init__(self, inputs=103, width=256):
        super().__init__()
        self.gru = nn.GRU(inputs, width)
        self.head = nn.Linear(width, 12)

    def forward(self, obs, hidden, keep):
        outputs = []
        for t in range(obs.size(0)):
            y, hidden = self.gru(obs[t : t + 1], hidden)
            hidden = hidden * keep[t]  # action is pre-reset, next hidden state is post-reset
            outputs.append(y)
        return self.head(torch.cat(outputs)), hidden


class Block(nn.Module):
    def __init__(self, width=256):
        super().__init__()
        self.norm = nn.LayerNorm(width)
        self.qkv = nn.Linear(width, 3 * width)
        self.proj = nn.Linear(width, width)
        self.norm2 = nn.LayerNorm(width)
        self.mlp = nn.Sequential(
            nn.Linear(width, 4 * width), nn.GELU(approximate="tanh"), nn.Linear(4 * width, width)
        )

    def forward(self, x, cache=None, pos=None, mask=None):
        b, t, d = x.shape
        qkv = self.qkv(self.norm(x))
        q, k, v = qkv.view(b, t, 3, 4, d // 4).permute(2, 0, 3, 1, 4).unbind()
        if cache is None:
            if mask is None:
                a = F.scaled_dot_product_attention(q, k, v, is_causal=True)
            else:
                a = F.scaled_dot_product_attention(q, k, v, attn_mask=mask)
        else:
            keys, values = cache
            index = pos.long().view(b, 1, 1, 1).expand_as(k)
            keys.scatter_(2, index, k)
            values.scatter_(2, index, v)
            valid = torch.arange(keys.shape[2], device=x.device) <= pos[:, None]
            a = F.scaled_dot_product_attention(q, keys, values, attn_mask=valid[:, None, None, :])
        x = x + self.proj(a.transpose(1, 2).reshape(b, t, d))
        return x + self.mlp(self.norm2(x))


class TransformerPolicy(nn.Module):
    def __init__(self, inputs=103, width=256):
        super().__init__()
        self.embed = nn.Linear(inputs, width)
        self.blocks = nn.ModuleList([Block(width) for _ in range(2)])
        self.head = nn.Linear(width, 12)

    def forward(self, obs, cache=None, pos=None, mask=None):
        x = self.embed(obs)
        for i, block in enumerate(self.blocks):
            x = block(x, None if cache is None else cache[i], pos, mask)
        return self.head(x)


def new_cache(batch, device="cuda", length=64):
    return torch.zeros(2, 2, batch, 4, length, 64, device=device, dtype=torch.bfloat16)
