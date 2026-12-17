#!/usr/bin/env python3
"""Weighted SWA (Model Soup) merger for rsl_rl Go2 checkpoints + TorchScript export."""

from __future__ import annotations

import argparse
import copy
from pathlib import Path
import torch
import torch.nn as nn


class ActorMLP(nn.Module):
    def __init__(self, in_dim: int = 235):
        super().__init__()
        self.actor = nn.Sequential(
            nn.Linear(in_dim, 512),
            nn.ELU(),
            nn.Linear(512, 256),
            nn.ELU(),
            nn.Linear(256, 128),
            nn.ELU(),
            nn.Linear(128, 12),
        )

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.actor(obs)


def flat_actor(sd: dict) -> torch.Tensor:
    return torch.cat([v.float().flatten() for k, v in sd.items() if k.startswith("actor.")])


def main():
    p = argparse.ArgumentParser(description="Merge rsl_rl checkpoints via weighted SWA and export TorchScript.")
    p.add_argument(
        "--inputs",
        nargs="+",
        required=True,
        help="List of path:weight pairs (weights will be normalized if sum != 1).",
    )
    p.add_argument("--out-ckpt", required=True, help="Output merged rsl_rl checkpoint .pt")
    p.add_argument("--out-pt", required=True, help="Output TorchScript policy .pt")
    args = p.parse_args()

    items: list[tuple[Path, float, dict]] = []
    total_w = 0.0
    for spec in args.inputs:
        path_s, w_s = spec.rsplit(":", 1)
        w = float(w_s)
        ck = torch.load(path_s, map_location="cpu", weights_only=False)
        items.append((Path(path_s), w, ck))
        total_w += w

    items = [(path, w / total_w, ck) for path, w, ck in items]

    ref_sd = items[0][2]["model_state_dict"]
    v0 = flat_actor(ref_sd)
    print(f"[SWA] Base: {items[0][0].name} (w={items[0][1]:.4f})")
    for path, w, ck in items[1:]:
        v = flat_actor(ck["model_state_dict"])
        cos = torch.nn.functional.cosine_similarity(v0, v, dim=0).item()
        l2 = (v - v0).norm().item()
        print(f"[SWA]   + {path.name} (w={w:.4f}) | cos={cos:.6f} | L2={l2:.4f}")

    merged = copy.deepcopy(items[0][2])
    msd = merged["model_state_dict"]
    for k in msd.keys():
        if torch.is_floating_point(msd[k]):
            acc = torch.zeros_like(msd[k], dtype=torch.float32)
            for _, w, ck in items:
                acc += w * ck["model_state_dict"][k].float()
            msd[k] = acc.to(msd[k].dtype)

    out_ckpt = Path(args.out_ckpt).resolve()
    out_ckpt.parent.mkdir(parents=True, exist_ok=True)
    torch.save(merged, str(out_ckpt))

    in_dim = int(msd["actor.0.weight"].shape[1])
    export_mod = ActorMLP(in_dim=in_dim).eval()
    actor_sd = {k[len("actor."):]: v for k, v in msd.items() if k.startswith("actor.")}
    export_mod.actor.load_state_dict(actor_sd)

    ts = torch.jit.script(export_mod)
    out_pt = Path(args.out_pt).resolve()
    out_pt.parent.mkdir(parents=True, exist_ok=True)
    ts.save(str(out_pt))

    x = torch.randn(4, in_dim)
    y1 = export_mod(x)
    y2 = torch.jit.load(str(out_pt))(x)
    diff = (y1 - y2).abs().max().item()
    assert diff < 1e-5, f"TorchScript export mismatch: {diff}"
    print(f"[SWA] Saved ckpt={out_ckpt.name}, pt={out_pt.name} (in_dim={in_dim}, verify_diff={diff:.2e})")


if __name__ == "__main__":
    main()
