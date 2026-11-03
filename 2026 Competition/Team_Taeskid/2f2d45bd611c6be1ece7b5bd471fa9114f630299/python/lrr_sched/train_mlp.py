"""
train_mlp.py — MLP regressor for zone future-demand, exported as TorchScript for the
C++ (libtorch) scheduler.

Predicts f(agent_frac, task_frac) -> future (t+H) per-zone task fraction. This is a
regression problem (the target is near-deterministic and unimodal — confirmed: a
generative Flow model did far worse than persistence here), so an MLP is the right
tool. The scheduler subtracts a scaled prediction from assignment costs to steer free
agents toward zones where work is about to appear (GRAND-style learned rebalancing).

GPU training (torch cu124). Exports TorchScript (input: (B, 2D) -> (B, D)) so the C++
side runs a single forward pass with libtorch each timestep over D=64 zones.

Usage: python -m lrr_sched.train_mlp --logs 'data/zlogs/*.csv' --out data/zone_mlp.ts --H 30
"""
from __future__ import annotations

import argparse
import glob

import numpy as np
import torch
import torch.nn as nn


def load(patterns, Z, H):
    D = Z * Z
    X, Y, files = [], [], []
    for p in patterns:
        files.extend(sorted(glob.glob(p)))
    for f in files:
        try:
            a = np.loadtxt(f, delimiter=",", dtype=np.float32)
        except Exception:
            continue
        if a.ndim != 2 or a.shape[1] != 1 + 2 * D or len(a) <= H:
            continue
        ad = a[:, 1:1 + D]; td = a[:, 1 + D:1 + 2 * D]
        an = ad / np.maximum(ad.sum(1, keepdims=True), 1)
        tn = td / np.maximum(td.sum(1, keepdims=True), 1)
        X.append(np.concatenate([an, tn], 1)[:-H]); Y.append(tn[H:])
    if not X:
        raise SystemExit("no usable logs")
    return np.concatenate(X), np.concatenate(Y), files


class MLP(nn.Module):
    def __init__(self, D, hidden=256):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(2 * D, hidden), nn.SiLU(),
            nn.Linear(hidden, hidden), nn.SiLU(),
            nn.Linear(hidden, hidden), nn.SiLU(),
            nn.Linear(hidden, D),
        )

    def forward(self, x):
        y = self.net(x)
        y = torch.clamp(y, min=0.0)
        s = torch.clamp(y.sum(1, keepdim=True), min=1e-6)
        return y / s            # normalized per-zone future task fraction


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", nargs="+", required=True)
    ap.add_argument("--out", default="data/zone_mlp.ts")
    ap.add_argument("--Z", type=int, default=8)
    ap.add_argument("--H", type=int, default=30)
    ap.add_argument("--epochs", type=int, default=400)
    ap.add_argument("--hidden", type=int, default=256)
    args = ap.parse_args()
    Z, D = args.Z, args.Z * args.Z
    X, Y, files = load(args.logs, Z, args.H)
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    n = len(X); rng = np.random.default_rng(0); idx = rng.permutation(n); k = int(0.85 * n)
    Xtr = torch.tensor(X[idx[:k]], device=dev); Ytr = torch.tensor(Y[idx[:k]], device=dev)
    Xva = torch.tensor(X[idx[k:]], device=dev); Yva = torch.tensor(Y[idx[k:]], device=dev)
    model = MLP(D, args.hidden).to(dev)
    opt = torch.optim.AdamW(model.parameters(), lr=1e-3, weight_decay=1e-5)
    lossf = nn.MSELoss()
    base = lossf(Xva[:, D:], Yva).item()        # persistence baseline
    best = 1e9; log = [f"device={dev} n={n} files={len(files)} D={D} H={args.H} hidden={args.hidden} baseline(persist)_val_mse={base:.6f}"]
    for ep in range(args.epochs):
        model.train(); perm = torch.randperm(len(Xtr), device=dev)
        for b in range(0, len(Xtr), 4096):
            bi = perm[b:b + 4096]
            opt.zero_grad(); loss = lossf(model(Xtr[bi]), Ytr[bi]); loss.backward(); opt.step()
        model.eval()
        with torch.no_grad():
            vmse = lossf(model(Xva), Yva).item()
        if vmse < best:
            best = vmse
            ms = torch.jit.script(model.cpu()); ms.save(args.out); model.to(dev)
        if ep % 40 == 0 or ep == args.epochs - 1:
            log.append(f"ep {ep:3d} val_mse {vmse:.6f} (persist {base:.6f})")
    impr = 100 * (1 - best / base) if base else 0
    log.append(f"BEST val_mse {best:.6f} vs persist {base:.6f}  improvement {impr:.1f}%  -> {args.out}")
    open("data/train_mlp.log", "w").write("\n".join(log) + "\n")
    print(log[-1])


if __name__ == "__main__":
    main()
