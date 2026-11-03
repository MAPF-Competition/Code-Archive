"""
train_zone.py — learn a zone "future demand / value" predictor for rebalancing.

Self-supervised: from the C++ gopt zone logs (rows = [timestep, agent_density(Z*Z),
task_density(Z*Z)]), learn  f(agent_density_t, task_density_t) -> task_density_{t+H},
i.e. predict where free tasks will be H steps ahead. The scheduler then biases
assignment toward high-predicted-demand zones (GRAND-style rebalancing), guiding free
agents to where work is about to appear instead of only where it is now.

Trains on GPU (torch cu124), exports the per-zone target as a tiny scorer the C++
scheduler reads (LORR_ZONE_MODEL). At inference the C++ side computes the current
(agent,task) density and would need the model; to keep the C++ side dependency-free we
instead export a LINEAR model (W: 2*Z*Z -> Z*Z) as plain floats and evaluate it in C++.
Here we save W,b; a companion step writes the static zone_score for a given state, OR
we keep it fully learned by shipping W,b and doing the matmul in C++ (small).

Usage: python -m lrr_sched.train_zone --logs 'data/zlogs/*.csv' --out data/zone_lin.bin --H 30
"""
from __future__ import annotations

import argparse
import glob

import numpy as np
import torch
import torch.nn as nn


def load(patterns, Z, H):
    D = Z * Z
    X, Y = [], []
    files = []
    for p in patterns:
        files.extend(sorted(glob.glob(p)))
    for f in files:
        try:
            a = np.loadtxt(f, delimiter=",", dtype=np.float32)
        except Exception:
            continue
        if a.ndim != 2 or a.shape[1] != 1 + 2 * D or len(a) <= H:
            continue
        adens = a[:, 1:1 + D]
        tdens = a[:, 1 + D:1 + 2 * D]
        # normalize per-row by total agents/tasks (scale-free zone fractions)
        an = adens / np.maximum(adens.sum(1, keepdims=True), 1)
        tn = tdens / np.maximum(tdens.sum(1, keepdims=True), 1)
        feat = np.concatenate([an, tn], axis=1)            # (T, 2D)
        # label = task fraction H steps later
        Xf = feat[:-H]
        Yf = tn[H:]
        X.append(Xf)
        Y.append(Yf)
    if not X:
        raise SystemExit("no usable logs")
    return np.concatenate(X), np.concatenate(Y), files


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", nargs="+", required=True)
    ap.add_argument("--out", default="data/zone_lin.bin")
    ap.add_argument("--Z", type=int, default=8)
    ap.add_argument("--H", type=int, default=30)
    ap.add_argument("--epochs", type=int, default=300)
    ap.add_argument("--mlp", action="store_true", help="train MLP (else linear, C++-friendly)")
    args = ap.parse_args()
    Z, D = args.Z, args.Z * args.Z
    X, Y, files = load(args.logs, Z, args.H)
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    n = len(X)
    rng = np.random.default_rng(0)
    idx = rng.permutation(n)
    k = int(0.85 * n)
    Xtr = torch.tensor(X[idx[:k]], device=dev); Ytr = torch.tensor(Y[idx[:k]], device=dev)
    Xva = torch.tensor(X[idx[k:]], device=dev); Yva = torch.tensor(Y[idx[k:]], device=dev)

    if args.mlp:
        model = nn.Sequential(nn.Linear(2 * D, 256), nn.ReLU(),
                              nn.Linear(256, 256), nn.ReLU(), nn.Linear(256, D)).to(dev)
    else:
        model = nn.Linear(2 * D, D).to(dev)
    opt = torch.optim.AdamW(model.parameters(), lr=1e-3, weight_decay=1e-5)
    lossf = nn.MSELoss()
    # baseline: predict persistence (current task density = future) -> MSE
    base = lossf(Xva[:, D:], Yva).item()
    best = 1e9
    log = [f"device={dev} n={n} files={len(files)} H={args.H} D={D} baseline(persist)_val_mse={base:.6f}"]
    for ep in range(args.epochs):
        model.train()
        perm = torch.randperm(len(Xtr), device=dev)
        for b in range(0, len(Xtr), 4096):
            bi = perm[b:b + 4096]
            opt.zero_grad()
            loss = lossf(model(Xtr[bi]), Ytr[bi]); loss.backward(); opt.step()
        model.eval()
        with torch.no_grad():
            vmse = lossf(model(Xva), Yva).item()
        if vmse < best:
            best = vmse
            if not args.mlp:
                W = model.weight.detach().cpu().numpy().astype(np.float32)   # (D, 2D)
                bvec = model.bias.detach().cpu().numpy().astype(np.float32)  # (D,)
                # export: Z, D, then W (D*2D row-major), then b (D)
                with open(args.out, "wb") as fo:
                    np.array([Z], dtype=np.int32).tofile(fo)
                    W.tofile(fo); bvec.tofile(fo)
            else:
                torch.save(model.state_dict(), args.out + ".pt")
        if ep % 30 == 0 or ep == args.epochs - 1:
            log.append(f"ep {ep:3d} val_mse {vmse:.6f} (persist {base:.6f})")
    impr = 100 * (1 - best / base) if base else 0
    log.append(f"BEST val_mse {best:.6f} vs persist {base:.6f}  improvement {impr:.1f}%  -> {args.out}")
    open("data/train_zone.log", "w").write("\n".join(log) + "\n")
    print(log[-1])


if __name__ == "__main__":
    main()
