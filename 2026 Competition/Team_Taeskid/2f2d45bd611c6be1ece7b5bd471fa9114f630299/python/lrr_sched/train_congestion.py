"""
train_congestion.py — train the tiny congestion predictor (CPU, fast).

Reads label shards produced by make_labels.py (rows = [feat(Z*Z) | label(Z*Z)]),
trains the MLP to map occupancy grid -> per-zone congestion, reports MSE vs a
mean-predictor baseline (so we know the model actually learned something), and
saves weights to congestion.pt.

Usage: python -m lrr_sched.train_congestion <out.pt> <shard1.bin> [shard2.bin ...]
"""
import sys

import numpy as np
import torch
import torch.nn as nn

from lrr_sched.congestion import ZONES, CongestionModel


def main():
    out_pt = sys.argv[1]
    shards = sys.argv[2:]
    D = ZONES * ZONES
    parts = [np.fromfile(s, dtype=np.float32).reshape(-1, 2 * D) for s in shards]
    data = np.concatenate(parts, axis=0)
    X = data[:, :D]
    Y = data[:, D:]
    n = len(X)
    rng = np.random.default_rng(0)
    idx = rng.permutation(n)
    k = int(0.85 * n)
    tr, va = idx[:k], idx[k:]
    Xtr, Ytr = torch.from_numpy(X[tr]), torch.from_numpy(Y[tr])
    Xva, Yva = torch.from_numpy(X[va]), torch.from_numpy(Y[va])

    # baseline: predict the training-mean congestion per zone
    mean_pred = torch.from_numpy(Y[tr].mean(axis=0, keepdims=True))
    base_mse = ((mean_pred - Yva) ** 2).mean().item()

    model = CongestionModel(zones=ZONES)
    net = model.net
    opt = torch.optim.AdamW(net.parameters(), lr=1e-3, weight_decay=1e-5)
    lossf = nn.MSELoss()
    best = 1e9
    log = [f"samples n={n} train={k} val={n-k} baseline_val_mse={base_mse:.6f}"]
    for ep in range(200):
        net.train()
        perm = torch.randperm(len(Xtr))
        for b in range(0, len(Xtr), 256):
            bi = perm[b:b + 256]
            opt.zero_grad()
            loss = lossf(net(Xtr[bi]), Ytr[bi])
            loss.backward()
            opt.step()
        net.eval()
        with torch.no_grad():
            vmse = lossf(net(Xva), Yva).item()
        if vmse < best:
            best = vmse
            model.save(out_pt)
        if ep % 20 == 0 or ep == 199:
            log.append(f"ep {ep:3d} val_mse {vmse:.6f} (baseline {base_mse:.6f})")
    log.append(f"BEST val_mse {best:.6f} baseline {base_mse:.6f} "
               f"improvement {100*(1-best/base_mse):.1f}% -> {out_pt}")
    open("data/train_congestion.log", "w").write("\n".join(log) + "\n")
    print(log[-1])


if __name__ == "__main__":
    main()
