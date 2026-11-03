"""
train_flow.py — Conditional Flow Matching policy for zone target-demand generation.

Goal (GRAND-style learned rebalancing, but with a 2024-era generative policy):
given the current zone state (agent_density + task_density, 2*D), GENERATE the
near-future per-zone task distribution (D), which the C++ scheduler uses to steer
free agents toward zones where work is about to appear.

Why Flow Matching (not SAC/TD3, not a plain regressor): the future zone demand is a
DISTRIBUTION and is often multimodal (several zones become busy at once). A regressor
collapses to the mean; a conditional flow model learns to sample the actual modes.
We train with conditional flow matching (Lipman et al. 2023): learn a velocity field
v_theta(x_t, t | cond) that transports noise x_0 ~ N(0,I) to data x_1 (the true future
demand), along straight paths x_t = (1-t) x_0 + t x_1, target velocity (x_1 - x_0).

Inference = integrate the ODE dx/dt = v_theta from noise for a few Euler steps. We
export the velocity MLP as TorchScript so the C++ scheduler (libtorch, CPU) runs the
same few-step integration each timestep over D=64 zones (cheap).

Data: the same zone logs as train_zone.py (rows = ts, agent_density(D), task_density(D)).
Label x_1 = future (t+H) task fraction. Condition = current (agent_frac, task_frac).

Usage: python -m lrr_sched.train_flow --logs 'data/zlogs/*.csv' --out data/flow.ts --H 30
"""
from __future__ import annotations

import argparse
import glob

import numpy as np
import torch
import torch.nn as nn


def load(patterns, Z, H):
    D = Z * Z
    C, X1 = [], []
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
        adens = a[:, 1:1 + D]; tdens = a[:, 1 + D:1 + 2 * D]
        an = adens / np.maximum(adens.sum(1, keepdims=True), 1)
        tn = tdens / np.maximum(tdens.sum(1, keepdims=True), 1)
        cond = np.concatenate([an, tn], axis=1)[:-H]      # (T-H, 2D)
        fut = tn[H:]                                       # (T-H, D)
        C.append(cond); X1.append(fut)
    if not C:
        raise SystemExit("no usable logs")
    return np.concatenate(C), np.concatenate(X1), files


class VelocityNet(nn.Module):
    """v(x_t, t | cond): (D + 1 + 2D) -> D. TorchScript-friendly (plain MLP)."""
    def __init__(self, D, hidden=256):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(D + 1 + 2 * D, hidden), nn.SiLU(),
            nn.Linear(hidden, hidden), nn.SiLU(),
            nn.Linear(hidden, hidden), nn.SiLU(),
            nn.Linear(hidden, D),
        )

    def forward(self, x, t, cond):
        # x:(B,D) t:(B,1) cond:(B,2D)
        return self.net(torch.cat([x, t, cond], dim=1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", nargs="+", required=True)
    ap.add_argument("--out", default="data/flow.ts")
    ap.add_argument("--Z", type=int, default=8)
    ap.add_argument("--H", type=int, default=30)
    ap.add_argument("--epochs", type=int, default=400)
    ap.add_argument("--hidden", type=int, default=256)
    ap.add_argument("--steps", type=int, default=6, help="Euler steps for eval sampling")
    args = ap.parse_args()
    Z, D = args.Z, args.Z * args.Z
    cond, x1, files = load(args.logs, Z, args.H)
    dev = "cuda" if torch.cuda.is_available() else "cpu"
    n = len(cond)
    rng = np.random.default_rng(0); idx = rng.permutation(n); k = int(0.85 * n)
    Ctr = torch.tensor(cond[idx[:k]], device=dev); X1tr = torch.tensor(x1[idx[:k]], device=dev)
    Cva = torch.tensor(cond[idx[k:]], device=dev); X1va = torch.tensor(x1[idx[k:]], device=dev)

    model = VelocityNet(D, args.hidden).to(dev)
    opt = torch.optim.AdamW(model.parameters(), lr=2e-4, weight_decay=1e-5)

    def fm_loss(C, X1):
        B = X1.shape[0]
        x0 = torch.randn_like(X1)
        t = torch.rand(B, 1, device=X1.device)
        xt = (1 - t) * x0 + t * X1
        target = X1 - x0
        v = model(xt, t, C)
        return ((v - target) ** 2).mean()

    @torch.no_grad()
    def sample(C, steps):
        B = C.shape[0]
        x = torch.randn(B, D, device=C.device)
        dt = 1.0 / steps
        for s in range(steps):
            t = torch.full((B, 1), s * dt, device=C.device)
            x = x + dt * model(x, t, C)
        # project to a valid distribution (nonneg, sum 1) like the C++ side will
        x = torch.clamp(x, min=0)
        x = x / torch.clamp(x.sum(1, keepdim=True), min=1e-6)
        return x

    # baseline: persistence (current task fraction) MSE vs future
    base = ((Cva[:, D:] - X1va) ** 2).mean().item()
    best = 1e9; log = [f"device={dev} n={n} files={len(files)} D={D} H={args.H} baseline(persist)_val_mse={base:.6f}"]
    for ep in range(args.epochs):
        model.train()
        perm = torch.randperm(len(Ctr), device=dev)
        for b in range(0, len(Ctr), 4096):
            bi = perm[b:b + 4096]
            opt.zero_grad(); loss = fm_loss(Ctr[bi], X1tr[bi]); loss.backward(); opt.step()
        if ep % 20 == 0 or ep == args.epochs - 1:
            model.eval()
            pred = sample(Cva, args.steps)
            vmse = ((pred - X1va) ** 2).mean().item()
            log.append(f"ep {ep:3d} sample_val_mse {vmse:.6f} (persist {base:.6f})")
            if vmse < best:
                best = vmse
                ms = torch.jit.script(model.cpu()); ms.save(args.out); model.to(dev)
    impr = 100 * (1 - best / base) if base else 0
    log.append(f"BEST sample_val_mse {best:.6f} vs persist {base:.6f}  improvement {impr:.1f}%  -> {args.out}  (steps={args.steps})")
    open("data/train_flow.log", "w").write("\n".join(log) + "\n")
    print(log[-1])


if __name__ == "__main__":
    main()
