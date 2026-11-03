"""
train_es.py — Evolution-Strategies trainer for per-zone attraction weights (gopt_rlw).

The C++ scheduler `gopt_rlw` reads a Z*Z float32 weight vector (LORR_ZONE_W) and
subtracts learn_gain * w[zone(task)] from the assignment cost, steering free robots
toward high-weight zones. We optimize that weight VECTOR directly against the simulator's
throughput (tasks finished) — a black-box objective — using OpenAI-ES (Gaussian
perturbations + fitness-weighted update). The simulator is non-differentiable and the
action space is small (64), so ES is a clean, parallelizable fit (48 CPU cores).

Honesty gate: we report ES weights as a contribution ONLY if they beat the no-learning
gopt baseline at a long horizon. The trainer optimizes on a TRAIN seed; we evaluate the
winner on HELD-OUT seeds separately.

Usage:
  python -m lrr_sched.train_es --domain city --inst <json> --sim 3000 \
      --iters 20 --pop 24 --sigma 0.5 --lr 0.3 --out data/zone_w_city.bin
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import tempfile
import numpy as np

REPO = "/home/jovyan/vol_1/Geonhui/aifrenz/LORR26_geonhuiiii"
BIN = f"{REPO}/build_torch/lifelong"
ENVv = dict(os.environ)
ENVv["LD_LIBRARY_PATH"] = f"/home/jovyan/miniconda3/lib:{REPO}/libtorch_abi1/libtorch/lib:" + ENVv.get("LD_LIBRARY_PATH", "")

Z = 8
D = Z * Z


def run_sim(inst, sim, seed, mode, wvec=None, conglam=0.5):
    """Run one simulation, return tasks finished (or -1 on failure)."""
    with tempfile.TemporaryDirectory() as td:
        # seeded instance (relative paths resolve from the original dir)
        d = json.load(open(inst)); d["delayConfig"]["seed"] = seed
        sib = os.path.join(os.path.dirname(inst), f"_es_{os.getpid()}_{seed}.json")
        json.dump(d, open(sib, "w"))
        out = os.path.join(td, "o.json")
        env = dict(ENVv); env["LORR_SCHED"] = mode; env["LORR_CONGLAM"] = str(conglam)
        if wvec is not None:
            wb = os.path.join(td, "w.bin"); wvec.astype(np.float32).tofile(wb)
            env["LORR_ZONE_W"] = wb
        try:
            subprocess.run([BIN, "-i", sib, "-o", out, "-s", str(sim)],
                           env=env, cwd=REPO, stdout=subprocess.DEVNULL,
                           stderr=subprocess.DEVNULL, timeout=2400)
            r = json.load(open(out))["numTaskFinished"]
        except Exception:
            r = -1
        finally:
            try: os.remove(sib)
            except OSError: pass
        return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--domain", required=True)
    ap.add_argument("--inst", required=True)
    ap.add_argument("--sim", type=int, default=3000)
    ap.add_argument("--iters", type=int, default=20)
    ap.add_argument("--pop", type=int, default=24)
    ap.add_argument("--sigma", type=float, default=0.5)
    ap.add_argument("--lr", type=float, default=0.3)
    ap.add_argument("--train_seed", type=int, default=0)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    rng = np.random.default_rng(0)
    theta = np.zeros(D, dtype=np.float64)
    log = [f"ES domain={args.domain} sim={args.sim} pop={args.pop} sigma={args.sigma} lr={args.lr}"]

    # baselines for reference (no-learn gopt, and default) on the train seed
    base_gopt = run_sim(args.inst, args.sim, args.train_seed, "gopt")
    base_def = run_sim(args.inst, args.sim, args.train_seed, "cppdefault")
    log.append(f"train-seed baselines: default={base_def}  gopt(no-learn)={base_gopt}")

    from concurrent.futures import ThreadPoolExecutor
    best_theta = theta.copy(); best_fit = base_gopt
    for it in range(args.iters):
        eps = rng.standard_normal((args.pop, D))
        cands = [theta + args.sigma * eps[i] for i in range(args.pop)]
        with ThreadPoolExecutor(max_workers=14) as ex:
            fits = list(ex.map(lambda w: run_sim(args.inst, args.sim, args.train_seed,
                                                 "gopt_rlw", wvec=w), cands))
        fits = np.array([f if f >= 0 else 0 for f in fits], dtype=np.float64)
        # fitness-weighted update (standardized advantages)
        A = (fits - fits.mean()) / (fits.std() + 1e-8)
        grad = (eps.T @ A) / args.pop
        theta = theta + args.lr / args.sigma * grad
        # evaluate current mean theta
        cur = run_sim(args.inst, args.sim, args.train_seed, "gopt_rlw", wvec=theta)
        if cur > best_fit:
            best_fit = cur; best_theta = theta.copy()
        log.append(f"iter {it:2d}  pop[min/mean/max]={fits.min():.0f}/{fits.mean():.0f}/{fits.max():.0f}  meanθ={cur}  best={best_fit}")
        open(f"data/es_{args.domain}.log", "w").write("\n".join(log) + "\n")

    best_theta.astype(np.float32).tofile(args.out)
    log.append(f"DONE best_fit={best_fit} (gopt baseline {base_gopt}, default {base_def}) -> {args.out}")
    open(f"data/es_{args.domain}.log", "w").write("\n".join(log) + "\n")
    print(log[-1])


if __name__ == "__main__":
    main()
