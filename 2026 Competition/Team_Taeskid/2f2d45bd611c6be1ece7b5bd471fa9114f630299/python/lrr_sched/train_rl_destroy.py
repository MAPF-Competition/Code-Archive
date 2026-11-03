"""
train_rl_destroy.py — Evolution-Strategies trainer for a STATE-CONDITIONED destroy policy.

This is the "proper" learning attempt, fixing the flaws of the earlier static per-zone
weight search (train_es.py): (1) the policy is STATE-CONDITIONED — a small shared MLP that
reads each zone's LIVE features (agent occupancy, free-robot frac, free-task frac, mean
assignment regret) every scheduling call; (2) it targets the DESTROY operator of the LNS —
the actual leverage point — not a cost bias; (3) the reward is THROUGHPUT directly, so the
policy may learn throughput-improving reassignments a pure distance-minimiser cannot; (4) we
train across MULTIPLE seeds (and optionally maps) to avoid the single-seed overfit of before.

Architecture (must match gopt_scheduler.cpp GNET_IN=4, GNET_H=8):
    x[4] -> Linear(4,8) -> tanh -> Linear(8,1) = score; exp(score) multiplies regret in the
    destroy tournament. The same ~49 weights apply to every zone (permutation-equivariant),
    so the policy is tiny (ES-friendly) and independent of map size / zone count. net==0
    reduces exactly to the hand-tuned guided heuristic, so gopt_guided is the honest baseline.

Honesty gate: report the learned policy as a contribution ONLY if it beats gopt_guided
(no-learning) on HELD-OUT seeds. The trainer optimizes on train seeds; evaluate separately.

Usage:
  python -m lrr_sched.train_rl_destroy --inst <json> --sim 2500 \
      --iters 25 --pop 24 --sigma 0.1 --lr 0.05 --train_seeds 0,1,2 --out data/gnet_game.bin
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

IN, H = 5, 8                    # 5th input = demand-TREND (EMA) feature for learned anticipation
D = H * IN + H + H + 1          # 40 + 8 + 8 + 1 = 57 params, layout matches C++ gnet_forward


def run_sim(inst, sim, seed, mode, netvec=None):
    """Run one simulation, return tasks finished (or -1 on failure)."""
    with tempfile.TemporaryDirectory(dir=f"{REPO}/data/tmp") as td:
        d = json.load(open(inst)); d["delayConfig"]["seed"] = seed
        sib = os.path.join(os.path.dirname(inst), f"_rl_{os.getpid()}_{seed}_{np.random.randint(1<<30)}.json")
        json.dump(d, open(sib, "w"))
        out = os.path.join(td, "o.json")
        env = dict(ENVv); env["LORR_SCHED"] = mode
        if netvec is not None:
            nb = os.path.join(td, "n.bin"); netvec.astype(np.float32).tofile(nb)
            env["LORR_GUIDED_NET"] = nb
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


def fitness(inst, sim, seeds, netvec, mode="gopt_guided_rl"):
    """Mean throughput across train seeds (failures count as 0)."""
    vals = [run_sim(inst, sim, s, mode, netvec) for s in seeds]
    vals = [v if v >= 0 else 0 for v in vals]
    return float(np.mean(vals))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--inst", required=True)
    ap.add_argument("--sim", type=int, default=2500)
    ap.add_argument("--iters", type=int, default=25)
    ap.add_argument("--pop", type=int, default=24)
    ap.add_argument("--sigma", type=float, default=0.1)
    ap.add_argument("--lr", type=float, default=0.05)
    ap.add_argument("--train_seeds", default="0,1,2")
    ap.add_argument("--workers", type=int, default=12)
    ap.add_argument("--tag", default="game")
    ap.add_argument("--mode", default="gopt_guided_rl")   # or gopt_shape_rl (learned cost-shaping)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    seeds = [int(s) for s in args.train_seeds.split(",")]
    rng = np.random.default_rng(0)
    theta = np.zeros(D, dtype=np.float64)            # net==0 == guided heuristic baseline
    logp = f"{REPO}/data/rl_{args.tag}.log"
    log = [f"RL-destroy inst={os.path.basename(args.inst)} sim={args.sim} pop={args.pop} "
           f"sigma={args.sigma} lr={args.lr} seeds={seeds} D={D}"]

    # reference baselines on the train seeds (same planner): guided (== net 0) and random-destroy sota
    base_guided = fitness(args.inst, args.sim, seeds, theta, args.mode)   # zero net == guided
    base_sota = float(np.mean([max(0, run_sim(args.inst, args.sim, s, "gopt_sota")) for s in seeds]))
    log.append(f"train baselines: gopt_sota(random)={base_sota:.0f}  gopt_guided(net=0)={base_guided:.0f}")
    open(logp, "w").write("\n".join(log) + "\n")

    from concurrent.futures import ThreadPoolExecutor
    best_theta = theta.copy(); best_fit = base_guided
    for it in range(args.iters):
        eps = rng.standard_normal((args.pop, D))
        cands = [theta + args.sigma * eps[i] for i in range(args.pop)]
        with ThreadPoolExecutor(max_workers=args.workers) as ex:
            fits = list(ex.map(lambda w: fitness(args.inst, args.sim, seeds, w, args.mode), cands))
        fits = np.array(fits, dtype=np.float64)
        A = (fits - fits.mean()) / (fits.std() + 1e-8)        # standardized advantages
        grad = (eps.T @ A) / args.pop
        theta = theta + args.lr / args.sigma * grad
        cur = fitness(args.inst, args.sim, seeds, theta, args.mode)
        if cur > best_fit:
            best_fit = cur; best_theta = theta.copy()
            best_theta.astype(np.float32).tofile(args.out)
        log.append(f"iter {it:2d}  pop[min/mean/max]={fits.min():.0f}/{fits.mean():.0f}/{fits.max():.0f}"
                   f"  meanθ={cur:.0f}  best={best_fit:.0f}")
        open(logp, "w").write("\n".join(log) + "\n")

    best_theta.astype(np.float32).tofile(args.out)
    log.append(f"DONE best={best_fit:.0f} (guided {base_guided:.0f}, sota {base_sota:.0f}) "
               f"-> {args.out}  gain_vs_guided={100*(best_fit/max(1,base_guided)-1):.2f}%")
    open(logp, "w").write("\n".join(log) + "\n")
    print(log[-1])


if __name__ == "__main__":
    main()
