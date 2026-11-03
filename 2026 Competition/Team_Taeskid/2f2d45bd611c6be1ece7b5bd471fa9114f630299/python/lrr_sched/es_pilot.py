"""
es_pilot.py — fast ES pilot: can static per-zone weights in the GUIDED LNS path
(mode gopt_guided_w) beat plain gopt_guided on a target instance?

This is the honest test of "does learned per-zone steering help" with the right
baseline (guided, our best), unlike train_es.py which optimized the weaker matching
path (gopt_rlw). Weights are ES-optimized directly against throughput. If the best
weight vector cannot beat the all-zero baseline (= guided) by a clear margin, per-zone
steering is insufficient and a richer guidance-graph representation would be needed.

Usage:
  python -m lrr_sched.es_pilot --inst <json> --sim 1500 --iters 6 --pop 12 \
      --sigma 0.5 --lr 0.3 --workers 6 --out data/zw_orz.bin
"""
from __future__ import annotations
import argparse, json, os, subprocess, tempfile
import numpy as np
from concurrent.futures import ThreadPoolExecutor

REPO = "/home/jovyan/vol_1/Geonhui/aifrenz/LORR26_geonhuiiii"
BIN = f"{REPO}/build/lifelong"
ENVv = dict(os.environ)
ENVv["LD_LIBRARY_PATH"] = "/home/jovyan/miniconda3/lib:" + ENVv.get("LD_LIBRARY_PATH", "")
Z = 8
D = Z * Z


def run_sim(inst, sim, seed, mode, wvec=None):
    with tempfile.TemporaryDirectory() as td:
        d = json.load(open(inst))
        if "delayConfig" in d and isinstance(d["delayConfig"], dict):
            d["delayConfig"]["seed"] = seed
        sib = os.path.join(os.path.dirname(inst), f"_esp_{os.getpid()}_{seed}_{np.random.randint(1<<30)}.json")
        json.dump(d, open(sib, "w"))
        out = os.path.join(td, "o.json")
        env = dict(ENVv); env["LORR_SCHED"] = mode; env["LORR_NO_CORRIDOR"] = "1"
        if wvec is not None:
            wb = os.path.join(td, "w.bin"); wvec.astype(np.float32).tofile(wb)
            env["LORR_ZONE_W"] = wb
        try:
            subprocess.run([BIN, "-i", sib, "-o", out, "-s", str(sim), "-t", "1000"],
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
    ap.add_argument("--inst", required=True)
    ap.add_argument("--sim", type=int, default=1500)
    ap.add_argument("--iters", type=int, default=6)
    ap.add_argument("--pop", type=int, default=12)
    ap.add_argument("--sigma", type=float, default=0.5)
    ap.add_argument("--lr", type=float, default=0.3)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--out", required=True)
    ap.add_argument("--log", default="data/es_pilot.log")
    args = ap.parse_args()
    rng = np.random.default_rng(0)
    theta = np.zeros(D)
    log = [f"ES-pilot inst={os.path.basename(args.inst)} sim={args.sim} pop={args.pop} sigma={args.sigma} lr={args.lr}"]

    # baselines (3-run mean) for an honest reference
    g3 = [run_sim(args.inst, args.sim, args.seed, "gopt_guided") for _ in range(3)]
    base = float(np.mean([x for x in g3 if x >= 0]))
    log.append(f"baseline gopt_guided (3-run): {g3} mean={base:.1f}")
    open(args.log, "w").write("\n".join(log) + "\n")

    best_theta = theta.copy(); best_fit = base
    for it in range(args.iters):
        eps = rng.standard_normal((args.pop, D))
        cands = [theta + args.sigma * eps[i] for i in range(args.pop)]
        with ThreadPoolExecutor(max_workers=args.workers) as ex:
            fits = list(ex.map(lambda w: run_sim(args.inst, args.sim, args.seed, "gopt_guided_w", wvec=w), cands))
        fits = np.array([f if f >= 0 else 0 for f in fits], dtype=np.float64)
        A = (fits - fits.mean()) / (fits.std() + 1e-8)
        theta = theta + args.lr / args.sigma * (eps.T @ A) / args.pop
        cur = float(np.mean([run_sim(args.inst, args.sim, args.seed, "gopt_guided_w", wvec=theta) for _ in range(2)]))
        if cur > best_fit:
            best_fit = cur; best_theta = theta.copy()
        log.append(f"iter {it:2d} pop[min/mean/max]={fits.min():.0f}/{fits.mean():.0f}/{fits.max():.0f} meanθ(2run)={cur:.1f} best={best_fit:.1f}")
        open(args.log, "w").write("\n".join(log) + "\n")

    best_theta.astype(np.float32).tofile(args.out)
    verdict = "BEATS guided" if best_fit > base * 1.03 else ("~= guided" if best_fit >= base * 0.99 else "WORSE")
    log.append(f"DONE best={best_fit:.1f} baseline={base:.1f} ({100*(best_fit-base)/base:+.1f}%) -> {verdict}; saved {args.out}")
    open(args.log, "w").write("\n".join(log) + "\n")
    print(log[-1])


if __name__ == "__main__":
    main()
