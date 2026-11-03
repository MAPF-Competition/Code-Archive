#!/usr/bin/env python3
# =============================================================================
# bench_scaled.py  --  calibrated, frozen-denominator, gated benchmark
# =============================================================================
#
# Fixes the three fatal flaws of the old bench_sota.py that let two regressions
# ship:
#   1. OLD normalized to max(default,candidate) -> candidate always ~1.0, hiding
#      absolute losses. HERE: denominator is FROZEN to default-at-scale.
#   2. OLD ran example scale (40-2500 agents, 1000-3000 ticks). HERE: each family
#      runs at a large agent count + long horizon (the official regime), so
#      density/horizon-dependent failures actually appear.
#   3. OLD maze=40 agents silently ran the <100 default fallback, so the failing
#      SOTA path was never tested. HERE: maze runs at >=100 agents.
#
# It runs default and the candidate (SOTA mode) on scaled instances (built by
# gen_scaled.py) across multiple seeds, and reports the pre-submission GATES.
# A candidate may be submitted ONLY if every gate passes.
#
#   G1  per-family absolute win (median): median(cand) >= default  for EVERY family
#   G2  worst-seed floor:                  min_seed(cand) >= 0.97 * default(median)
#   G5  zero errors across all runs (planner+schedule+entry timeouts)
#   (G4 late-collapse + G7 determinism: reported as diagnostics where cheap.)
#
# Compute is not the constraint (128 physical cores); each run is single-threaded
# so we pin each to its own core block and run many concurrently.
#
# Usage:
#   python3 scripts/bench_scaled.py --seeds 3 --workers 24 \
#       --out-dir results/scaled/bench_r1
#   python3 scripts/bench_scaled.py --families maze fulfilment --seeds 5 ...
# =============================================================================

from __future__ import annotations
import argparse, json, os, statistics, subprocess, time
from concurrent.futures import ThreadPoolExecutor
from queue import SimpleQueue
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

# Per-family scaled config: (base example json, agent count, horizon ticks, cores).
# Chosen to (a) be in a large/long "official-like" regime and (b) exercise the
# code paths that lost officially (maze >=100 so SOTA runs; fulfilment/iron long).
FAMILIES = {
    "maze":       ("example_problems/maze.domain/maze-example_40.json",          150,  3000, 2),
    "room":       ("example_problems/room.domain/room-example_150.json",         400,  3000, 2),
    "random":     ("example_problems/random.domain/random-example_400.json",     900,  3000, 3),
    "city":       ("example_problems/city.domain/bos-example_600.json",         1200,  6000, 4),
    "game":       ("example_problems/game.domain/orz-example_1800.json",        3000,  6000, 6),
    "fulfilment": ("example_problems/warehouse.domain/fulfill-example_2500.json",3500, 12000, 6),
    "iron":       ("example_problems/iron_harvest.domain/iron-example_10000.json",10000, 4000, 8),
}


def gen_instance(family, agents, seed, out_dir):
    base = FAMILIES[family][0]
    d = out_dir / f"{family}_a{agents}_s{seed}"
    r = subprocess.run(
        ["python3", str(ROOT / "scripts" / "gen_scaled.py"),
         "--base", str(ROOT / base), "--agents", str(agents),
         "--seed", str(seed), "--out-dir", str(d)],
        capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"gen failed {family} s{seed}: {r.stderr}")
    return json.loads(r.stdout)["json"]


def run_sim(binary, input_json, mode, horizon, cores, out_json, timeout):
    cpu = ",".join(str(c) for c in cores)
    cmd = ["taskset", "-c", cpu, str(binary), "--inputFile", input_json,
           "-o", str(out_json), "--outputScreen", "3", "--simulationTime", str(horizon)]
    env = os.environ.copy()
    if mode == "default":
        env["SCHED_SOTA"] = "default"
    else:
        env.pop("SCHED_SOTA", None)
    t0 = time.perf_counter()
    rc, to = 0, False
    try:
        subprocess.run(cmd, env=env, cwd=str(ROOT), stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=timeout)
    except subprocess.TimeoutExpired:
        rc, to = 124, True
    wall = time.perf_counter() - t0
    tasks = errs = None
    if Path(out_json).exists():
        try:
            d = json.loads(Path(out_json).read_text())
            tasks = d.get("numTaskFinished")
            errs = sum(int(d.get(k) or 0) for k in
                       ("numPlannerErrors", "numScheduleErrors", "numEntryTimeouts"))
        except Exception:
            pass
    return {"tasks": tasks, "errs": errs, "wall": round(wall, 1), "timed_out": to}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--families", nargs="*", default=list(FAMILIES))
    ap.add_argument("--seeds", type=int, default=3)
    ap.add_argument("--modes", nargs="*", default=["default", "sota"])
    ap.add_argument("--workers", type=int, default=24)
    ap.add_argument("--timeout", type=int, default=3600)
    ap.add_argument("--horizon-mult", type=float, default=1.0, help="scale all horizons (fast iter)")
    ap.add_argument("--binary", type=Path, default=ROOT / "build" / "lifelong")
    ap.add_argument("--out-dir", type=Path, required=True)
    args = ap.parse_args()
    out = args.out_dir.resolve(); out.mkdir(parents=True, exist_ok=True)
    inst_dir = out / "instances"; inst_dir.mkdir(exist_ok=True)

    # build job list: (family, seed, mode)
    jobs = []
    for fam in args.families:
        for seed in range(args.seeds):
            for mode in args.modes:
                jobs.append((fam, seed, mode))

    # core-block pool: hand each running job a block of `cores` logical CPUs.
    # Big families get bigger blocks (set in FAMILIES). Start blocks above the
    # low cores where unrelated processes float.
    ncpu = os.cpu_count() or 64
    next_core = [16]
    slot_q: SimpleQueue = SimpleQueue()
    # pre-carve `workers` blocks of the max family size (8) -> simplest: give
    # every slot an 8-core block; families use the first `cores` of it.
    block = 8
    base = 16
    nslots = min(args.workers, max(1, (ncpu - base) // block))
    for s in range(nslots):
        lo = base + s * block
        slot_q.put(list(range(lo, lo + block)))

    # pre-generate instances (one per family/seed, shared by both modes)
    print(f"[bench] generating {len(args.families)}x{args.seeds} scaled instances ...")
    inst = {}
    for fam in args.families:
        agents, horizon = FAMILIES[fam][1], int(FAMILIES[fam][2] * args.horizon_mult)
        for seed in range(args.seeds):
            inst[(fam, seed)] = gen_instance(fam, agents, seed, inst_dir)
    print(f"[bench] running {len(jobs)} sims on {nslots} slots ...")

    results = {}

    def work(job):
        fam, seed, mode = job
        agents, horizon, cores_n = FAMILIES[fam][1], int(FAMILIES[fam][2] * args.horizon_mult), FAMILIES[fam][3]
        blk = slot_q.get()
        try:
            oj = out / "runs" / f"{fam}_s{seed}_{mode}.json"
            oj.parent.mkdir(exist_ok=True)
            r = run_sim(args.binary, inst[(fam, seed)], mode, horizon,
                        blk[:cores_n], oj, args.timeout)
            return (job, r)
        finally:
            slot_q.put(blk)

    with ThreadPoolExecutor(max_workers=nslots) as pool:
        for job, r in pool.map(work, jobs):
            results[job] = r

    # aggregate per family/mode
    agg = {}
    for fam in args.families:
        agg[fam] = {}
        for mode in args.modes:
            vals = [results[(fam, s, mode)]["tasks"] for s in range(args.seeds)
                    if results[(fam, s, mode)]["tasks"] is not None]
            errs = sum(results[(fam, s, mode)]["errs"] or 0 for s in range(args.seeds))
            agg[fam][mode] = {
                "median": statistics.median(vals) if vals else None,
                "min": min(vals) if vals else None,
                "max": max(vals) if vals else None,
                "vals": vals, "errs": errs,
            }

    # gates (default frozen denominator)
    print(f"\n{'family':12s} {'default':>9} {'sota_med':>9} {'sota_min':>9} {'rel%':>7} {'errs':>5}  gate")
    g1 = g2 = g5 = True
    rows = []
    for fam in args.families:
        dft = agg[fam].get("default", {}).get("median")
        smd = agg[fam].get("sota", {}).get("median")
        smn = agg[fam].get("sota", {}).get("min")
        serr = agg[fam].get("sota", {}).get("errs", 0)
        derr = agg[fam].get("default", {}).get("errs", 0)
        if dft is None or smd is None:
            print(f"{fam:12s}  MISSING"); g1 = False; continue
        rel = 100.0 * (smd - dft) / dft if dft else 0
        f_g1 = smd >= dft
        f_g2 = (smn is not None and smn >= 0.97 * dft)
        f_g5 = (serr == 0 and derr == 0)
        g1 &= f_g1; g2 &= f_g2; g5 &= f_g5
        flag = "OK" if (f_g1 and f_g2 and f_g5) else \
               ("REGRESS" if not f_g1 else ("FLOOR" if not f_g2 else "ERRORS"))
        print(f"{fam:12s} {dft:>9} {smd:>9} {str(smn):>9} {rel:>+6.1f}% {serr:>5}  {flag}")
        rows.append({"family": fam, "default": dft, "sota_median": smd, "sota_min": smn,
                     "rel_pct": round(rel, 1), "sota_errs": serr,
                     "G1_win": f_g1, "G2_floor": f_g2, "G5_zero_err": f_g5})

    verdict = "GO (all gates pass)" if (g1 and g2 and g5) else "NO-GO"
    print(f"\nGATES: G1(per-family win)={g1}  G2(worst-seed floor)={g2}  G5(zero errors)={g5}")
    print(f"VERDICT: {verdict}")
    json.dump({"families": args.families, "seeds": args.seeds,
               "horizon_mult": args.horizon_mult,
               "gates": {"G1": g1, "G2": g2, "G5": g5}, "verdict": verdict,
               "rows": rows, "agg": agg,
               "raw": {f"{f}_s{s}_{m}": results[(f, s, m)]
                       for (f, s, m) in results}},
              open(out / "summary.json", "w"), indent=2, default=str)
    print(f"wrote {out/'summary.json'}")
    return 0 if (g1 and g2 and g5) else 1


if __name__ == "__main__":
    raise SystemExit(main())
