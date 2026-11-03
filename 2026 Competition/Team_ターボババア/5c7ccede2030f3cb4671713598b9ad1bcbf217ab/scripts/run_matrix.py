#!/usr/bin/env python3
"""Run a benchmark matrix: binary x instances x repeats, in parallel.

Usage:
  run_matrix.py --binary build/lifelong --tag base \
      --instances bench/list_quick.txt --reps 3 [--jobs 6] [--outdir out]

Instance list file: one entry per line:  <path/to/instance.json> <simTicks> [extra flags...]
Lines starting with # are skipped. Results land in <outdir>/<tag>/<instname>_r<rep>.json
A summary CSV is written to <outdir>/<tag>/summary.csv
"""
import argparse
import concurrent.futures as cf
import csv
import os
import subprocess
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze_output import analyze  # noqa: E402


def run_one(binary, inst_path, sim, extra, outjson, screen):
    cmd = [binary, "-i", inst_path, "-o", outjson, "-s", str(sim), "-c", str(screen), "-l", "/dev/null"] + extra
    t0 = time.time()
    r = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    wall = time.time() - t0
    if r.returncode != 0 or not os.path.exists(outjson):
        return {"file": outjson, "tasks": -1, "error": f"exit={r.returncode}", "wall_s": round(wall, 1)}
    m = analyze(outjson)
    m["wall_s"] = round(wall, 1)
    return m


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--instances", required=True)
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--jobs", type=int, default=6)
    ap.add_argument("--outdir", default="out")
    ap.add_argument("--screen", type=int, default=2, help="outputScreen: 2=with paths (metrics), 3=summary only (fast)")
    args = ap.parse_args()

    outdir = os.path.join(args.outdir, args.tag)
    os.makedirs(outdir, exist_ok=True)
    binary = os.path.abspath(args.binary)

    jobs = []
    with open(args.instances) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            parts = line.split()
            inst, sim, extra = parts[0], int(parts[1]), parts[2:]
            name = os.path.splitext(os.path.basename(inst))[0]
            for rep in range(args.reps):
                outjson = os.path.join(outdir, f"{name}_r{rep}.json")
                jobs.append((inst, sim, extra, outjson, name, rep))

    results = []
    with cf.ThreadPoolExecutor(max_workers=args.jobs) as ex:
        futs = {ex.submit(run_one, binary, i, s, e, oj, args.screen): (n, r) for i, s, e, oj, n, r in jobs}
        for fut in cf.as_completed(futs):
            name, rep = futs[fut]
            m = fut.result()
            m["instance"], m["rep"] = name, rep
            results.append(m)
            print(f"[{name} r{rep}] tasks={m.get('tasks')} excess_wait={m.get('excess_wait','-')} "
                  f"perr={m.get('planner_errors','-')} wall={m.get('wall_s')}s", flush=True)

    results.sort(key=lambda m: (m["instance"], m["rep"]))
    keys = ["instance", "rep", "tasks", "excess_wait", "wait_ticks", "own_delay_ticks",
            "idle_ratio", "planner_errors", "schedule_errors", "entry_timeouts", "makespan", "wall_s", "file"]
    with open(os.path.join(outdir, "summary.csv"), "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(results)
    print(f"\nsummary: {os.path.join(outdir, 'summary.csv')}")


if __name__ == "__main__":
    main()
