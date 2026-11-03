#!/usr/bin/env python3
# Local benchmark for the SOTA scheduler candidate (Scheduler track).
# Runs default (SCHED_SOTA=default) vs sota (default behavior) on the example
# instances, parses numTaskFinished + correctness counters, and reports a macro
# proxy score (each map normalized to the best of the two variants, summed).
#
# This is a LOCAL PROXY on the public example instances only; the official score
# uses hidden instances and a global virtual-best denominator. Use it for
# relative ranking + regression/validity checks, never as an official number.
import argparse, json, os, subprocess, time
from concurrent.futures import ThreadPoolExecutor
from queue import SimpleQueue
from pathlib import Path

PHYS = 32  # physical cores; SMT sibling of core c is c+PHYS on this host

MAPS = [
    ("city",       "example_problems/city.domain/bos-example_600.json",        2),
    ("game",       "example_problems/game.domain/orz-example_1800.json",       4),
    ("iron",       "example_problems/iron_harvest.domain/iron-example_10000.json", 4),
    ("maze",       "example_problems/maze.domain/maze-example_40.json",        2),
    ("random",     "example_problems/random.domain/random-example_400.json",   3),
    ("room",       "example_problems/room.domain/room-example_150.json",       2),
    ("fulfilment", "example_problems/warehouse.domain/fulfill-example_2500.json", 4),
]


def run_one(binary, root, name, inp, mode, ticks, cores, timeout):
    out = Path(f"/tmp/sota_bench/{mode}_{name}.json")
    out.parent.mkdir(parents=True, exist_ok=True)
    cpu = ",".join(str(c) for c in cores + [c + PHYS for c in cores])
    cmd = ["taskset", "-c", cpu, str(binary), "--inputFile", str(Path(root) / inp),
           "-o", str(out), "--outputScreen", "3", "--simulationTime", str(ticks)]
    env = os.environ.copy()
    if mode == "default":
        env["SCHED_SOTA"] = "default"
    else:
        env.pop("SCHED_SOTA", None)
    t0 = time.perf_counter()
    rc, to = 0, False
    try:
        subprocess.run(cmd, env=env, cwd=root, stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, timeout=timeout)
    except subprocess.TimeoutExpired:
        rc, to = 124, True
    wall = time.perf_counter() - t0
    tasks = errs = None
    if out.exists():
        try:
            d = json.loads(out.read_text())
            tasks = d.get("numTaskFinished")
            errs = sum(int(d.get(k) or 0) for k in
                       ("numPlannerErrors", "numScheduleErrors", "numEntryTimeouts"))
        except Exception:
            pass
    return {"name": name, "mode": mode, "tasks": tasks, "errs": errs,
            "wall": round(wall, 1), "timed_out": to}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ticks", type=int, default=1000)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--timeout", type=int, default=1800)
    ap.add_argument("--maps", nargs="*", default=None, help="subset of map names")
    ap.add_argument("--modes", nargs="*", default=["default", "sota"])
    args = ap.parse_args()
    root = str(Path(__file__).resolve().parents[1])
    binary = Path(root) / "build" / "lifelong"

    maps = [m for m in MAPS if (args.maps is None or m[0] in args.maps)]
    jobs = [(name, inp, ncore, mode) for (name, inp, ncore) in maps for mode in args.modes]

    slots = SimpleQueue()
    for w in range(args.workers):
        slots.put(list(range(w * 4, w * 4 + 4)))  # 4 physical cores per slot

    results = []

    def task(job):
        name, inp, ncore, mode = job
        block = slots.get()
        try:
            return run_one(binary, root, name, inp, mode, args.ticks, block[:ncore], args.timeout)
        finally:
            slots.put(block)

    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        for r in pool.map(task, jobs):
            results.append(r)

    by = {}
    for r in results:
        by.setdefault(r["name"], {})[r["mode"]] = r
    print(f"\n=== ticks={args.ticks} ===")
    print(f"{'map':12s} {'default':>9} {'sota':>9} {'delta':>8} {'rel%':>8} {'errs(d/s)':>10}")
    macro_def = macro_sota = 0.0
    total_def = total_sota = 0
    for name, _, _ in maps:
        d = by.get(name, {}).get("default", {})
        s = by.get(name, {}).get("sota", {})
        dt, st = d.get("tasks"), s.get("tasks")
        if dt is None or st is None:
            print(f"{name:12s}  MISSING (default={dt} sota={st})")
            continue
        best = max(dt, st) or 1
        macro_def += dt / best
        macro_sota += st / best
        total_def += dt
        total_sota += st
        delta = st - dt
        rel = 100.0 * delta / dt if dt else float("inf")
        print(f"{name:12s} {dt:>9} {st:>9} {delta:>+8} {rel:>+7.1f}% "
              f"{str(d.get('errs'))+'/'+str(s.get('errs')):>10}"
              + ("  TIMEOUT" if (d.get('timed_out') or s.get('timed_out')) else ""))
    print(f"\nmacro proxy (norm to per-map best): default={macro_def:.3f}  sota={macro_sota:.3f}  "
          f"(max={len(maps)})")
    print(f"raw task totals: default={total_def}  sota={total_sota}  "
          f"delta={total_sota-total_def:+d}")
    json.dump(results, open(f"/tmp/sota_bench/summary_{args.ticks}.json", "w"), indent=2)


if __name__ == "__main__":
    main()
