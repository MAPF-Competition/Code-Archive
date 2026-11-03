#!/usr/bin/env python3
"""Local LoRR benchmark runner.

Runs Start-Kit/build/lifelong over a suite of instances, collects the summary
(tasks finished, throughput, errors) into bench/results/<tag>/<suite>/summary.csv.

Suites:
  quick   2024 test-round instances, capped steps   (fast iteration)
  main24  2024 main-round instances, official simulation times
  main23  2023 main-round instances, official simulation times
  ex26    Start-Kit 2026 example problems (native format)
  mock26  generated mock of the 2026 evaluation (bench/gen26.py; official
          maps + parameter ranges, per-instance comm time via -t)

Usage:
  python3 bench/run.py --suite quick --tag baseline
  python3 bench/run.py --suite main24 --tag mylacam --steps 1000   # cap steps
  python3 bench/run.py --suite quick --tag x --only RANDOM         # filter
"""
import argparse
import csv
import json
import os
import subprocess
import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parent.parent
# LORR_BIN pins a snapshotted binary so long paired runs are immune to
# rebuilds of Start-Kit/build/lifelong happening mid-run
BIN = Path(os.environ["LORR_BIN"]) if os.environ.get("LORR_BIN") \
    else REPO / "Start-Kit" / "build" / "lifelong"
BENCH = REPO / "Benchmarks"
RESULTS = REPO / "bench" / "results"

QUICK_STEPS = 500  # default cap for the quick suite

# pdiv20: the approved 20-instance parameter-diversity suite (design report).
# value = comm override in ms; None = use the instance's native suite.json commMs.
# All instances live at bench/mock26/<name>.json and run at steps=1000.
PDIV20 = {
    "MAZE-30": 500, "MAZE-26": None, "MAZE-13": None, "MAZE-29": None,
    "RANDOM-11": 1500, "RANDOM-12": None, "RANDOM-08": 500, "RANDOM-18": 1500,
    "RANDOM-04": 4000, "ROOM-17": 4000, "ROOM-22": None, "ROOM-23": 1500,
    "ROOM-26": 500, "WAREHOUSE-01": 500, "WAREHOUSE-02": None,
    "WAREHOUSE-23": None, "WAREHOUSE-06": 4000, "CITY-13": 1500,
    "CITY-26": 500, "CITY-10": None,
}
PDIV20_STEPS = 1000


def eval_instances(year_dir: str):
    """(name, instance_path, official_steps) for a Benchmark-Archive round dir."""
    root = BENCH / year_dir
    sim = json.loads((root / "simulation_time.json").read_text())
    out = []
    for p in sorted(root.rglob("*.2026.json")):
        name = p.name.replace(".2026.json", "")
        # simulation_time.json keys match instance file stems (e.g. RANDOM-01, I-01)
        steps = sim.get(name)
        if steps is None:  # test rounds have no simulation_time entry
            steps = QUICK_STEPS
        out.append((name, p, steps))
    return out


def suite_instances(suite: str):
    if suite == "main24":
        return eval_instances("2024 Competition/Main Round Evaluation Instances")
    if suite == "main23":
        return eval_instances("2023 Competition/Main Round Evaluation Instances")
    if suite == "quick":
        root = BENCH / "2024 Competition/Test Round Evaluation Instances"
        return [(p.name.replace(".2026.json", ""), p, QUICK_STEPS)
                for p in sorted(root.rglob("*.2026.json"))]
    if suite == "ex26":
        root = REPO / "Start-Kit" / "example_problems"
        return [(p.stem, p, QUICK_STEPS)
                for p in sorted(root.glob("*.domain/*.json"))]
    if suite == "mock26":
        root = REPO / "bench" / "mock26"
        cfg = json.loads((root / "suite.json").read_text())
        return [(n, root / f"{n}.json", c["steps"], c.get("commMs"))
                for n, c in sorted(cfg.items())]
    if suite == "pdiv20":
        # approved 20-instance param-diversity suite: mock26 maps at steps=1000,
        # comm = PDIV20 override, or the instance's native commMs when override is None
        root = REPO / "bench" / "mock26"
        cfg = json.loads((root / "suite.json").read_text())
        return [(n, root / f"{n}.json", PDIV20_STEPS,
                 override if override is not None else cfg[n].get("commMs"))
                for n, override in sorted(PDIV20.items())]
    if suite.startswith("bench") and suite[5:].isdigit():
        # fixed N-instance benchmark: the 7 official competition examples
        # + a deterministic (N-7)-instance sample of the mock26 suite,
        # seeded with N so bench50 keeps its historical sample
        n = int(suite[5:])
        ex_root = REPO / "Start-Kit" / "example_problems"
        official = [(p.stem, p, 2000)
                    for p in sorted(ex_root.glob("*.domain/*.json"))]
        root = REPO / "bench" / "mock26"
        cfg = json.loads((root / "suite.json").read_text())
        mock = [(n2, root / f"{n2}.json", c["steps"], c.get("commMs"))
                for n2, c in sorted(cfg.items())]
        import random as _r
        mock = sorted(_r.Random(n).sample(mock, n - len(official)))
        return official + mock
    sys.exit(f"unknown suite: {suite}")


def row_from_output(name: str, steps: int, out_json: Path) -> dict:
    """Rebuild a summary row from an existing output file (resume support)."""
    d = json.loads(out_json.read_text())
    tasks = d.get("numTaskFinished", 0)
    return {"instance": name, "steps": steps, "wall_s": -1,
            "teamSize": d.get("teamSize", ""), "tasks_finished": tasks,
            "throughput": round(tasks / steps, 3),
            "planner_errors": d.get("numPlannerErrors", 0),
            "schedule_errors": d.get("numScheduleErrors", 0),
            "entry_timeouts": d.get("numEntryTimeouts", 0), "error": ""}


def run_one(name: str, inst: Path, steps: int, outdir: Path, comm_ms=None,
            skip_existing=False) -> dict:
    out_json = outdir / f"{name}.json"
    log = outdir / f"{name}.log"
    if skip_existing and out_json.exists():
        try:
            return row_from_output(name, steps, out_json)
        except Exception:
            pass  # corrupt/partial output: rerun it
    cmd = [str(BIN), "-i", str(inst),
           "--simulationTime", str(steps),
           "-o", str(out_json),
           "--outputScreen", "3",        # summary only: keeps output files small
           "-d", "2"]                    # warnings+fatal logs only
    if comm_ms:
        cmd += ["-t", str(comm_ms)]      # min planner communication time
    t0 = time.time()
    with open(log, "w") as lf:
        rc = subprocess.run(cmd, stdout=lf, stderr=subprocess.STDOUT,
                            cwd=inst.parent).returncode
    wall = round(time.time() - t0, 1)
    row = {"instance": name, "steps": steps, "wall_s": wall}
    if rc != 0 or not out_json.exists():
        row.update(tasks_finished=-1, throughput=-1.0, error=f"rc={rc}")
        return row
    d = json.loads(out_json.read_text())
    tasks = d.get("numTaskFinished", 0)
    row.update(
        teamSize=d.get("teamSize", ""),
        tasks_finished=tasks,
        throughput=round(tasks / steps, 3),
        planner_errors=d.get("numPlannerErrors", 0),
        schedule_errors=d.get("numScheduleErrors", 0),
        entry_timeouts=d.get("numEntryTimeouts", 0),
        error="",
    )
    return row


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--suite", default="quick",
                    help="quick | main24 | main23 | ex26 | mock26 | pdiv20 | "
                         "bench<N> (e.g. bench25 = 7 official + 18 mock26)")
    ap.add_argument("--tag", required=True, help="run name, e.g. 'baseline' or a git-ish label")
    ap.add_argument("--steps", type=int, default=None, help="cap simulation steps for every instance")
    ap.add_argument("--only", default=None, help="substring filter on instance name")
    ap.add_argument("--sample", type=int, default=None,
                    help="deterministic random subset of N instances (seeded, so "
                         "every tag sees the same subset -> paired comparison)")
    ap.add_argument("--jobs", type=int, default=1, help="instances to run in parallel")
    ap.add_argument("--skip-existing", action="store_true",
                    help="reuse existing per-instance outputs (resume a killed run)")
    args = ap.parse_args()

    if not BIN.exists():
        sys.exit(f"binary not found: {BIN} — build the Start-Kit first")

    insts = suite_instances(args.suite)
    if args.only:
        pats = [p.strip().lower() for p in args.only.split(",") if p.strip()]
        insts = [x for x in insts if any(p in x[0].lower() for p in pats)]
    if args.sample and args.sample < len(insts):
        import random
        insts = sorted(random.Random(0).sample(insts, args.sample))
    if not insts:
        sys.exit("no instances matched")

    outdir = RESULTS / args.tag / args.suite
    outdir.mkdir(parents=True, exist_ok=True)

    fields = ["instance", "teamSize", "steps", "tasks_finished", "throughput",
              "planner_errors", "schedule_errors", "entry_timeouts", "wall_s", "error"]
    def prep(item):
        name, inst, steps = item[0], item[1], item[2]
        comm_ms = item[3] if len(item) > 3 else None
        if args.steps:
            steps = min(steps, args.steps)
        return name, inst, steps, comm_ms

    jobs = [prep(item) for item in insts]

    def work(job):
        name, inst, steps, comm_ms = job
        print(f"[{args.suite}] {name}  (steps={steps}) ...", flush=True)
        row = run_one(name, inst, steps, outdir, comm_ms, args.skip_existing)
        print(f"    {name}: tasks={row['tasks_finished']}  throughput={row['throughput']}  "
              f"wall={row['wall_s']}s {row.get('error','')}", flush=True)
        return row

    if args.jobs > 1:
        from concurrent.futures import ThreadPoolExecutor
        with ThreadPoolExecutor(max_workers=args.jobs) as ex:
            rows = list(ex.map(work, jobs))   # subprocess-bound, threads are fine
    else:
        rows = [work(j) for j in jobs]

    csv_path = outdir / "summary.csv"
    with open(csv_path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print(f"\nwrote {csv_path}")
    total = sum(r["tasks_finished"] for r in rows if r["tasks_finished"] >= 0)
    print(f"suite total tasks finished: {total}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
