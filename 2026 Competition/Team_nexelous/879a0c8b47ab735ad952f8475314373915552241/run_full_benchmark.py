#! /usr/bin/env python3
"""Comprehensive local benchmark suite for LORR26.
Tests all domains, runs multiple times, saves baselines, compares results.

Usage:
    python3 run_full_benchmark.py                # Full test
    python3 run_full_benchmark.py --quick         # 3 fastest problems
    python3 run_full_benchmark.py --runs 3        # 3 runs, median
    python3 run_full_benchmark.py --save-baseline  # Save for later comparison
    python3 run_full_benchmark.py --compare baseline  # Diff vs saved baseline
"""

import subprocess, json, os, sys, glob, time, shutil, argparse, statistics
from datetime import datetime

BUILD_DIR = os.path.dirname(os.path.abspath(__file__))
BINARY = os.path.join(BUILD_DIR, "build", "lifelong")
EXAMPLE_DIR = os.path.join(BUILD_DIR, "example_problems")
OUTPUT_DIR = os.path.join(BUILD_DIR, "benchmark_results")
os.makedirs(OUTPUT_DIR, exist_ok=True)

# Problems: (name, json_path, sim_time)
FULL_PROBLEMS = [
    ("random-400", "random.domain/random-example_400.json", 1000),
    ("room-150", "room.domain/room-example_150.json", 1000),
    ("maze-40", "maze.domain/maze-example_40.json", 1000),
    ("city-600", "city.domain/bos-example_600.json", 2000),
    ("game-1800", "game.domain/orz-example_1800.json", 2000),
    ("iron-50", "iron_harvest.domain/orz-example_50.json", 1000),
]

QUICK_PROBLEMS = [
    ("random-400", "random.domain/random-example_400.json", 200),
    ("room-150", "room.domain/room-example_150.json", 200),
    ("maze-40", "maze.domain/maze-example_40.json", 200),
]


def resolve_path(json_path):
    """Find the JSON input file."""
    if os.path.isabs(json_path):
        return json_path
    p = os.path.join(EXAMPLE_DIR, json_path)
    if os.path.exists(p):
        return p
    return os.path.join(BUILD_DIR, json_path)


def run_problem(name, json_path, sim_time, runs=1):
    """Run a problem 1+ times and return metrics."""
    full_path = resolve_path(json_path)
    if not os.path.exists(full_path):
        return {"name": name, "status": "NOFILE", "runs": [], "tasks": -1}

    results = []
    for r in range(runs):
        tag = f"{name}_{r}" if runs > 1 else name
        output_file = os.path.join(OUTPUT_DIR, f"{tag}.json")
        timeout_sec = int(sim_time * 0.6 + 120)

        cmd = [
            "/usr/bin/time",
            "-v",
            BINARY,
            "-i",
            full_path,
            "-o",
            output_file,
            "--simulationTime",
            str(sim_time),
        ]

        start = time.time()
        try:
            proc = subprocess.run(
                cmd, capture_output=True, text=True, timeout=timeout_sec
            )
            elapsed = time.time() - start
        except subprocess.TimeoutExpired:
            results.append(
                {
                    "status": "TIMEOUT",
                    "elapsed": timeout_sec,
                    "tasks": -1,
                    "pe": -1,
                    "se": -1,
                    "to": -1,
                    "rss_kb": -1,
                }
            )
            continue

        if proc.returncode != 0 and not proc.stderr:
            results.append(
                {
                    "status": "CRASH",
                    "elapsed": elapsed,
                    "tasks": -1,
                    "pe": -1,
                    "se": -1,
                    "to": -1,
                    "rss_kb": -1,
                }
            )
            continue

        # Parse RSS from time -v output
        rss_kb = -1
        for line in proc.stderr.split("\n"):
            if "Maximum resident" in line:
                try:
                    rss_kb = int(line.split()[-1])
                except:
                    pass

        if not os.path.exists(output_file):
            results.append(
                {
                    "status": "NOOUTPUT",
                    "elapsed": elapsed,
                    "tasks": -1,
                    "pe": -1,
                    "se": -1,
                    "to": -1,
                    "rss_kb": rss_kb,
                }
            )
            continue

        with open(output_file) as f:
            d = json.load(f)

        results.append(
            {
                "status": "OK",
                "elapsed": round(elapsed, 2),
                "tasks": d.get("numTaskFinished", -1),
                "pe": d.get("numPlannerErrors", -1),
                "se": d.get("numScheduleErrors", -1),
                "to": d.get("numEntryTimeouts", -1),
                "makespan": d.get("makespan", -1),
                "rss_kb": rss_kb,
                "planner_times": d.get("plannerTimes", []),
            }
        )

    # Aggregate: median of all OK runs
    ok_runs = [r for r in results if r["status"] == "OK"]
    if not ok_runs:
        return {
            "name": name,
            "status": results[0]["status"],
            "runs": results,
            "tasks": -1,
            "pe": -1,
            "se": -1,
            "to": -1,
            "rss_kb": -1,
            "makespan": -1,
            "elapsed": -1,
            "planner_avg_ms": -1,
        }

    def median_of(key):
        vals = sorted([r[key] for r in ok_runs])
        return statistics.median(vals)

    # Compute average planner time across runs
    plan_times = []
    for r in ok_runs:
        plan_times.extend(r.get("planner_times", []))
    avg_plan = round(statistics.mean(plan_times), 1) if plan_times else -1

    return {
        "name": name,
        "status": "OK",
        "runs": ok_runs,
        "tasks": int(median_of("tasks")),
        "pe": int(median_of("pe")),
        "se": int(median_of("se")),
        "to": int(median_of("to")),
        "rss_kb": int(median_of("rss_kb")),
        "makespan": int(median_of("makespan")),
        "elapsed": round(median_of("elapsed"), 2),
        "num_runs": len(ok_runs),
        "planner_avg_ms": round(
            statistics.mean([t for r in ok_runs for t in r.get("planner_times", [])]), 1
        )
        if plan_times
        else -1,
        "planner_calls": len(plan_times) if plan_times else -1,
    }


def print_header(title):
    print(f"\n{'=' * 90}")
    print(f"  {title}")
    print(f"{'=' * 90}")
    print(
        f"{'Problem':<22} {'Status':<8} {'Tasks':<7} {'PE':<5} {'SE':<5} {'TO':<5} "
        f"{'Wall':<8} {'PlanAvg':<8} {'PlanCalls':<10} {'RSS(MB)':<9} {'Runs':<5}"
    )
    print(f"{'-' * 90}")


def print_result(r):
    s = r.get("status", "?")
    t = r.get("tasks", -1)
    pa = r.get("planner_avg_ms", -1)
    pc = r.get("planner_calls", -1)
    rss = r.get("rss_kb", -1)
    rss_mb = round(rss / 1024, 1) if rss > 0 else "?"
    n = r.get("num_runs", 1)
    print(
        f"{r['name']:<22} {s:<8} {str(t):<7} {str(r.get('pe', '?')):<5} "
        f"{str(r.get('se', '?')):<5} {str(r.get('to', '?')):<5} "
        f"{r.get('elapsed', '?'):<8} {str(pa):<8} {str(pc):<10} {str(rss_mb):<9} {n:<5}"
    )


def save_baseline(results, label="baseline"):
    path = os.path.join(
        OUTPUT_DIR, f"{label}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
    )
    with open(path, "w") as f:
        json.dump(
            {
                "label": label,
                "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                "results": [r for r in results if r.get("tasks", -1) >= 0],
            },
            f,
            indent=2,
        )
    print(f"\n  Baseline saved to {path}")
    return path


def load_baseline(path):
    with open(path) as f:
        return json.load(f)


def compare_results(new_results, baseline, label_new="Current", label_old="Baseline"):
    bmap = {r["name"]: r for r in baseline["results"]}
    print(f"\n{'=' * 90}")
    print(f"  COMPARISON: {label_old} vs {label_new}")
    print(f"{'=' * 90}")
    print(
        f"{'Problem':<22} {'OldTasks':<9} {'NewTasks':<9} {'ΔTasks':<8} "
        f"{'OldPE':<7} {'NewPE':<7} {'OldWall':<8} {'NewWall':<8}"
    )
    print(f"{'-' * 90}")

    totals = {"old_t": 0, "new_t": 0, "old_pe": 0, "new_pe": 0}
    all_names = sorted(set(list(bmap.keys()) + [r["name"] for r in new_results]))
    nprog = 0

    for name in all_names:
        old = bmap.get(name, {})
        new = next((r for r in new_results if r["name"] == name), {})
        ot = old.get("tasks", -1)
        nt = new.get("tasks", -1)
        diff = (nt - ot) if ot >= 0 and nt >= 0 else "?"
        old_pe = old.get("pe", -1)
        new_pe = new.get("pe", -1)
        ow = old.get("elapsed", -1)
        nw = new.get("elapsed", -1)

        # Mark regressions
        marker = ""
        if isinstance(ot, int) and isinstance(nt, int) and nt < ot * 0.8:
            marker = " ⚠ REGRESSION"
            nprog += 1
        elif isinstance(ot, int) and isinstance(nt, int) and nt > ot:
            marker = " ✓"

        ot_str = str(ot) if ot >= 0 else "?"
        nt_str = str(nt) if nt >= 0 else "?"
        print(
            f"{name:<22} {ot_str:<9} {nt_str:<9} {str(diff):<8} "
            f"{str(old_pe):<7} {str(new_pe):<7} "
            f"{str(ow) + 's' if isinstance(ow, float) else ow:<8} "
            f"{str(nw) + 's' if isinstance(nw, float) else nw:<8}{marker}"
        )

        if isinstance(ot, int):
            totals["old_t"] += max(0, ot)
        if isinstance(nt, int):
            totals["new_t"] += max(0, nt)
        if isinstance(old_pe, int):
            totals["old_pe"] += max(0, old_pe)
        if isinstance(new_pe, int):
            totals["new_pe"] += max(0, new_pe)

    print(f"{'-' * 90}")
    print(
        f"{'TOTAL':<22} {totals['old_t']:<9} {totals['new_t']:<9} "
        f"{(totals['new_t'] - totals['old_t']):<8} "
        f"{totals['old_pe']:<7} {totals['new_pe']:<7}"
    )
    if nprog > 0:
        print(f"\n  ⚠ {nprog} regression(s) detected (task drop >20%)")
    else:
        print(f"\n  No regressions detected ✓")


def main():
    parser = argparse.ArgumentParser(description="LORR26 Full Benchmark Suite")
    parser.add_argument(
        "--quick", action="store_true", help="Quick test (3 fastest problems)"
    )
    parser.add_argument(
        "--runs", type=int, default=1, help="Number of runs per problem"
    )
    parser.add_argument(
        "--sim-time", type=int, help="Override simulation time for all problems"
    )
    parser.add_argument(
        "--save-baseline",
        type=str,
        nargs="?",
        const="baseline",
        help="Save results as baseline (optional custom label)",
    )
    parser.add_argument(
        "--compare", type=str, help="Compare against saved baseline file"
    )
    parser.add_argument(
        "--label", type=str, default="current", help="Label for this run"
    )
    parser.add_argument(
        "-v", "--verbose", action="store_true", help="Show per-run details"
    )
    args = parser.parse_args()

    if not os.path.exists(BINARY):
        print(f"Error: {BINARY} not found. Run 'bash compile.sh' first.")
        sys.exit(1)

    # Select problems
    problems = QUICK_PROBLEMS if args.quick else FULL_PROBLEMS
    if args.sim_time:
        problems = [(n, p, args.sim_time) for n, p, _ in problems]

    print(
        f"\nRunning {len(problems)} problems {'x ' + str(args.runs) if args.runs > 1 else ''}...\n"
    )

    results = []
    for name, path, sim_time in problems:
        print(f"  {name} ({sim_time}s) x{args.runs}...", end=" ", flush=True)
        r = run_problem(name, path, sim_time, args.runs)
        s = r.get("status", "?")
        t = r.get("tasks", -1)
        print(
            f"{s} - {t} tasks {'(median of ' + str(r.get('num_runs', 1)) + ')' if args.runs > 1 else ''}"
        )
        if args.verbose and r.get("runs"):
            for i, rr in enumerate(r["runs"]):
                print(
                    f"    run {i}: {rr.get('tasks', '?')} tasks, {rr.get('pe', '?')} PE, {rr.get('elapsed', '?')}s"
                )
        results.append(r)

    print_header(f"Results: {args.label}" + (" (quick)" if args.quick else ""))
    for r in results:
        print_result(r)

    # Save baseline if requested
    if args.save_baseline:
        label = (
            args.save_baseline
            if args.save_baseline != "baseline"
            else f"baseline_{args.label}"
        )
        save_baseline(results, label)

    # Compare if requested
    if args.compare:
        baseline = load_baseline(args.compare)
        compare_results(
            results,
            baseline,
            label_new=args.label,
            label_old=baseline.get("label", "baseline"),
        )


if __name__ == "__main__":
    main()
