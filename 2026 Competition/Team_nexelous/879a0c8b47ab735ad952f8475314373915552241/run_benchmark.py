#! /usr/bin/env python3
"""Comprehensive benchmark runner for LORR26.
Runs all available problems, saves results, and compares two runs.

Usage:
    python3 run_benchmark.py                    # Run all problems
    python3 run_benchmark.py --planner epibt    # Run with ePIBT
    python3 run_benchmark.py --planner lacam    # Run with LaCAM
    python3 run_benchmark.py --compare          # Compare last two runs
"""

import subprocess, json, os, sys, time, glob, argparse, copy

BUILD_DIR = os.path.dirname(os.path.abspath(__file__))
BINARY = os.path.join(BUILD_DIR, "build", "lifelong")
OUTPUT_DIR = os.path.join(BUILD_DIR, "benchmark_results")
os.makedirs(OUTPUT_DIR, exist_ok=True)

# All available problems: (name, json_path, sim_time)
PROBLEMS = [
    ("random-400", "example_problems/random.domain/random-example_400.json", 300),
    ("room-150", "example_problems/room.domain/room-example_150.json", 300),
    ("maze-40", "example_problems/maze.domain/maze-example_40.json", 300),
    ("city-600", "example_problems/city.domain/bos-example_600.json", 300),
    ("game-1800", "example_problems/game.domain/orz-example_1800.json", 300),
    ("iron-50", "example_problems/iron_harvest.domain/orz-example_50.json", 300),
]

# Benchmark archive problems (if available)
BENCHMARK_DIR = os.path.join(BUILD_DIR, "benchmark_archive")
if os.path.exists(BENCHMARK_DIR):
    for domain_dir in sorted(glob.glob(os.path.join(BENCHMARK_DIR, "*"))):
        domain = os.path.basename(domain_dir)
        json_files = sorted(glob.glob(os.path.join(domain_dir, "*.json")))
        for jf in json_files[:5]:
            name = f"bench_{domain}_{os.path.basename(jf).replace('.json', '')}"
            PROBLEMS.append((name, jf, 300))


def run_problem(name, json_path, sim_time, label=""):
    """Run a single problem and return metrics."""
    safe_name = f"{label}_{name}" if label else name
    output_file = os.path.join(OUTPUT_DIR, f"{safe_name}.json")
    log_file = os.path.join(OUTPUT_DIR, f"{safe_name}.log")
    timeout_sec = int(sim_time * 0.1 + 60)

    cmd = [
        BINARY,
        "-i",
        json_path,
        "-o",
        output_file,
        "--simulationTime",
        str(sim_time),
        "--logFile",
        log_file,
    ]

    start = time.time()
    try:
        result = subprocess.run(
            cmd, capture_output=True, text=True, timeout=timeout_sec
        )
        elapsed = time.time() - start
    except subprocess.TimeoutExpired:
        return {
            "name": name,
            "status": "TIMEOUT",
            "elapsed": timeout_sec,
            "tasks": -1,
            "pe": -1,
            "se": -1,
            "to": -1,
            "makespan": -1,
            "planner_calls": -1,
        }

    if result.returncode != 0:
        return {
            "name": name,
            "status": "CRASH",
            "elapsed": elapsed,
            "tasks": -1,
            "pe": -1,
            "se": -1,
            "to": -1,
            "makespan": -1,
            "planner_calls": -1,
            "error": result.stderr[:200],
        }

    if not os.path.exists(output_file):
        return {
            "name": name,
            "status": "NO_OUTPUT",
            "elapsed": elapsed,
            "tasks": -1,
            "pe": -1,
            "se": -1,
            "to": -1,
            "makespan": -1,
            "planner_calls": -1,
        }

    with open(output_file) as f:
        d = json.load(f)

    pt = d.get("plannerTimes", [])
    return {
        "name": name,
        "status": "OK",
        "elapsed": round(elapsed, 2),
        "tasks": d.get("numTaskFinished", 0),
        "pe": d.get("numPlannerErrors", 0),
        "se": d.get("numScheduleErrors", 0),
        "to": d.get("numEntryTimeouts", 0),
        "makespan": d.get("makespan", 0),
        "planner_calls": len(pt),
        "avg_plan_time": round(sum(pt) / len(pt), 2) if pt else 0,
        "total_plan_time": round(sum(pt), 2) if pt else 0,
        "schedule": d.get("actualSchedule", []),
    }


def save_results(results, label):
    """Save results to JSON."""
    path = os.path.join(OUTPUT_DIR, f"summary_{label}.json")
    with open(path, "w") as f:
        json.dump(
            {
                "label": label,
                "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                "results": results,
            },
            f,
            indent=2,
        )
    return path


def print_results(results, label="Results"):
    """Pretty-print results."""
    total = {"tasks": 0, "pe": 0, "se": 0, "to": 0, "elapsed": 0, "calls": 0}
    passed = 0

    print(f"\n{'=' * 80}")
    print(f"  {label}")
    print(f"{'=' * 80}")
    print(
        f"{'Problem':<25} {'Stat':<8} {'Tasks':<7} {'PE':<6} {'SE':<6} "
        f"{'TO':<6} {'Time':<8} {'PlanAvg':<8} {'PlanTot':<8}"
    )
    print(f"{'-' * 80}")

    for r in results:
        s = r.get("status", "?")
        t = r.get("tasks", -1)
        te = r.get("total_plan_time", 0)
        t_str = str(t) if t >= 0 else "?"
        print(
            f"{r['name']:<25} {s:<8} {t_str:<7} {r.get('pe', '?'):<6} "
            f"{r.get('se', '?'):<6} {r.get('to', '?'):<6} "
            f"{r.get('elapsed', 0):.1f}s  "
            f"{r.get('avg_plan_time', 0):<8} {te:<8}"
        )

        if s == "OK":
            total["tasks"] += max(0, t)
            total["pe"] += max(0, r.get("pe", 0))
            total["se"] += max(0, r.get("se", 0))
            total["to"] += max(0, r.get("to", 0))
            total["elapsed"] += r.get("elapsed", 0)
            total["calls"] += r.get("planner_calls", 0)
            passed += 1

    print(f"{'-' * 80}")
    print(
        f"{'TOTAL':<25} {'':<8} {total['tasks']:<7} {total['pe']:<6} "
        f"{total['se']:<6} {total['to']:<6} {total['elapsed']:.1f}s  "
        f"{'':<8} {total['calls']:<8}"
    )
    print(f"Passed: {passed}/{len(results)}")
    return total


def compare_results(results_a, label_a, results_b, label_b):
    """Compare two sets of results."""
    print(f"\n{'=' * 80}")
    print(f"  COMPARISON: {label_a} vs {label_b}")
    print(f"{'=' * 80}")
    print(
        f"{'Problem':<25} {'Tasks_A':<9} {'Tasks_B':<9} {'Tasks_Diff':<11} "
        f"{'PE_A':<7} {'PE_B':<7} {'Time_A':<8} {'Time_B':<8}"
    )
    print(f"{'-' * 80}")

    map_a = {r["name"]: r for r in results_a}
    map_b = {r["name"]: r for r in results_b}
    all_names = sorted(set(list(map_a.keys()) + list(map_b.keys())))

    total_a = {"tasks": 0, "pe": 0}
    total_b = {"tasks": 0, "pe": 0}

    for name in all_names:
        r_a = map_a.get(name, {})
        r_b = map_b.get(name, {})
        ta = r_a.get("tasks", "?")
        tb = r_b.get("tasks", "?")
        diff = (ta - tb) if isinstance(ta, int) and isinstance(tb, int) else "?"
        pea = r_a.get("pe", "?")
        peb = r_b.get("pe", "?")
        ta_t = r_a.get("elapsed", 0)
        tb_t = r_b.get("elapsed", 0)

        print(
            f"{name:<25} {str(ta):<9} {str(tb):<9} {str(diff):<11} "
            f"{str(pea):<7} {str(peb):<7} {ta_t:.1f}s{'':4} {tb_t:.1f}s"
        )

        if isinstance(ta, int):
            total_a["tasks"] += max(0, ta)
        if isinstance(pea, int):
            total_a["pe"] += max(0, pea)
        if isinstance(tb, int):
            total_b["tasks"] += max(0, tb)
        if isinstance(peb, int):
            total_b["pe"] += max(0, peb)

    print(f"{'-' * 80}")
    print(
        f"{'TOTAL':<25} {total_a['tasks']:<9} {total_b['tasks']:<9} "
        f"{(total_a['tasks'] - total_b['tasks']):<11} "
        f"{total_a['pe']:<7} {total_b['pe']:<7}"
    )


def main():
    parser = argparse.ArgumentParser(description="LORR26 Benchmark Runner")
    parser.add_argument(
        "--planner",
        choices=["epibt", "lacam", "default"],
        help="Which planner to test (requires switching planner.cpp)",
    )
    parser.add_argument(
        "--compare", action="store_true", help="Compare last two summary files"
    )
    parser.add_argument(
        "--problems", type=int, default=0, help="Number of problems to run (0 = all)"
    )
    args = parser.parse_args()

    if not os.path.exists(BINARY):
        print(f"Error: {BINARY} not found. Run 'bash compile.sh' first.")
        sys.exit(1)

    if args.compare:
        # Find last two summary files
        summaries = sorted(glob.glob(os.path.join(OUTPUT_DIR, "summary_*.json")))
        if len(summaries) < 2:
            print("Need at least 2 summary files to compare")
            sys.exit(1)
        s_a, s_b = summaries[-2], summaries[-1]
        with open(s_a) as f:
            data_a = json.load(f)
        with open(s_b) as f:
            data_b = json.load(f)
        compare_results(
            data_a["results"], data_a["label"], data_b["results"], data_b["label"]
        )
        return

    label = args.planner or "current"
    problems = PROBLEMS
    if args.problems > 0:
        problems = problems[: args.problems]

    print(f"\nRunning {len(problems)} problems with planner={label}...")
    results = []
    for name, path, sim_time in problems:
        print(f"  {name} ({sim_time}s)...", end=" ", flush=True)
        r = run_problem(name, path, sim_time, label)
        t = r.get("tasks", "?")
        s = r.get("status", "?")
        print(f"{s} - {t} tasks")
        results.append(r)

    print_results(results, f"Planner: {label}")
    path = save_results(results, label)
    print(f"\nResults saved to {path}")


if __name__ == "__main__":
    main()
