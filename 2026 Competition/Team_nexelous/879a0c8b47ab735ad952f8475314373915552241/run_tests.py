#! /usr/bin/env python3
"""Comprehensive local test suite for LORR26 competition submission.

Usage:
    python3 run_tests.py                           # Run all tests
    python3 run_tests.py --quick                    # Quick tests (short sim time)
    python3 run_tests.py --suite example            # Only example problems
    python3 run_tests.py --suite benchmark          # Only benchmark archive problems
    python3 run_tests.py --problem random-400       # Single problem
    python3 run_tests.py --compare                  # Compare with baseline output

Requires build/lifelong to exist (run 'bash compile.sh' first).
"""

import subprocess, json, os, sys, glob, time, shutil, argparse

BUILD_DIR = os.path.dirname(os.path.abspath(__file__))
BINARY = os.path.join(BUILD_DIR, "build", "lifelong")
EXAMPLE_DIR = os.path.join(BUILD_DIR, "example_problems")
OUTPUT_DIR = os.path.join(BUILD_DIR, "test_output")
BASELINE_BINARY = os.path.join(BUILD_DIR, "build", "lifelong_default")

# Problem configurations: (name, json_path, sim_time, expected_min_tasks)
EXAMPLE_PROBLEMS = [
    ("random-400", "random.domain/random-example_400.json", 300, 0),
    ("room-150", "room.domain/room-example_150.json", 300, 0),
    ("maze-40", "maze.domain/maze-example_40.json", 300, 0),
    ("city-600", "city.domain/bos-example_600.json", 800, 0),
    ("game-1800", "game.domain/orz-example_1800.json", 300, 0),
    ("iron-50", "iron_harvest.domain/orz-example_50.json", 300, 0),
]

QUICK_PROBLEMS = [
    ("random-400", "random.domain/random-example_400.json", 50, 0),
    ("room-150", "room.domain/room-example_150.json", 50, 0),
    ("maze-40", "maze.domain/maze-example_40.json", 100, 0),
]


def find_json_files(base_dir, domain, pattern="*.json"):
    path = os.path.join(base_dir, domain, pattern)
    return sorted(glob.glob(path))


def run_simulation(name, json_path, sim_time, binary=BINARY, timeout_mult=1.5):
    """Run lifelong binary and return metrics dict."""
    output_file = os.path.join(OUTPUT_DIR, f"{name}.json")
    os.makedirs(OUTPUT_DIR, exist_ok=True)

    timeout_sec = int(sim_time * 0.5 + 60)

    # Resolve JSON path
    if os.path.isabs(json_path):
        full_path = json_path
    elif os.path.exists(os.path.join(EXAMPLE_DIR, json_path)):
        full_path = os.path.join(EXAMPLE_DIR, json_path)
    else:
        full_path = os.path.join(BUILD_DIR, json_path)

    cmd = [
        binary,
        "-i",
        full_path,
        "-o",
        output_file,
        "--simulationTime",
        str(sim_time),
    ]

    start = time.time()
    try:
        result = subprocess.run(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=timeout_sec,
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
        }

    with open(output_file) as f:
        d = json.load(f)

    return {
        "name": name,
        "status": "OK",
        "elapsed": round(elapsed, 2),
        "tasks": d.get("numTaskFinished", -1),
        "pe": d.get("numPlannerErrors", -1),
        "se": d.get("numScheduleErrors", -1),
        "to": d.get("numEntryTimeouts", -1),
        "makespan": d.get("makespan", -1),
        "errors": d.get("errors", []),
    }


def print_results(results, title="Results"):
    """Pretty-print test results."""
    print(f"\n{'=' * 70}")
    print(f"  {title}")
    print(f"{'=' * 70}")
    print(
        f"{'Problem':<20} {'Status':<10} {'Tasks':<8} {'PE':<6} {'SE':<6} "
        f"{'TO':<6} {'Time':<8} {'Makespan':<8}"
    )
    print(f"{'-' * 70}")

    total_tasks = 0
    total_pe = 0
    total_se = 0
    total_to = 0
    passed = 0
    failed = 0

    for r in results:
        status = r.get("status", "?")
        t = r.get("tasks", -1)
        tasks_str = str(t) if t >= 0 else "?"
        pe_str = str(r.get("pe", -1)) if r.get("pe", -1) >= 0 else "?"
        se_str = str(r.get("se", -1)) if r.get("se", -1) >= 0 else "?"
        to_str = str(r.get("to", -1)) if r.get("to", -1) >= 0 else "?"
        time_str = f"{r.get('elapsed', 0):.1f}s" if r.get("elapsed") else "?"

        print(
            f"{r['name']:<20} {status:<10} {tasks_str:<8} {pe_str:<6} "
            f"{se_str:<6} {to_str:<6} {time_str:<8} {r.get('makespan', '?'):<8}"
        )

        if status == "OK":
            total_tasks += max(0, t)
            total_pe += max(0, r.get("pe", 0))
            total_se += max(0, r.get("se", 0))
            total_to += max(0, r.get("to", 0))
            passed += 1
        else:
            failed += 1

    print(f"{'-' * 70}")
    print(
        f"{'TOTAL':<20} {'':<10} {total_tasks:<8} {total_pe:<6} {total_se:<6} {total_to:<6}"
    )
    print(f"\nPassed: {passed}/{passed + failed}")


def run_comparison(problems):
    """Run both custom and default planner on same problems."""
    print(f"\n{'=' * 70}")
    print(f"  COMPARISON: Custom vs Default Planner")
    print(f"{'=' * 70}")

    # Build default planner binary
    default_binary = BASELINE_BINARY
    if not os.path.exists(default_binary):
        print(f"  [Note] No default binary found at {default_binary}")
        print(f"  Build it with: cmake -B build_default && make -C build_default")
        return

    all_results = []
    for name, json_path, sim_time, _ in problems:
        print(f"\n  Running {name}...")

        custom = run_simulation(f"{name}_custom", json_path, sim_time, binary=BINARY)
        default = run_simulation(
            f"{name}_default", json_path, sim_time, binary=default_binary
        )

        all_results.append((name, custom, default))

    # Print comparison table
    print(f"\n{'=' * 70}")
    print(f"  Comparison: Custom vs Default")
    print(f"{'=' * 70}")
    print(
        f"{'Problem':<20} {'Custom Tasks':<14} {'Default Tasks':<14} {'Tasks Diff':<12}"
    )
    print(f"{'-' * 60}")

    for name, c, d in all_results:
        ct = c.get("tasks", -1)
        dt = d.get("tasks", -1)
        diff = (ct - dt) if ct >= 0 and dt >= 0 else "?"
        print(f"{name:<20} {str(ct):<14} {str(dt):<14} {str(diff):<12}")


def save_report(results, filename="test_report.json"):
    """Save detailed results to JSON."""
    report = {
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "results": results,
    }
    path = os.path.join(OUTPUT_DIR, filename)
    with open(path, "w") as f:
        json.dump(report, f, indent=2)
    print(f"\nDetailed report saved to {path}")


def main():
    parser = argparse.ArgumentParser(description="LORR26 Local Test Suite")
    parser.add_argument("--quick", action="store_true", help="Run quick tests only")
    parser.add_argument(
        "--suite",
        choices=["example", "benchmark", "all"],
        default="example",
        help="Test suite to run",
    )
    parser.add_argument("--problem", type=str, help="Run single problem by name")
    parser.add_argument(
        "--compare", action="store_true", help="Compare with default planner"
    )
    parser.add_argument(
        "--sim-time", type=int, default=None, help="Override simulation time"
    )
    args = parser.parse_args()

    if not os.path.exists(BINARY):
        print(f"Error: {BINARY} not found. Run 'bash compile.sh' first.")
        sys.exit(1)

    if args.problem:
        # Find and run single problem
        problems = []
        for p in EXAMPLE_PROBLEMS + QUICK_PROBLEMS:
            if args.problem in p[0]:
                problems.append(p)

        if not problems:
            # Try to find in benchmark archive
            for domain in ["random", "warehouse", "city", "game", "room", "maze"]:
                pattern = os.path.join(
                    EXAMPLE_DIR, f"{domain}.domain", f"*{args.problem}*"
                )
                for f in glob.glob(pattern):
                    name = os.path.basename(f).replace(".json", "")
                    problems.append((f"custom_{name}", f, 100, 0))

        if not problems:
            print(f"No problem matching '{args.problem}'")
            sys.exit(1)

        sim_time = args.sim_time or problems[0][2]
        r = run_simulation(problems[0][0], problems[0][1], sim_time)
        print_results([r])
        save_report([r])
        return

    # Select problems
    if args.quick:
        problems = QUICK_PROBLEMS
    else:
        problems = EXAMPLE_PROBLEMS

    sim_time = args.sim_time or 200

    # Run tests
    print(f"\nRunning {len(problems)} tests with simulationTime={sim_time}...")
    results = []
    for name, json_path, default_sim, min_tasks in problems:
        actual_sim = sim_time if args.sim_time else default_sim
        print(f"  {name} ({actual_sim} timesteps)...", end=" ", flush=True)
        r = run_simulation(name, json_path, actual_sim)
        print(f"{r.get('status', '?')} - {r.get('tasks', '?')} tasks")
        results.append(r)

    print_results(results)
    save_report(results)

    if args.compare:
        run_comparison(problems)


if __name__ == "__main__":
    main()
