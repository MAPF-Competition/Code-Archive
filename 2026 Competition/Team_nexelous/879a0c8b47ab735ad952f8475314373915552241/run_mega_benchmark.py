#! /usr/bin/env python3
"""Comprehensive benchmark for LORR26 with auto-discovered instances.

Auto-discovers JSON instances from multiple directories, runs each,
and saves/comparers results. Supports 150+ instances across domains.

Usage:
    python3 run_mega_benchmark.py                       # All instances
    python3 run_mega_benchmark.py --quick               # 10 fastest instances
    python3 run_mega_benchmark.py --domain random       # Only random maps
    python3 run_mega_benchmark.py --runs 3              # 3 runs per instance
    python3 run_mega_benchmark.py --save-baseline       # Save as reference
    python3 run_mega_benchmark.py --compare baseline    # Diff vs saved
    python3 run_mega_benchmark.py --timeout 600         # Max wall time
"""

import subprocess, json, os, sys, glob, time, statistics, argparse
from datetime import datetime

BUILD_DIR = os.path.dirname(os.path.abspath(__file__))
BINARY = os.path.join(BUILD_DIR, "build", "lifelong")
EXAMPLE_DIR = os.path.join(BUILD_DIR, "example_problems")
GENERATED_DIR = os.path.join(BUILD_DIR, "generated_instances")
OUTPUT_DIR = os.path.join(BUILD_DIR, "mega_benchmark_results")
os.makedirs(OUTPUT_DIR, exist_ok=True)


def discover_instances():
    """Find all valid JSON instances across all directories."""
    instances = []
    dirs = (
        [EXAMPLE_DIR, GENERATED_DIR] if os.path.exists(GENERATED_DIR) else [EXAMPLE_DIR]
    )

    seen_names = set()

    for base_dir in dirs:
        if not os.path.exists(base_dir):
            continue
        for root, dirs_, files in os.walk(base_dir):
            for f in files:
                if not f.endswith(".json"):
                    continue
                json_path = os.path.join(root, f)
                try:
                    with open(json_path) as fh:
                        data = json.load(fh)
                    team_size = data.get("teamSize", 0)
                    if team_size <= 0:
                        continue
                    name = os.path.splitext(f)[0]
                    # Deduplicate
                    if name in seen_names:
                        name = f"{name}_{hash(json_path) & 0xFFFF}"
                    seen_names.add(name)

                    # Estimate sim_time from json or domain
                    sim_time = data.get("simulationTime", 0)
                    if sim_time <= 0:
                        # Default based on map file name (size heuristic)
                        map_file = data.get("mapFile", "")
                        if any(x in map_file for x in ["32-32", "32x32"]):
                            sim_time = 500
                        elif any(x in map_file for x in ["64-64", "64x64"]):
                            sim_time = 1000
                        elif any(x in map_file for x in ["256-256", "256x256", "256"]):
                            sim_time = 2000
                        else:
                            sim_time = 1000

                    domain = data.get("mapFile", "unknown").split("/")[-1].split(".")[0]
                    if not domain:
                        domain = "misc"

                    instances.append(
                        {
                            "name": name,
                            "path": json_path,
                            "agents": team_size,
                            "sim_time": sim_time,
                            "domain": domain,
                            "tasks": data.get("numTasksReveal", 0),
                        }
                    )
                except (json.JSONDecodeError, KeyError):
                    continue

    # Sort by domain then agents
    instances.sort(key=lambda x: (x["domain"], x["agents"], x["name"]))
    return instances


def run_instance(inst, binary, runs=1, verbose=False):
    """Run an instance and return metrics."""
    results = []
    base_name = f"{inst['name']}"
    timeout_sec = int(inst["sim_time"] * 0.6 + 120)

    for r in range(runs):
        tag = f"{base_name}_{r}" if runs > 1 else base_name
        output_file = os.path.join(OUTPUT_DIR, f"{tag}.json")

        cmd = [
            "/usr/bin/time",
            "-v",
            binary,
            "-i",
            inst["path"],
            "-o",
            output_file,
            "--simulationTime",
            str(inst["sim_time"]),
        ]

        start = time.time()
        try:
            proc = subprocess.run(
                cmd,
                capture_output=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=timeout_sec,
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

        rss_kb = -1
        for line in (proc.stderr or "").split("\n") if proc.stderr else []:
            if "Maximum resident" in line:
                try:
                    rss_kb = int(line.split()[-1])
                except:
                    pass

        if proc.returncode != 0 or not os.path.exists(output_file):
            results.append(
                {
                    "status": "CRASH",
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
            }
        )

    ok_runs = [r for r in results if r["status"] == "OK"]
    if not ok_runs:
        return inst | {
            "status": results[0]["status"],
            "runs": results,
            "tasks": -1,
            "pe": -1,
            "se": -1,
            "to": -1,
            "rss_kb": -1,
            "makespan": -1,
            "elapsed": -1,
        }

    def median_of(key):
        return statistics.median([r[key] for r in ok_runs])

    return inst | {
        "status": "OK",
        "num_runs": len(ok_runs),
        "runs": ok_runs,
        "tasks": int(median_of("tasks")),
        "pe": int(median_of("pe")),
        "se": int(median_of("se")),
        "to": int(median_of("to")),
        "rss_kb": int(median_of("rss_kb")),
        "makespan": int(median_of("makespan")),
        "elapsed": round(median_of("elapsed"), 2),
    }


def print_summary(results, label="Results"):
    totals = {"t": 0, "pe": 0, "se": 0, "to": 0, "elapsed": 0, "rss_mb": 0}
    ok = 0

    print(f"\n{'=' * 90}")
    print(
        f"  {label} — {sum(1 for r in results if r.get('status') == 'OK')} OK / "
        f"{len(results)} total"
    )
    print(f"{'=' * 90}")
    print(
        f"{'Instance':<35} {'Tasks':<7} {'PE':<5} {'SE':<5} {'TO':<5} "
        f"{'Wall':<8} {'RSS(MB)':<9}"
    )
    print(f"{'-' * 90}")

    for r in results:
        if r.get("status") != "OK":
            continue
        ok += 1
        t = r.get("tasks", -1)
        rss = r.get("rss_kb", -1)
        rss_mb = round(rss / 1024, 1) if rss > 0 else "?"
        print(
            f"{r['name']:<35} {str(t):<7} {str(r.get('pe', '?')):<5} "
            f"{str(r.get('se', '?')):<5} {str(r.get('to', '?')):<5} "
            f"{r.get('elapsed', '?'):<8} {str(rss_mb):<9}"
        )
        if isinstance(t, int) and t >= 0:
            totals["t"] += t
        if isinstance(r.get("pe"), int):
            totals["pe"] += r.get("pe", 0)
        if isinstance(r.get("se"), int) and r.get("se") > 0:
            totals["se"] += 1
        if isinstance(r.get("to"), int):
            totals["to"] += r.get("to", 0)
        totals["elapsed"] += r.get("elapsed", 0)

    print(f"{'-' * 90}")
    total_rss = round(totals.get("rss_mb", 0), 0)
    print(
        f"{'TOTAL':<35} {totals['t']:<7} {totals['pe']:<5} {totals['se']:<5} "
        f"{totals['to']:<5} {totals['elapsed']:.0f}s"
    )
    return totals


def save_baseline(results, label="baseline"):
    path = os.path.join(
        OUTPUT_DIR, f"{label}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.json"
    )
    # Remove detailed runs to keep file manageable
    summary = [{k: v for k, v in r.items() if k != "runs"} for r in results]
    with open(path, "w") as f:
        json.dump(
            {
                "label": label,
                "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
                "results": summary,
                "total_tasks": sum(
                    r.get("tasks", 0) for r in results if r.get("tasks", -1) >= 0
                ),
            },
            f,
            indent=2,
        )
    print(f"\n  Baseline saved to {path}")
    return path


def compare_results(new_results, baseline_path):
    with open(baseline_path) as f:
        baseline = json.load(f)

    bmap = {r["name"]: r for r in baseline["results"]}
    print(f"\n{'=' * 90}")
    print(f"  COMPARISON: {baseline.get('label', 'Baseline')} vs Current")
    print(f"{'=' * 90}")
    print(
        f"{'Instance':<30} {'OldTasks':<9} {'NewTasks':<9} {'ΔTasks':<8} "
        f"{'OldPE':<7} {'NewPE':<7}"
    )
    print(f"{'-' * 90}")

    totals = {"ot": 0, "nt": 0, "ope": 0, "npe": 0}
    for r in new_results:
        name = r["name"]
        old = bmap.get(name, {})
        ot = old.get("tasks", -1) if old else -1
        nt = r.get("tasks", -1)
        diff = (
            (nt - ot)
            if isinstance(ot, int) and isinstance(nt, int) and ot >= 0 and nt >= 0
            else "?"
        )
        ope = old.get("pe", -1) if old else -1
        npe = r.get("pe", -1)

        if isinstance(ot, int) and ot >= 0:
            totals["ot"] += ot
            totals["ope"] += max(0, ope)
        if isinstance(nt, int) and nt >= 0:
            totals["nt"] += nt
            totals["npe"] += max(0, npe)

        print(
            f"{name:<30} {str(ot):<9} {str(nt):<9} {str(diff):<8} "
            f"{str(ope):<7} {str(npe):<7}"
        )


def main():
    parser = argparse.ArgumentParser(description="LORR26 Mega Benchmark Suite")
    parser.add_argument(
        "--quick", action="store_true", help="Quick test (random, room, maze only)"
    )
    parser.add_argument("--domain", type=str, help="Filter by domain substring")
    parser.add_argument("--runs", type=int, default=1, help="Runs per instance")
    parser.add_argument(
        "--timeout", type=int, default=0, help="Max seconds for the whole suite"
    )
    parser.add_argument(
        "--save-baseline",
        type=str,
        nargs="?",
        const="baseline",
        help="Save as baseline",
    )
    parser.add_argument("--compare", type=str, help="Compare against saved baseline")
    parser.add_argument(
        "--label", type=str, default="unnnamed", help="Label for this run"
    )
    parser.add_argument("-v", "--verbose", action="store_true")
    args = parser.parse_args()

    if not os.path.exists(BINARY):
        print(f"Error: {BINARY} not found. Run 'bash compile.sh' first.")
        sys.exit(1)

    instances = discover_instances()

    # Filter
    if args.domain:
        instances = [i for i in instances if args.domain.lower() in i["domain"].lower()]
    if args.quick:
        # Pick the smallest (by agent count) instances from each domain
        instances = sorted(instances, key=lambda x: x["agents"])[:15]

    total_timeout = args.timeout or len(instances) * 60  # default 1 min per instance
    deadline = time.time() + total_timeout

    print(
        f"\nFound {len(instances)} instances. Running with timeout={total_timeout}s...\n"
    )

    results = []
    for inst in instances:
        if time.time() >= deadline:
            print(f"  {inst['name']}: SKIP (timeout)")
            continue
        print(
            f"  {inst['name']} ({inst['agents']}a, {inst['sim_time']}s)...",
            end=" ",
            flush=True,
        )
        r = run_instance(inst, BINARY, args.runs, args.verbose)
        s = r.get("status", "?")
        t = r.get("tasks", -1)
        print(f"{s} - {t} tasks")
        results.append(r)

    print_summary(results, f"Results: {args.label}")

    if args.save_baseline:
        save_baseline(results, args.save_baseline)

    if args.compare:
        compare_results(results, args.compare)


if __name__ == "__main__":
    main()
