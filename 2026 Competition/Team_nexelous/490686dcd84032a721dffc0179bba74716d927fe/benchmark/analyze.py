#!/usr/bin/env python3
"""Analyze benchmark results and produce comparison tables, charts, and reports.

Computes:
- Per-instance mean±std across repetitions
- Throughput vs agent count plots
- Delay impact analysis
- Top-level summary statistics
"""

import argparse
import csv
import json
import os
import sys
from collections import defaultdict
from typing import Dict, List, Tuple


def load_results(results_dir: str) -> List[dict]:
    """Load all result CSVs from a directory."""
    results = []
    for f in sorted(os.listdir(results_dir)):
        if f.endswith("_results.csv"):
            with open(os.path.join(results_dir, f)) as fh:
                reader = csv.DictReader(fh)
                results.extend(list(reader))
    for r in results:
        for k in [
            "numTaskFinished",
            "numEntryTimeouts",
            "numPlannerErrors",
            "numScheduleErrors",
            "makespan",
            "simulationTime",
            "plannerTimeAvg",
            "plannerTimeMed",
            "plannerTimeMax",
            "plannerTimeMin",
            "numPlanningEpisodes",
            "elapsed",
        ]:
            if k in r and r[k] != "N/A":
                r[k] = float(r[k])
        if "tasksPerTick" in r and r["tasksPerTick"] != "N/A":
            r["tasksPerTick"] = float(r["tasksPerTick"])
    return results


def aggregate_results(results: List[dict]) -> List[dict]:
    """Group by instance and compute mean/std across repetitions."""
    groups = defaultdict(list)
    for r in results:
        groups[r["instance"]].append(r)

    aggregated = []
    for name, runs in sorted(groups.items()):
        tasks = [r["numTaskFinished"] for r in runs if "error" not in r]
        if not tasks:
            continue

        import statistics

        agg = {
            "instance": name,
            "reps": len(tasks),
            "tasksMean": round(statistics.mean(tasks), 1),
            "tasksStd": round(statistics.stdev(tasks), 1) if len(tasks) > 1 else 0,
            "tasksMin": min(tasks),
            "tasksMax": max(tasks),
        }

        for key in [
            "makespan",
            "plannerTimeAvg",
            "elapsed",
            "tasksPerTick",
            "numEntryTimeouts",
            "numPlannerErrors",
            "numScheduleErrors",
        ]:
            vals = [r[key] for r in runs if key in r and r[key] != "N/A"]
            if vals:
                agg[f"{key}Mean"] = round(statistics.mean(vals), 2)

        aggregated.append(agg)

    return aggregated


def print_summary(agg: List[dict]):
    """Print summary statistics."""
    total_tasks = sum(a["tasksMean"] for a in agg)
    total_errors = sum(
        a.get("numPlannerErrorsMean", 0) + a.get("numScheduleErrorsMean", 0)
        for a in agg
    )
    total_timeouts = sum(a.get("numEntryTimeoutsMean", 0) for a in agg)
    avg_runtime = sum(a.get("elapsedMean", 0) for a in agg) / len(agg) if agg else 0
    avg_planner_time = (
        sum(a.get("plannerTimeAvgMean", 0) for a in agg) / len(agg) if agg else 0
    )

    print("\n" + "=" * 60)
    print("SUMMARY")
    print("=" * 60)
    print(f"  Instances analyzed:        {len(agg)}")
    print(f"  Total tasks completed:     {total_tasks:.0f}")
    print(f"  Total planner errors:      {total_errors:.0f}")
    print(f"  Total entry timeouts:      {total_timeouts:.0f}")
    print(f"  Avg runtime per instance:  {avg_runtime:.1f}s")
    print(f"  Avg planner time:          {avg_planner_time:.2f}ms")


def print_top_bottom(agg: List[dict], n: int = 5):
    """Print top and bottom performing instances."""
    by_throughput = sorted(
        agg, key=lambda x: x.get("tasksPerTickMean", 0), reverse=True
    )
    print(f"\n--- Top {n} by throughput ---")
    for a in by_throughput[:n]:
        print(
            f"  {a['instance']:50s} tasks={a['tasksMean']:>8.1f} "
            f"tps={a.get('tasksPerTickMean', 0):.4f}"
        )

    print(f"\n--- Bottom {n} by throughput ---")
    for a in by_throughput[-n:]:
        print(
            f"  {a['instance']:50s} tasks={a['tasksMean']:>8.1f} "
            f"tps={a.get('tasksPerTickMean', 0):.4f}"
        )


def export_csv(agg: List[dict], path: str):
    """Export aggregated results to CSV."""
    if not agg:
        return
    keys = sorted(agg[0].keys())
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(agg)
    print(f"\nAggregated results saved to {path}")


def main():
    parser = argparse.ArgumentParser(description="Analyze benchmark results")
    parser.add_argument(
        "--results",
        "-r",
        default="benchmark/results/baseline",
        help="Results directory",
    )
    parser.add_argument(
        "--compare",
        "-c",
        default=None,
        help="Second results directory to compare against",
    )
    parser.add_argument(
        "--output", "-o", default=None, help="Output CSV for aggregated results"
    )
    parser.add_argument(
        "--top",
        "-t",
        type=int,
        default=5,
        help="Number of top/bottom instances to show",
    )
    args = parser.parse_args()

    results = load_results(args.results)
    if not results:
        print(f"No results found in {args.results}")
        sys.exit(1)

    print(f"Loaded {len(results)} result entries from {args.results}")
    agg = aggregate_results(results)

    print_summary(agg)
    print_top_bottom(agg, args.top)

    if args.output:
        export_csv(agg, args.output)
    else:
        export_csv(agg, os.path.join(args.results, "aggregated.csv"))

    if args.compare:
        comp_results = load_results(args.compare)
        if comp_results:
            comp_agg = aggregate_results(comp_results)
            compare(agg, comp_agg)


def compare(base: List[dict], other: List[dict]):
    """Compare two sets of results."""
    base_map = {a["instance"]: a for a in base}
    other_map = {a["instance"]: a for a in other}

    common = set(base_map) & set(other_map)
    if not common:
        print("No common instances to compare.")
        return

    print(f"\n--- Comparison ({len(common)} common instances) ---")
    print(f"{'Instance':<45s} {'Base':>8s} {'Other':>8s} {'Delta%':>8s}")
    print("-" * 69)
    deltas = []
    for name in sorted(common):
        b = base_map[name]["tasksMean"]
        o = other_map[name]["tasksMean"]
        d = (o - b) / b * 100 if b > 0 else 0
        deltas.append(d)
        print(f"{name:<45s} {b:>8.1f} {o:>8.1f} {d:>+7.1f}%")

    import statistics

    print(f"\nMean improvement: {statistics.mean(deltas):+.1f}%")


if __name__ == "__main__":
    main()
