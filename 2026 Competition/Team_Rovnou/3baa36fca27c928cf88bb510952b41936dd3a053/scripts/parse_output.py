#!/usr/bin/env python3
"""Parse LORR26 output JSON and extract benchmark metrics."""

import json
import sys
import os
from datetime import datetime


def parse_output(filepath):
    """Extract key metrics from output JSON."""
    with open(filepath) as f:
        data = json.load(f)

    metrics = {
        "numTaskFinished": data.get("numTaskFinished", 0),
        "makespan": data.get("makespan", 0),
        "teamSize": data.get("teamSize", 0),
        "numPlannerErrors": data.get("numPlannerErrors", 0),
        "numScheduleErrors": data.get("numScheduleErrors", 0),
        "numEntryTimeouts": data.get("numEntryTimeouts", 0),
        "actionModel": data.get("actionModel", ""),
        "agentMaxCounter": data.get("agentMaxCounter", 0),
    }

    # Derived metrics
    if metrics["makespan"] > 0:
        metrics["throughput"] = metrics["numTaskFinished"] / metrics["makespan"]
    else:
        metrics["throughput"] = 0.0

    total_errors = (
        metrics["numPlannerErrors"]
        + metrics["numScheduleErrors"]
        + metrics["numEntryTimeouts"]
    )
    metrics["totalErrors"] = total_errors

    return metrics


def format_table(results, baseline=None):
    """Format results as comparison table."""
    header = f"{'Problem':<28} | {'Tasks':>5} | {'Thpt':>6} | {'D Base':>7} | {'Errors':>6}"
    sep = "-" * len(header)

    print(sep)
    print(header)
    print(sep)

    total_tasks = 0
    total_baseline_tasks = 0

    for problem, metrics in sorted(results.items()):
        tasks = metrics["numTaskFinished"]
        thpt = f"{metrics['throughput']:.3f}"
        errors = metrics["totalErrors"]
        total_tasks += tasks

        if baseline and problem in baseline:
            bt = baseline[problem]["numTaskFinished"]
            total_baseline_tasks += bt
            if bt > 0:
                delta = ((tasks - bt) / bt) * 100
                delta_str = f"{delta:+.1f}%"
            else:
                delta_str = "N/A"
        else:
            delta_str = "-"

        print(f"{problem:<28} | {tasks:>5} | {thpt:>6} | {delta_str:>7} | {errors:>6}")

    print(sep)

    # Total
    if baseline and total_baseline_tasks > 0:
        total_delta = ((total_tasks - total_baseline_tasks) / total_baseline_tasks) * 100
        total_delta_str = f"{total_delta:+.1f}%"
    else:
        total_delta_str = "-"

    print(f"{'TOTAL':<28} | {total_tasks:>5} | {'':>6} | {total_delta_str:>7} | {'':>6}")
    print(sep)


def load_checkpoint(checkpoint_dir):
    """Load all result metrics from a checkpoint directory."""
    results = {}
    if not os.path.isdir(checkpoint_dir):
        return results
    for fname in os.listdir(checkpoint_dir):
        if fname.endswith(".json") and fname != "meta.json":
            problem = fname.replace(".json", "")
            filepath = os.path.join(checkpoint_dir, fname)
            results[problem] = parse_output(filepath)
    return results


def main():
    import argparse

    parser = argparse.ArgumentParser(description="Parse LORR26 output")
    parser.add_argument("files", nargs="*", help="Output JSON files to parse")
    parser.add_argument("--baseline", help="Baseline checkpoint directory")
    parser.add_argument("--checkpoint", help="Checkpoint directory to analyze")
    parser.add_argument("--json", action="store_true", help="Output as JSON")

    args = parser.parse_args()

    baseline = None
    if args.baseline and os.path.isdir(args.baseline):
        baseline = load_checkpoint(args.baseline)

    if args.checkpoint:
        results = load_checkpoint(args.checkpoint)
        if args.json:
            print(json.dumps(results, indent=2))
        else:
            format_table(results, baseline)
        return

    if args.files:
        results = {}
        for filepath in args.files:
            problem = os.path.basename(filepath).replace(".json", "")
            results[problem] = parse_output(filepath)

        if args.json:
            print(json.dumps(results, indent=2))
        else:
            format_table(results, baseline)
    else:
        parser.print_help()


if __name__ == "__main__":
    main()
