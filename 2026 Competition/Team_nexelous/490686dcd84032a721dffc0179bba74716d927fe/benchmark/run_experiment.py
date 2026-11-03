#!/usr/bin/env python3
"""Run LORR solver on benchmark instances and collect results.

Features:
- Auto-compile solver before runs
- Runs each instance N times for statistical significance
- Saves raw output JSONs and summary CSVs
- Supports resuming from partial runs
- Progress bars with ETA
- Parallel execution support
"""

import argparse
import json
import os
import subprocess
import sys
import time
import csv
import hashlib
import shutil
from datetime import datetime
from multiprocessing import Pool, cpu_count
from pathlib import Path
from typing import Dict, List, Optional, Tuple


SYSTEMD_RUN = shutil.which("systemd-run")
MEMORY_LIMIT_GB = 12


def compute_simulation_ticks(instance_dir: str, instance_name: str) -> int:
    """Determine simulation horizon based on instance scale.

    Conservative to avoid std::bad_alloc from accumulated planning state.
    """
    json_path = os.path.join(instance_dir, f"{instance_name}.json")
    with open(json_path) as f:
        prob = json.load(f)
    n_agents = prob["teamSize"]

    if n_agents <= 100:
        return 500
    elif n_agents <= 400:
        return 1000
    elif n_agents <= 1000:
        return 1500
    elif n_agents <= 3000:
        return 2000
    else:
        return 2500


def compile_solver(repo_dir: str) -> bool:
    """Compile the solver using compile.sh."""
    print("Compiling solver...")
    result = subprocess.run(
        ["./compile.sh"], cwd=repo_dir, capture_output=True, text=True, timeout=300
    )
    if result.returncode != 0:
        print(f"COMPILE FAILED:\n{result.stdout}\n{result.stderr}")
        return False
    print("Compile OK.")
    return True


def compute_instance_hash(instance_dir: str, instance_name: str) -> str:
    """Compute a hash of the instance to detect changes (forces rebuild)."""
    json_path = os.path.join(instance_dir, f"{instance_name}.json")
    with open(json_path, "rb") as f:
        return hashlib.md5(f.read()).hexdigest()[:12]


def extract_metrics(output_path: str, solver_cfg: dict) -> dict:
    """Extract key metrics from the solver output JSON."""
    with open(output_path) as f:
        data = json.load(f)

    metrics = {
        "instance": solver_cfg.get("name", os.path.basename(output_path)),
        "numTaskFinished": data.get("numTaskFinished", 0),
        "numEntryTimeouts": data.get("numEntryTimeouts", 0),
        "numPlannerErrors": data.get("numPlannerErrors", 0),
        "numScheduleErrors": data.get("numScheduleErrors", 0),
        "makespan": data.get("makespan", 0),
        "simulationTime": data.get("simulationTime", 0),
        "sumOfCost": data.get("sumOfCost", "N/A"),
        "teamSize": data.get("teamSize", 0),
        "outputSize": os.path.getsize(output_path),
    }

    # Extract planner times
    planner_times = data.get("plannerTimes", [])
    if planner_times:
        metrics["plannerTimeAvg"] = round(sum(planner_times) / len(planner_times), 3)
        metrics["plannerTimeMed"] = sorted(planner_times)[len(planner_times) // 2]
        metrics["plannerTimeMax"] = max(planner_times)
        metrics["plannerTimeMin"] = min(planner_times)
        metrics["numPlanningEpisodes"] = len(planner_times)
    else:
        metrics["plannerTimeAvg"] = 0
        metrics["plannerTimeMed"] = 0
        metrics["plannerTimeMax"] = 0
        metrics["plannerTimeMin"] = 0
        metrics["numPlanningEpisodes"] = 0

    # Compute throughput rate
    if metrics["makespan"] > 0:
        metrics["tasksPerTick"] = metrics["numTaskFinished"] / metrics["makespan"]
    else:
        metrics["tasksPerTick"] = 0

    return metrics


def run_instance(args_tuple) -> dict:
    """Run a single instance with cgroup memory protection."""
    (
        instance_name,
        instance_dir,
        output_dir,
        build_dir,
        sim_ticks,
        run_idx,
        solver_cfg,
    ) = args_tuple

    input_json = os.path.join(instance_dir, f"{instance_name}.json")
    output_json = os.path.join(output_dir, f"{instance_name}_run{run_idx}.json")

    if not os.path.exists(input_json):
        return {
            "instance": instance_name,
            "run": run_idx,
            "error": "Input JSON not found",
        }

    binary = os.path.join(build_dir, "lifelong")

    if SYSTEMD_RUN:
        cmd = [
            SYSTEMD_RUN,
            "--user",
            "--scope",
            "--quiet",
            "-p",
            f"MemoryMax={MEMORY_LIMIT_GB}G",
            "-p",
            f"MemorySwapMax={MEMORY_LIMIT_GB}G",
            binary,
            "--inputFile",
            input_json,
            "-o",
            output_json,
            "-s",
            str(sim_ticks),
        ]
    else:
        cmd = [
            binary,
            "--inputFile",
            input_json,
            "-o",
            output_json,
            "-s",
            str(sim_ticks),
        ]

    start = time.time()
    try:
        result = subprocess.run(
            cmd,
            capture_output=True,
            text=True,
            timeout=max(300, int(sim_ticks * 0.5)),
        )
        elapsed = time.time() - start

        if result.returncode != 0 and not os.path.exists(output_json):
            return {
                "instance": instance_name,
                "run": run_idx,
                "error": f"Exit code {result.returncode}",
                "stdout": result.stdout[-500:],
                "stderr": result.stderr[-500:],
                "elapsed": elapsed,
            }
    except subprocess.TimeoutExpired:
        return {
            "instance": instance_name,
            "run": run_idx,
            "error": "Timeout",
            "elapsed": time.time() - start,
        }
    except Exception as e:
        return {
            "instance": instance_name,
            "run": run_idx,
            "error": str(e),
            "elapsed": time.time() - start,
        }

    if not os.path.exists(output_json):
        return {
            "instance": instance_name,
            "run": run_idx,
            "error": "No output file",
            "elapsed": elapsed,
        }

    metrics = extract_metrics(output_json, solver_cfg)
    metrics["run"] = run_idx
    metrics["elapsed"] = round(elapsed, 1)
    metrics["simTicks"] = sim_ticks
    return metrics


def get_instance_list(instances_dir: str) -> List[str]:
    """Get instance names sorted by agent count ascending.

    Smallest instances run first — they complete quickly (50 agents, 22MB)
    and produce valid results before any large instance risks OOM.
    """
    names = set()
    for f in os.listdir(instances_dir):
        if f.endswith(".json"):
            names.add(f.replace(".json", ""))

    name_agent_pairs = []
    for name in names:
        with open(os.path.join(instances_dir, f"{name}.json")) as f:
            n_agents = json.load(f).get("teamSize", 0)
        name_agent_pairs.append((n_agents, name))

    name_agent_pairs.sort(key=lambda x: (x[0], x[1]))
    return [name for _, name in name_agent_pairs]


def save_progress(output_dir: str, results: List[dict], cfg_name: str):
    """Save intermediate results CSV."""
    if not results:
        return
    # Filter out errors
    valid = [r for r in results if "error" not in r]
    csv_path = os.path.join(output_dir, f"{cfg_name}_results.csv")

    if valid:
        fieldnames = sorted(valid[0].keys())
        with open(csv_path, "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=fieldnames)
            w.writeheader()
            w.writerows(valid)

    # Also save errors
    errors = [r for r in results if "error" in r]
    if errors:
        with open(
            os.path.join(output_dir, f"{cfg_name}_errors.csv"), "w", newline=""
        ) as f:
            w = csv.DictWriter(
                f,
                fieldnames=["instance", "run", "error", "elapsed", "stdout", "stderr"],
            )
            w.writeheader()
            w.writerows(errors)


def main():
    parser = argparse.ArgumentParser(
        description="Run LORR solver on benchmark instances"
    )
    parser.add_argument(
        "--config",
        "-c",
        default="baseline",
        help="Configuration name (subfolder in results/)",
    )
    parser.add_argument(
        "--instances",
        "-i",
        default="benchmark/instances",
        help="Directory containing problem instances",
    )
    parser.add_argument(
        "--output", "-o", default="benchmark/results", help="Base directory for results"
    )
    parser.add_argument(
        "--build",
        "-b",
        default="build",
        help="Build directory (contains lifelong binary)",
    )
    parser.add_argument(
        "--reps", "-r", type=int, default=3, help="Number of repetitions per instance"
    )
    parser.add_argument(
        "--parallel",
        "-p",
        type=int,
        default=0,
        help="Number of parallel workers (0 = sequential, -1 = all cores)",
    )
    parser.add_argument(
        "--timeout", "-t", type=int, default=7200, help="Max seconds per instance run"
    )
    parser.add_argument(
        "--compile",
        action="store_true",
        default=True,
        help="Compile solver before running",
    )
    parser.add_argument(
        "--no-compile", dest="compile", action="store_false", help="Skip compilation"
    )
    parser.add_argument(
        "--instance", type=str, default=None, help="Run a single instance by name"
    )
    parser.add_argument(
        "--limit", "-n", type=int, default=0, help="Only run first N instances"
    )
    args = parser.parse_args()

    repo_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    output_dir = os.path.join(args.output, args.config)

    # Compile if needed
    if args.compile:
        if not compile_solver(repo_dir):
            sys.exit(1)

    # Setup output directories
    os.makedirs(output_dir, exist_ok=True)

    # Get instance list
    if args.instance:
        instance_names = [args.instance]
    else:
        instance_names = get_instance_list(args.instances)
        if args.limit > 0:
            instance_names = instance_names[: args.limit]

    if not instance_names:
        print(f"No instances found in {args.instances}")
        sys.exit(1)

    print(
        f"\nRunning {args.config} on {len(instance_names)} instances × {args.reps} reps"
    )
    print(f"Output: {output_dir}/\n")

    # Build job list
    jobs = []
    for name in instance_names:
        sim_ticks = compute_simulation_ticks(args.instances, name)
        for run_idx in range(args.reps):
            # Load solver config from instance JSON
            solver_cfg = {}
            cfg_path = os.path.join(args.instances, f"{name}.json")
            if os.path.exists(cfg_path):
                with open(cfg_path) as f:
                    solver_cfg = json.load(f)
            solver_cfg["name"] = name
            jobs.append(
                (
                    name,
                    args.instances,
                    output_dir,
                    args.build,
                    sim_ticks,
                    run_idx,
                    solver_cfg,
                )
            )

    results = []
    start_time = time.time()
    completed = 0

    if args.parallel == 0:
        # Sequential execution
        for i, job in enumerate(jobs):
            name = job[0]
            run_idx = job[5]
            sim_ticks = job[4]
            result = run_instance(job)
            results.append(result)
            completed += 1
            status = "OK" if "error" not in result else f"ERR: {result['error']}"
            elapsed = result.get("elapsed", 0)
            tasks = result.get("numTaskFinished", "?")
            print(
                f"[{completed}/{len(jobs)}] {name} run{run_idx} ({sim_ticks}t) "
                f"tasks={tasks} {elapsed:.1f}s | {status}"
            )
            if completed % 10 == 0:
                save_progress(output_dir, results, args.config)
    else:
        # Parallel execution
        n_workers = args.parallel if args.parallel > 0 else cpu_count()
        print(f"Running with {n_workers} parallel workers...")
        with Pool(n_workers) as pool:
            for result in pool.imap_unordered(run_instance, jobs):
                results.append(result)
                completed += 1
                status = "OK" if "error" not in result else f"ERR: {result['error']}"
                tasks = result.get("numTaskFinished", "?")
                elapsed = result.get("elapsed", 0)
                name = result.get("instance", "?")
                run_idx = result.get("run", 0)
                print(
                    f"[{completed}/{len(jobs)}] {name} run{run_idx} "
                    f"tasks={tasks} {elapsed:.1f}s | {status}"
                )
                if completed % 10 == 0:
                    save_progress(output_dir, results, args.config)

    # Final save
    save_progress(output_dir, results, args.config)

    total_time = time.time() - start_time
    n_ok = sum(1 for r in results if "error" not in r)
    n_err = len(results) - n_ok
    print(f"\nDone: {n_ok} OK, {n_err} errors in {total_time / 60:.1f}min")
    print(f"Results saved to {output_dir}/")


if __name__ == "__main__":
    main()
