#!/usr/bin/env python3
"""
Phase D / Commit 4: Offline global parameter optimizer using Optuna.
Tunes scheduler hyperparameters against the compiled simulator.
Per guidance_cost_map_learning_plan.md §10.

Usage:
    pip install optuna
    python tools/guidance/optimize_globals.py \
        --binary ./docker-build/lifelong \
        --problems example_problems/random.domain/random_32_32_20_100.json \
                   example_problems/warehouse.domain/warehouse_small_200.json \
        --ticks 1000 \
        --n-trials 50 \
        --output guidance_assets/optimized_globals.json
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile
from pathlib import Path

try:
    import optuna
except ImportError:
    print("ERROR: optuna not installed. Run: pip install optuna")
    sys.exit(1)


def run_benchmark(binary: str, problem: str, ticks: int,
                  asset_path: str | None, timeout: int = 300) -> int:
    """Run a single benchmark and return numTaskFinished."""
    with tempfile.NamedTemporaryFile(suffix=".json", delete=False) as f:
        out_path = f.name

    cmd = [
        binary,
        "--inputFile", problem,
        "-o", out_path,
        "-s", str(ticks),
        "-c", "3",
    ]

    try:
        subprocess.run(
            cmd, timeout=timeout,
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
        )
        with open(out_path) as f:
            result = json.load(f)
        return result.get("numTaskFinished", 0)
    except (subprocess.TimeoutExpired, FileNotFoundError, json.JSONDecodeError) as e:
        print(f"  WARNING: benchmark failed: {e}")
        return 0
    finally:
        if os.path.exists(out_path):
            os.unlink(out_path)


def write_asset(path: str, params: dict, map_name: str = "global"):
    """Write a guidance asset JSON file."""
    n_regions = params["grid_rows"] * params["grid_cols"]
    asset = {
        "version": 1,
        "map_name": map_name,
        "map_fingerprint": "",  # Empty = match any map
        "grid_rows": params["grid_rows"],
        "grid_cols": params["grid_cols"],
        "pickup_region_bias": [0.0] * n_regions,
        "delivery_region_bias": [0.0] * n_regions,
        "lambda_region_bias": 0.0,  # No region bias yet (global only)
        "lambda_live_goal_density": params["lambda_live_goal_density"],
        "congestion_radius": params["congestion_radius"],
        "congestion_penalty": params["congestion_penalty"],
        "bottleneck_penalty": params["bottleneck_penalty"],
        "degree1_bottleneck_weight": params["degree1_weight"],
        "degree2_bottleneck_weight": params["degree2_weight"],
    }
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w") as f:
        json.dump(asset, f, indent=2)


def objective(trial, args):
    """Optuna objective: maximize total numTaskFinished across problems."""
    params = {
        "grid_rows": 6,
        "grid_cols": 6,
        "congestion_radius": trial.suggest_int("congestion_radius", 3, 10),
        "congestion_penalty": trial.suggest_int("congestion_penalty", 1, 8),
        "bottleneck_penalty": trial.suggest_int("bottleneck_penalty", 0, 6),
        "degree1_weight": trial.suggest_float("degree1_weight", 0.0, 6.0),
        "degree2_weight": trial.suggest_float("degree2_weight", 0.0, 4.0),
        "lambda_live_goal_density": trial.suggest_float(
            "lambda_live_goal_density", 0.5, 3.0),
    }

    # Write asset for each problem map.
    # For global parameter tuning, we use a single asset with empty fingerprint.
    asset_dir = os.path.join(args.work_dir, "guidance_assets")
    os.makedirs(asset_dir, exist_ok=True)

    total_tasks = 0
    for problem in args.problems:
        # Extract map name from problem path.
        map_name = Path(problem).stem
        asset_path = os.path.join(asset_dir, f"{map_name}.json")
        write_asset(asset_path, params, map_name)

        tasks = run_benchmark(
            args.binary, problem, args.ticks,
            asset_path, timeout=args.timeout)
        total_tasks += tasks
        print(f"  {map_name}: {tasks} tasks")

    print(f"  TOTAL: {total_tasks}")
    return total_tasks


def main():
    parser = argparse.ArgumentParser(
        description="Optimize scheduler global parameters with Optuna")
    parser.add_argument("--binary", required=True,
                        help="Path to compiled lifelong binary")
    parser.add_argument("--problems", nargs="+", required=True,
                        help="Problem JSON files to benchmark")
    parser.add_argument("--ticks", type=int, default=1000,
                        help="Simulation ticks per run")
    parser.add_argument("--n-trials", type=int, default=50,
                        help="Number of Optuna trials")
    parser.add_argument("--timeout", type=int, default=300,
                        help="Timeout per benchmark run (seconds)")
    parser.add_argument("--output", default="guidance_assets/optimized.json",
                        help="Output asset JSON path")
    parser.add_argument("--work-dir", default=".",
                        help="Working directory for temp assets")
    args = parser.parse_args()

    # Verify binary exists.
    if not os.path.exists(args.binary):
        print(f"ERROR: binary not found: {args.binary}")
        sys.exit(1)

    # Run optimization.
    study = optuna.create_study(direction="maximize")
    study.optimize(lambda trial: objective(trial, args), n_trials=args.n_trials)

    # Export best parameters.
    best = study.best_trial
    print(f"\n=== Best Trial ===")
    print(f"  Score: {best.value}")
    print(f"  Params: {best.params}")

    best_params = {
        "grid_rows": 6,
        "grid_cols": 6,
        "congestion_radius": best.params["congestion_radius"],
        "congestion_penalty": best.params["congestion_penalty"],
        "bottleneck_penalty": best.params["bottleneck_penalty"],
        "degree1_weight": best.params["degree1_weight"],
        "degree2_weight": best.params["degree2_weight"],
        "lambda_live_goal_density": best.params["lambda_live_goal_density"],
    }

    write_asset(args.output, best_params, "optimized_global")
    print(f"  Asset saved to: {args.output}")


if __name__ == "__main__":
    main()
