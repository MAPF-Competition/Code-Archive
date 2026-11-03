#!/usr/bin/env python3
import argparse
import json
import math
import os
import statistics
import subprocess
import time
from pathlib import Path


CASES = [
    ("random", "example_problems/random.domain/random_32_32_20_100.json"),
    ("warehouse_small", "example_problems/warehouse.domain/warehouse_small_200.json"),
    ("paris", "example_problems/city.domain/paris_1_256_250.json"),
    ("game", "example_problems/game.domain/brc202d_500.json"),
]


def run_case(binary: Path, input_file: str, output_file: Path, makespan: int, mode: str, profile: bool) -> tuple[float, int]:
    env = os.environ.copy()
    # NOTE: The C++ entry does not currently branch on LORR_PLANNER_MODE.
    # Keep this script meaningful by mapping modes to concrete runtime overrides.
    mode = mode.upper().strip()
    if mode == "A":
        env["LORR_ASTAR_MAX_EXPANSIONS"] = "6000"
        env["LORR_MAX_GUIDE_UPDATES"] = "128"
        env["LORR_DISABLE_REPAIR"] = "1"
    elif mode == "B":
        env["LORR_ASTAR_MAX_EXPANSIONS"] = "12000"
        env["LORR_MAX_GUIDE_UPDATES"] = "256"
        # repair enabled
    elif mode == "C":
        env["LORR_ASTAR_MAX_EXPANSIONS"] = "9000"
        env["LORR_MAX_GUIDE_UPDATES"] = "192"
        # repair enabled (more conservative guide updates)
    else:
        # Unknown mode: keep defaults (and still label outputs with the mode).
        pass
    env["LORR_PROFILE"] = "1" if profile else "0"
    if output_file.exists():
        output_file.unlink()

    cmd = [str(binary), "--inputFile", input_file, "-s", str(makespan), "-o", str(output_file)]
    start = time.time()
    completed = subprocess.run(cmd, env=env, check=False)
    return time.time() - start, completed.returncode


def parse_metrics(path: Path) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    return {
        "numTaskFinished": data.get("numTaskFinished", -1),
        "makespan": data.get("makespan", -1),
        "numEntryTimeouts": data.get("numEntryTimeouts", -1),
        "numPlannerErrors": data.get("numPlannerErrors", -1),
        "numScheduleErrors": data.get("numScheduleErrors", -1),
    }


def try_parse_metrics(path: Path) -> dict | None:
    if not path.exists():
        return None
    try:
        return parse_metrics(path)
    except (json.JSONDecodeError, OSError):
        return None


def summarize(values: list[int]) -> tuple[float, float]:
    if not values:
        return -1.0, 0.0
    if len(values) == 1:
        return float(values[0]), 0.0
    return statistics.mean(values), statistics.pstdev(values)


def main() -> None:
    parser = argparse.ArgumentParser(description="Run LoRR benchmark cases across planner modes.")
    parser.add_argument("--binary", default="./build/lifelong", help="Path to lifelong binary")
    parser.add_argument("--results-dir", default="benchmarks/results", help="Directory for outputs")
    parser.add_argument("--modes", default="A,B,C", help="Comma-separated planner modes")
    parser.add_argument("--makespan", type=int, default=500, help="Simulation horizon (-s)")
    parser.add_argument("--repeats", type=int, default=1, help="Repeat each case this many times")
    parser.add_argument("--profile", action="store_true", help="Enable planner profile logs")
    args = parser.parse_args()

    binary = Path(args.binary)
    results_dir = Path(args.results_dir)
    results_dir.mkdir(parents=True, exist_ok=True)

    modes = [m.strip().upper() for m in args.modes.split(",") if m.strip()]
    print("mode,repeat,case,status,numTaskFinished,makespan,numEntryTimeouts,numPlannerErrors,numScheduleErrors,elapsedSec,returnCode")

    for mode in modes:
        aggregate_scores: list[int] = []
        case_history: dict[str, list[int]] = {case_name: [] for case_name, _ in CASES}

        for repeat in range(1, args.repeats + 1):
            total_finished = 0
            for case_name, input_file in CASES:
                suffix = f"_mode_{mode}_r{repeat}"
                output_file = results_dir / f"{case_name}{suffix}.json"
                elapsed, return_code = run_case(binary, input_file, output_file, args.makespan, mode, args.profile)
                metrics = try_parse_metrics(output_file)

                if metrics is not None:
                    total_finished += metrics["numTaskFinished"]
                    case_history[case_name].append(metrics["numTaskFinished"])
                    status = "OK" if return_code == 0 else "OK_WITH_RC"
                else:
                    status = "FAIL"
                    metrics = {
                        "numTaskFinished": -1,
                        "makespan": -1,
                        "numEntryTimeouts": -1,
                        "numPlannerErrors": -1,
                        "numScheduleErrors": -1,
                    }

                print(
                    f"{mode},{repeat},{case_name},{status},{metrics['numTaskFinished']},{metrics['makespan']},"
                    f"{metrics['numEntryTimeouts']},{metrics['numPlannerErrors']},{metrics['numScheduleErrors']},"
                    f"{elapsed:.2f},{return_code}"
                )

            aggregate_scores.append(total_finished)
            print(f"{mode},{repeat},TOTAL,OK,{total_finished},-,-,-,-,-,-")

        avg_total, std_total = summarize(aggregate_scores)
        print(f"{mode},AVG,TOTAL,OK,{avg_total:.2f},-,-,-,-,std={std_total:.2f},-")
        for case_name, _ in CASES:
            avg_case, std_case = summarize(case_history[case_name])
            print(f"{mode},AVG,{case_name},OK,{avg_case:.2f},-,-,-,-,std={std_case:.2f},-")


if __name__ == "__main__":
    main()
