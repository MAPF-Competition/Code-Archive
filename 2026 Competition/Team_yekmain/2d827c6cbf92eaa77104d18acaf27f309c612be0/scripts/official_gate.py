#!/usr/bin/env python3
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys


CASES = [
    ("brc202d_500", "example_problems/game.domain/brc202d_500.json"),
    ("paris_1_256_250", "example_problems/city.domain/paris_1_256_250.json"),
    ("random_32_32_20_100", "example_problems/random.domain/random_32_32_20_100.json"),
    ("sortation_large_2000", "example_problems/warehouse.domain/sortation_large_2000.json"),
    ("warehouse_large_5000", "example_problems/warehouse.domain/warehouse_large_5000.json"),
]


def run_case(binary: Path, problem: str, output_path: Path, log_path: Path, file_storage: str | None) -> int:
    env = os.environ.copy()
    env.setdefault("LORR_PROFILE", "1")
    cmd = [str(binary), "--inputFile", problem, "-o", str(output_path)]
    if file_storage:
        cmd.extend(["--fileStoragePath", file_storage])
    with log_path.open("w", encoding="utf-8") as log_handle:
        completed = subprocess.run(cmd, stdout=log_handle, stderr=subprocess.STDOUT, check=False, env=env)
    return completed.returncode


def load_metrics(path: Path) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    runtime = data.get("runtimeStats", {})
    return {
        "numTaskFinished": data.get("numTaskFinished", -1),
        "numPlannerErrors": data.get("numPlannerErrors", -1),
        "numScheduleErrors": data.get("numScheduleErrors", -1),
        "avgSchedulerMs": runtime.get("avgSchedulerMs", -1),
        "avgPlannerMs": runtime.get("avgPlannerMs", -1),
        "waitRatio": runtime.get("waitRatio", -1),
        "deadlockEpisodes": runtime.get("deadlockEpisodes", -1),
        "repeatedZeroAssignmentEpisodes": runtime.get("repeatedZeroAssignmentEpisodes", -1),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Run the official 5-map LoRR gate.")
    parser.add_argument("--binary", default="./build/lifelong")
    parser.add_argument("--results-dir", default="benchmarks/results_official_gate")
    parser.add_argument("--control-dir", default="", help="Optional directory with control JSON outputs for comparison")
    parser.add_argument("--file-storage-path", default="", help="Optional fileStoragePath for offline assets")
    parser.add_argument("--summary-json", default="", help="Optional explicit path for the aggregate gate summary JSON")
    args = parser.parse_args()

    binary = Path(args.binary)
    results_dir = Path(args.results_dir)
    results_dir.mkdir(parents=True, exist_ok=True)

    control_dir = Path(args.control_dir) if args.control_dir else None
    total_finished = 0
    control_total = 0
    gate_failed = False
    case_summaries: list[dict] = []

    print("case,status,numTaskFinished,numPlannerErrors,numScheduleErrors,avgSchedulerMs,avgPlannerMs,waitRatio,deadlockEpisodes,repeatedZeroAssignmentEpisodes,controlNumTaskFinished")
    for case_name, problem in CASES:
        output_path = results_dir / f"{case_name}.json"
        log_path = results_dir / f"{case_name}.log"
        rc = run_case(binary, problem, output_path, log_path, args.file_storage_path or None)
        if rc != 0 or not output_path.exists():
            print(f"{case_name},FAIL,-1,-1,-1,-1,-1,-1,-1,-1,-1")
            gate_failed = True
            case_summaries.append(
                {
                    "case": case_name,
                    "status": "FAIL",
                    "returnCode": rc,
                    "problem": problem,
                    "numTaskFinished": -1,
                    "numPlannerErrors": -1,
                    "numScheduleErrors": -1,
                    "avgSchedulerMs": -1,
                    "avgPlannerMs": -1,
                    "waitRatio": -1,
                    "deadlockEpisodes": -1,
                    "repeatedZeroAssignmentEpisodes": -1,
                    "controlNumTaskFinished": -1,
                }
            )
            continue

        metrics = load_metrics(output_path)
        total_finished += metrics["numTaskFinished"]

        control_score = -1
        if control_dir is not None:
            control_path = control_dir / f"{case_name}.json"
            if control_path.exists():
                control_metrics = load_metrics(control_path)
                control_score = control_metrics["numTaskFinished"]
                control_total += control_score

        if case_name in {"sortation_large_2000", "warehouse_large_5000"} and metrics["repeatedZeroAssignmentEpisodes"] > 0:
            gate_failed = True
        if metrics["numPlannerErrors"] > 0 or metrics["numScheduleErrors"] > 0:
            gate_failed = True

        case_summary = {
            "case": case_name,
            "status": "OK",
            "returnCode": rc,
            "problem": problem,
            "controlNumTaskFinished": control_score,
        }
        case_summary.update(metrics)
        case_summaries.append(case_summary)

        print(
            f"{case_name},OK,{metrics['numTaskFinished']},{metrics['numPlannerErrors']},{metrics['numScheduleErrors']},"
            f"{metrics['avgSchedulerMs']:.2f},{metrics['avgPlannerMs']:.2f},{metrics['waitRatio']:.4f},"
            f"{metrics['deadlockEpisodes']},{metrics['repeatedZeroAssignmentEpisodes']},{control_score}"
        )

    if control_dir is not None and total_finished < control_total:
        gate_failed = True

    print(f"TOTAL,OK,{total_finished},-,-,-,-,-,-,-,{control_total if control_dir is not None else -1}")
    summary = {
        "binary": str(binary),
        "resultsDir": str(results_dir),
        "controlDir": str(control_dir) if control_dir is not None else "",
        "fileStoragePath": args.file_storage_path,
        "gateFailed": gate_failed,
        "totalNumTaskFinished": total_finished,
        "controlTotalNumTaskFinished": control_total if control_dir is not None else None,
        "cases": case_summaries,
    }
    summary_path = Path(args.summary_json) if args.summary_json else results_dir / "summary.json"
    summary_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return 1 if gate_failed else 0


if __name__ == "__main__":
    sys.exit(main())
