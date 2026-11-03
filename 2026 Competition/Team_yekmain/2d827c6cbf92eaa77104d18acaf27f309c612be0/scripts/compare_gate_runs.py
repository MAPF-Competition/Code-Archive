#!/usr/bin/env python3
import argparse
import json
import sys
from pathlib import Path


CASES = [
    "brc202d_500",
    "paris_1_256_250",
    "random_32_32_20_100",
    "sortation_large_2000",
    "warehouse_large_5000",
]


def load_case_metrics(path: Path) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    runtime = data.get("runtimeStats", {})
    return {
        "status": "OK",
        "numTaskFinished": data.get("numTaskFinished", -1),
        "numPlannerErrors": data.get("numPlannerErrors", -1),
        "numScheduleErrors": data.get("numScheduleErrors", -1),
        "avgSchedulerMs": runtime.get("avgSchedulerMs", -1),
        "avgPlannerMs": runtime.get("avgPlannerMs", -1),
        "waitRatio": runtime.get("waitRatio", -1),
        "deadlockEpisodes": runtime.get("deadlockEpisodes", -1),
        "repeatedZeroAssignmentEpisodes": runtime.get("repeatedZeroAssignmentEpisodes", -1),
    }


def load_run(results_dir: Path) -> dict:
    summary_path = results_dir / "summary.json"
    if summary_path.exists():
        data = json.loads(summary_path.read_text(encoding="utf-8"))
        cases = {entry["case"]: entry for entry in data.get("cases", [])}
        total = data.get("totalNumTaskFinished")
        if total is None:
            total = sum(max(0, cases.get(case, {}).get("numTaskFinished", -1)) for case in CASES)
        return {
            "gateFailed": data.get("gateFailed", False),
            "totalNumTaskFinished": total,
            "cases": cases,
        }

    cases: dict[str, dict] = {}
    gate_failed = False
    total = 0
    for case in CASES:
        case_path = results_dir / f"{case}.json"
        if not case_path.exists():
            cases[case] = {
                "case": case,
                "status": "FAIL",
                "numTaskFinished": -1,
                "numPlannerErrors": -1,
                "numScheduleErrors": -1,
                "avgSchedulerMs": -1,
                "avgPlannerMs": -1,
                "waitRatio": -1,
                "deadlockEpisodes": -1,
                "repeatedZeroAssignmentEpisodes": -1,
            }
            gate_failed = True
            continue

        metrics = load_case_metrics(case_path)
        metrics["case"] = case
        cases[case] = metrics
        total += max(0, metrics["numTaskFinished"])
        if metrics["numPlannerErrors"] > 0 or metrics["numScheduleErrors"] > 0:
            gate_failed = True
        if case in {"sortation_large_2000", "warehouse_large_5000"} and metrics["repeatedZeroAssignmentEpisodes"] > 0:
            gate_failed = True

    return {
        "gateFailed": gate_failed,
        "totalNumTaskFinished": total,
        "cases": cases,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Compare two LoRR official gate result directories.")
    parser.add_argument("--baseline", required=True, help="Baseline results directory")
    parser.add_argument("--candidate", required=True, help="Candidate results directory")
    parser.add_argument("--strict", action="store_true", help="Exit non-zero when candidate regresses or fails the gate")
    args = parser.parse_args()

    baseline = load_run(Path(args.baseline))
    candidate = load_run(Path(args.candidate))

    print(
        "case,baselineTasks,candidateTasks,deltaTasks,baselineWaitRatio,candidateWaitRatio,"
        "baselineAvgPlannerMs,candidateAvgPlannerMs,baselineZeroAssign,candidateZeroAssign,"
        "baselineDeadlocks,candidateDeadlocks"
    )
    for case in CASES:
        base_case = baseline["cases"].get(case, {})
        cand_case = candidate["cases"].get(case, {})
        base_tasks = base_case.get("numTaskFinished", -1)
        cand_tasks = cand_case.get("numTaskFinished", -1)
        delta_tasks = cand_tasks - base_tasks if base_tasks >= 0 and cand_tasks >= 0 else -1
        print(
            f"{case},{base_tasks},{cand_tasks},{delta_tasks},"
            f"{base_case.get('waitRatio', -1):.4f},{cand_case.get('waitRatio', -1):.4f},"
            f"{base_case.get('avgPlannerMs', -1):.2f},{cand_case.get('avgPlannerMs', -1):.2f},"
            f"{base_case.get('repeatedZeroAssignmentEpisodes', -1)},{cand_case.get('repeatedZeroAssignmentEpisodes', -1)},"
            f"{base_case.get('deadlockEpisodes', -1)},{cand_case.get('deadlockEpisodes', -1)}"
        )

    baseline_total = baseline["totalNumTaskFinished"]
    candidate_total = candidate["totalNumTaskFinished"]
    print(f"TOTAL,{baseline_total},{candidate_total},{candidate_total - baseline_total},-,-,-,-,-,-,-,-")

    if not args.strict:
        return 0

    if candidate["gateFailed"]:
        return 1
    if candidate_total < baseline_total:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
