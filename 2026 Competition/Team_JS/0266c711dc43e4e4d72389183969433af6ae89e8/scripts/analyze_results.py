#!/usr/bin/env python3
"""Summarize local LoRR smoke outputs."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path


def find_summaries(root: Path, exclude: Path | None = None) -> list[dict]:
    rows = []
    exclude_resolved = exclude.resolve() if exclude else None
    for path in sorted(root.rglob("summary.json")):
        if exclude_resolved and path.resolve() == exclude_resolved:
            continue
        row = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(row.get("metrics"), dict) or row.get("returncode") is None:
            continue
        rows.append(row)
    for path in sorted(root.rglob("output.json")):
        metrics = json.loads(path.read_text(encoding="utf-8"))
        if not isinstance(metrics, dict) or "numTaskFinished" not in metrics:
            continue
        run_dir = path.parent
        returncode_path = run_dir / "returncode.txt"
        elapsed_path = run_dir / "elapsed_sec.txt"
        returncode = int(returncode_path.read_text(encoding="utf-8").strip()) if returncode_path.exists() else 0
        elapsed = float(elapsed_path.read_text(encoding="utf-8").strip()) if elapsed_path.exists() else None
        rows.append(
            {
                "run_id": run_dir.name,
                "input": None,
                "returncode": returncode,
                "elapsed_sec": elapsed,
                "metrics": metrics,
                "output_valid": returncode == 0,
            }
        )
    return rows


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("result_dir", type=Path)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    rows = find_summaries(args.result_dir, args.out)
    compact = []
    for row in rows:
        metrics = row.get("metrics") or {}
        output_valid = row.get("output_valid")
        if output_valid is None:
            output_valid = bool(metrics) and row.get("returncode") == 0
        compact.append(
            {
                "run_id": row.get("run_id"),
                "input": row.get("input"),
                "returncode": row.get("returncode"),
                "elapsed_sec": row.get("elapsed_sec"),
                "numTaskFinished": metrics.get("numTaskFinished"),
                "numPlannerErrors": metrics.get("numPlannerErrors"),
                "numScheduleErrors": metrics.get("numScheduleErrors"),
                "numEntryTimeouts": metrics.get("numEntryTimeouts"),
                "timed_out": bool(row.get("timed_out")),
                "output_valid": output_valid,
            }
        )

    failed = [row for row in compact if row.get("returncode") != 0 or not row.get("output_valid")]
    summary = {
        "result_dir": str(args.result_dir),
        "num_runs": len(compact),
        "failed_runs": len(failed),
        "total_numTaskFinished": sum((row.get("numTaskFinished") or 0) for row in compact),
        "runs": compact,
    }

    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8")
        csv_path = args.out.with_suffix(".csv")
        if compact:
            with csv_path.open("w", newline="", encoding="utf-8") as fh:
                writer = csv.DictWriter(fh, fieldnames=list(compact[0].keys()), lineterminator="\n")
                writer.writeheader()
                writer.writerows(compact)

    print(json.dumps(summary, indent=2, sort_keys=True))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
