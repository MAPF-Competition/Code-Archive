#!/usr/bin/env python3
"""Parse LoRR result JSON files and extract completed-task counts."""

from __future__ import annotations

import argparse
import json
import sys
from collections import deque
from pathlib import Path
from typing import Any

from experiment_common import write_json

COMPLETED_KEY_NAMES = {
    "numtaskfinished",
    "numtasksfinished",
    "taskfinished",
    "tasksfinished",
    "completedtasks",
    "taskscompleted",
    "completedtaskcount",
    "finishedtaskcount",
    "numcompletedtasks",
    "numfinishedtasks",
    "taskscompletedcount",
    "taskcompletedcount",
    "tasksdone",
    "taskscompletedtotal",
    "taskscompletedsofar",
    "tasks_completed",
    "tasksfinishedtotal",
    "tasks_completed_total",
    "tasksfinishedcount",
    "tasks_completed_count",
}


def normalize_key(key: str) -> str:
    return "".join(ch for ch in key.lower() if ch.isalnum())


def int_like(value: Any) -> int | None:
    if isinstance(value, bool):
        return None
    if isinstance(value, int):
        return value if value >= 0 else None
    if isinstance(value, float):
        if value.is_integer() and value >= 0:
            return int(value)
        return None
    if isinstance(value, str):
        stripped = value.strip()
        if not stripped:
            return None
        try:
            as_float = float(stripped)
        except ValueError:
            return None
        if as_float.is_integer() and as_float >= 0:
            return int(as_float)
    return None


def parse_completed_tasks_from_data(data: Any) -> tuple[int | None, str | None]:
    """Return (completed_tasks, source_path) or (None, None).

    The parser deliberately requires a plausible summary key. It does not derive
    a fabricated count from event arrays or task arrays whose schema may vary.
    """
    queue: deque[tuple[Any, str]] = deque([(data, "$")])
    while queue:
        node, path = queue.popleft()
        if isinstance(node, dict):
            for key, value in node.items():
                normalized = normalize_key(str(key))
                if normalized in {normalize_key(name) for name in COMPLETED_KEY_NAMES}:
                    count = int_like(value)
                    if count is not None:
                        return count, f"{path}.{key}"
                child_path = f"{path}.{key}"
                if isinstance(value, (dict, list)):
                    queue.append((value, child_path))
        elif isinstance(node, list):
            for idx, value in enumerate(node):
                if isinstance(value, (dict, list)):
                    queue.append((value, f"{path}[{idx}]"))
    return None, None


def parse_result_file(path: Path) -> dict[str, Any]:
    result: dict[str, Any] = {
        "output_path": str(path),
        "parse_success": False,
        "completed_tasks": None,
        "source_path": None,
        "error": None,
    }
    try:
        with path.open("r", encoding="utf-8") as handle:
            data = json.load(handle)
    except FileNotFoundError:
        result["error"] = "output file not found"
        return result
    except json.JSONDecodeError as exc:
        result["error"] = f"invalid JSON: {exc}"
        return result
    except OSError as exc:
        result["error"] = f"cannot read output file: {exc}"
        return result

    count, source = parse_completed_tasks_from_data(data)
    if count is None:
        result["error"] = "completed task count not found under a plausible summary key"
        return result
    result.update({"parse_success": True, "completed_tasks": count, "source_path": source, "error": None})
    return result


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="Extract completed-task count from a LoRR output JSON file.")
    parser.add_argument("output_json", type=Path, help="LoRR output JSON path")
    parser.add_argument("--result-json", type=Path, help="Optional path to write parser result JSON")
    parser.add_argument("--json", action="store_true", help="Print the full parser result as JSON")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    result = parse_result_file(args.output_json)
    if args.result_json:
        write_json(args.result_json, result)
    if args.json:
        print(json.dumps(result, indent=2, sort_keys=True))
    else:
        if result["parse_success"]:
            print(result["completed_tasks"])
        else:
            print(f"ERROR: {result['error']}", file=sys.stderr)
    return 0 if result["parse_success"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
