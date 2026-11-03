#!/usr/bin/env python3
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from pathlib import Path


def parse_int(value: str) -> int:
    try:
        return int(float(value))
    except ValueError:
        return 0


def parse_float(value: str) -> float:
    try:
        return float(value)
    except ValueError:
        return 0.0


def mean(values: list[float]) -> float:
    if not values:
        return 0.0
    return sum(values) / len(values)


def load_episode_rows(output_root: Path) -> dict[str, list[dict[str, str]]]:
    rows_by_case: dict[str, list[dict[str, str]]] = defaultdict(list)
    for log_path in sorted(output_root.glob("host_r*/logs/*.stdout.log")):
        case_id = log_path.stem.replace(".stdout", "")
        for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines():
            if "[LORR_EXTERNAL_PLANNER_EPISODE]" not in line:
                continue
            row: dict[str, str] = {}
            for token in line.split()[1:]:
                if "=" not in token:
                    continue
                key, value = token.split("=", 1)
                row[key] = value
            if row.get("profile") == "arena_balanced":
                rows_by_case[case_id].append(row)
    return rows_by_case


def render_bucket(rows: list[dict[str, str]]) -> list[str]:
    planner_ms = [parse_float(row.get("planner_ms", "0")) for row in rows]
    active_slots = [parse_int(row.get("active_slots", "0")) for row in rows]
    actionful_ratio = []
    acceptance_ratio = []
    blocked_ratio = []
    for row in rows:
        active = max(1, parse_int(row.get("active_slots", "0")))
        requested = parse_int(row.get("requested_fw", "0"))
        actionful = parse_int(row.get("actionful_slots", "0"))
        accepted = parse_int(row.get("accepted_fw", "0"))
        blocked = parse_int(row.get("blocked_fw", "0"))
        actionful_ratio.append(actionful / active)
        acceptance_ratio.append(1.0 if requested == 0 else accepted / requested)
        blocked_ratio.append(0.0 if requested == 0 else blocked / requested)

    return [
        f"- count: `{len(rows)}`",
        "- mean planner_ms/active_slots/actionful_ratio/acceptance_ratio/blocked_ratio: "
        f"`{mean(planner_ms):.3f} / {mean(active_slots):.3f} / {mean(actionful_ratio):.3f} / {mean(acceptance_ratio):.3f} / {mean(blocked_ratio):.3f}`",
    ]


def build_report(output_root: Path) -> str:
    rows_by_case = load_episode_rows(output_root)
    lines = ["# Arena-Balanced Shadow Triage", ""]
    lines.append(f"- output root: `{output_root}`")
    lines.append("")
    if not rows_by_case:
        lines.append("- no `arena_balanced` episodes found")
        lines.append("")
        return "\n".join(lines)

    for case_id in sorted(rows_by_case):
        rows = rows_by_case[case_id]
        fallback_rows = [row for row in rows if row.get("used_facade") == "0"]
        success_rows = [row for row in rows if row.get("used_facade") == "1"]
        bucket_counts = Counter(row.get("shadow_reason", "n/a") for row in fallback_rows)

        lines.append(f"## {case_id}")
        lines.append("")
        lines.append(f"- total arena episodes: `{len(rows)}`")
        lines.append(f"- success episodes: `{len(success_rows)}`")
        lines.append(f"- fallback episodes: `{len(fallback_rows)}`")
        lines.append(f"- fallback shadow buckets: `{dict(bucket_counts)}`")
        lines.append("")

        if success_rows:
            lines.append("### Accepted")
            lines.extend(render_bucket(success_rows))
            lines.append("")

        if fallback_rows:
            lines.append("### Fallback Buckets")
            lines.append("")
            for bucket_name in sorted(bucket_counts):
                bucket_rows = [
                    row for row in fallback_rows if row.get("shadow_reason", "n/a") == bucket_name
                ]
                lines.append(f"#### {bucket_name}")
                lines.extend(render_bucket(bucket_rows))
                lines.append("")

    lines.append("## Interpretation")
    lines.append("")
    lines.append(
        "- A selector/gate is only promising if fallback buckets are narrow and the accepted episodes still look materially healthier than the rejected ones."
    )
    lines.append(
        "- If accepted episodes remain very expensive or do not convert into throughput, splitting low-actionful buckets alone is not enough to justify runtime promotion."
    )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--output-md", required=True)
    args = parser.parse_args()

    output_root = Path(args.output_root)
    report = build_report(output_root)
    output_path = Path(args.output_md)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(report, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
