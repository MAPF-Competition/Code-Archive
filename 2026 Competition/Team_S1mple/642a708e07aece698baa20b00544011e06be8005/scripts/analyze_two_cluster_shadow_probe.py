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


def parse_records(output_root: Path) -> dict[str, list[dict[str, str]]]:
    records_by_case: dict[str, list[dict[str, str]]] = defaultdict(list)
    for log_path in sorted(output_root.glob("host_r*/logs/*.stdout.log")):
        case_id = log_path.stem.replace(".stdout", "")
        for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines():
            if "[LORR_EXTERNAL_PLANNER_EPISODE]" not in line:
                continue
            data: dict[str, str] = {}
            for token in line.split()[1:]:
                if "=" not in token:
                    continue
                key, value = token.split("=", 1)
                data[key] = value
            if data.get("two_cluster_shadow_probe") == "1":
                records_by_case[case_id].append(data)
    return records_by_case


def mean(values: list[float]) -> float:
    if not values:
        return 0.0
    return sum(values) / len(values)


def render_case(case_id: str, records: list[dict[str, str]]) -> list[str]:
    improved = [row for row in records if row.get("two_cluster_shadow_improved_probe") == "1"]
    baseline_actionful = [parse_int(row["two_cluster_shadow_baseline_actionful"]) for row in records]
    baseline_accepted = [
        parse_int(row["two_cluster_shadow_baseline_accepted_fw"]) for row in records
    ]
    baseline_blocked = [
        parse_int(row["two_cluster_shadow_baseline_blocked_fw"]) for row in records
    ]
    repair_actionful = [parse_int(row["two_cluster_shadow_repair_actionful"]) for row in records]
    repair_accepted = [parse_int(row["two_cluster_shadow_repair_accepted_fw"]) for row in records]
    repair_blocked = [parse_int(row["two_cluster_shadow_repair_blocked_fw"]) for row in records]
    delta_actionful = [repair - base for base, repair in zip(baseline_actionful, repair_actionful)]
    delta_accepted = [repair - base for base, repair in zip(baseline_accepted, repair_accepted)]
    delta_blocked = [repair - base for base, repair in zip(baseline_blocked, repair_blocked)]
    shape_counts = Counter(
        (
            parse_int(row.get("windowed_subset_focus_agents", "0")),
            parse_int(row.get("windowed_subset_unresolved_forward_agents", "0")),
            parse_int(row.get("windowed_subset_cluster_count", "0")),
            parse_int(row.get("windowed_subset_max_cluster_size", "0")),
        )
        for row in records
    )

    lines = [f"## {case_id}", ""]
    lines.append(f"- probes: `{len(records)}`")
    lines.append(f"- improved probes: `{len(improved)}`")
    lines.append(f"- improved share: `{(len(improved) / len(records)) if records else 0.0:.3f}`")
    lines.append(
        "- baseline mean actionful/accepted/blocked: "
        f"`{mean(baseline_actionful):.3f} / {mean(baseline_accepted):.3f} / {mean(baseline_blocked):.3f}`"
    )
    lines.append(
        "- repair mean actionful/accepted/blocked: "
        f"`{mean(repair_actionful):.3f} / {mean(repair_accepted):.3f} / {mean(repair_blocked):.3f}`"
    )
    lines.append(
        "- delta mean actionful/accepted/blocked: "
        f"`{mean(delta_actionful):.3f} / {mean(delta_accepted):.3f} / {mean(delta_blocked):.3f}`"
    )
    lines.append(
        "- shape distribution (focus, unresolved, clusters, max_cluster): "
        f"`{dict(shape_counts)}`"
    )
    lines.append("")
    return lines


def build_report(output_root: Path) -> str:
    records_by_case = parse_records(output_root)
    lines = ["# Two-Cluster Shadow Probe Report", ""]
    lines.append(f"- output root: `{output_root}`")
    lines.append("")
    if not records_by_case:
        lines.append("- no `two_cluster_shadow_probe=1` episodes found")
        lines.append("")
        return "\n".join(lines)

    for case_id in sorted(records_by_case):
        lines.extend(render_case(case_id, records_by_case[case_id]))

    lines.append("## Interpretation")
    lines.append("")
    lines.append(
        "- A worthwhile runtime promotion needs positive accepted-forward delta without increasing blocked-forward mass."
    )
    lines.append(
        "- If improved share is near zero, this bucket is better treated as a cheap fallback or skip bucket rather than a repair target."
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
