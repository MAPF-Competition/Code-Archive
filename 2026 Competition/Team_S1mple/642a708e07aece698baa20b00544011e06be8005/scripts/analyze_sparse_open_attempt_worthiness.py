#!/usr/bin/env python3
from __future__ import annotations

import argparse
from collections import Counter, defaultdict
from pathlib import Path


def parse_float(value: str) -> float:
    try:
        return float(value)
    except ValueError:
        return 0.0


def load_attempt_rows(output_root: Path) -> list[dict[str, str]]:
    rows: list[dict[str, str]] = []
    for log_path in sorted(
        output_root.glob("host_r*/logs/generic_open_16_16_8_sparse_s240.stdout.log")
    ):
        for line in log_path.read_text(encoding="utf-8").splitlines():
            if "[LORR_EXTERNAL_PLANNER_EPISODE]" not in line:
                continue
            data: dict[str, str] = {}
            for token in line.split()[1:]:
                if "=" not in token:
                    continue
                key, value = token.split("=", 1)
                data[key] = value
            if data.get("windowed_subset_attempt") == "1":
                rows.append(data)
    return rows


def mean(values: list[float]) -> float:
    if not values:
        return 0.0
    return sum(values) / len(values)


def summarize(rows: list[dict[str, str]], title: str) -> list[str]:
    lines = [f"### {title}", ""]
    if not rows:
        lines.append("- none")
        lines.append("")
        return lines

    reason_counts = Counter(row["windowed_subset_reason"] for row in rows)
    lines.append(f"- count: {len(rows)}")
    lines.append(f"- reasons: `{dict(reason_counts)}`")
    for field in [
        "windowed_subset_focus_agents",
        "windowed_subset_unresolved_forward_agents",
        "windowed_subset_terminal_wait_agents",
        "windowed_subset_cluster_count",
        "windowed_subset_max_cluster_size",
        "windowed_subset_repaired_clusters",
        "windowed_subset_improved_clusters",
        "windowed_subset_repaired_agents",
        "windowed_subset_active_slots",
        "windowed_subset_actionful_slots",
        "windowed_subset_requested_fw",
        "windowed_subset_accepted_fw",
    ]:
        values = [parse_float(row[field]) for row in rows]
        values_sorted = sorted(values)
        lines.append(
            "- {}: mean {:.3f}, min {:.1f}, median {:.1f}, max {:.1f}".format(
                field,
                mean(values),
                values_sorted[0],
                values_sorted[len(values_sorted) // 2],
                values_sorted[-1],
            )
        )
    lines.append("")
    return lines


def build_report(rows: list[dict[str, str]]) -> str:
    commits = [row for row in rows if row["windowed_subset_commit"] == "1"]
    no_gain = [row for row in rows if row["windowed_subset_reason"] == "windowed_subset_no_gain"]
    too_wide = [row for row in rows if row["windowed_subset_reason"] == "windowed_subset_too_wide"]

    lines: list[str] = []
    lines.append("# Sparse-Open Windowed-Subset Attempt Worthiness")
    lines.append("")
    lines.extend(summarize(commits, "Committed Attempts"))
    lines.extend(summarize(no_gain, "No-Gain Fallbacks"))
    lines.extend(summarize(too_wide, "Too-Wide Fallbacks"))
    lines.append("## Candidate Worthiness Rule")
    lines.append("")
    lines.append(
        "- Worth attempting episodes are unresolved-forward dominant: `unresolved_forward_agents >= 5` and effectively equal to `focus_agents` in the current sample."
    )
    lines.append(
        "- Worth attempting episodes have no terminal-wait mass: `terminal_wait_agents == 0`."
    )
    lines.append(
        "- Worth attempting episodes are not singleton-fragmented: `max_cluster_size >= 2`, with commits centered around `3-4`."
    )
    lines.append(
        "- The current `too_wide` failures are terminal-wait dominated, not unresolved-forward dominated. They should be filtered before `windowed_subset` is attempted."
    )
    lines.append(
        "- The current `no_gain` failures are small unresolved-forward subsets with zero repaired clusters. They do not look like near-miss commit cases."
    )
    lines.append("")
    lines.append("## Recommendation")
    lines.append("")
    lines.append(
        "- Next runtime change should be a pre-attempt gate, not a looser commit rule."
    )
    lines.append(
        "- First candidate gate: only attempt `windowed_subset` when `unresolved_forward_agents >= 5`, `terminal_wait_agents == 0`, and `max_cluster_size >= 2`."
    )
    lines.append(
        "- Do not relax `acceptance/actionful/blocked` commit thresholds yet; the fallback sample is mostly `no_gain`, not marginally-below-threshold commits."
    )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--output-md", required=True)
    args = parser.parse_args()

    rows = load_attempt_rows(Path(args.output_root))
    report = build_report(rows)
    output_path = Path(args.output_md)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(report + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
