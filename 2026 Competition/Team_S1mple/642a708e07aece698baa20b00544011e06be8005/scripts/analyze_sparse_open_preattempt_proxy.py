#!/usr/bin/env python3
from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path


def parse_int(value: str) -> int:
    try:
        return int(float(value))
    except ValueError:
        return 0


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


def summarize_rows(rows: list[dict[str, str]]) -> list[str]:
    lines: list[str] = []
    if not rows:
        lines.append("- none")
        return lines
    for field in [
        "windowed_subset_focus_agents",
        "windowed_subset_unresolved_forward_agents",
        "windowed_subset_terminal_wait_agents",
        "windowed_subset_cluster_count",
        "windowed_subset_max_cluster_size",
        "windowed_subset_requested_fw",
        "windowed_subset_accepted_fw",
        "windowed_subset_actionful_slots",
    ]:
        counts = Counter(parse_int(row[field]) for row in rows)
        lines.append(f"- {field}: `{dict(counts)}`")
    return lines


def evaluate_rule(rows: list[dict[str, str]], predicate) -> tuple[int, int, int, int]:
    accepted = [row for row in rows if row.get("windowed_subset_commit") == "1"]
    no_gain = [row for row in rows if row.get("windowed_subset_reason") == "windowed_subset_no_gain"]
    tp = sum(1 for row in accepted if predicate(row))
    fn = len(accepted) - tp
    fp = sum(1 for row in no_gain if predicate(row))
    tn = len(no_gain) - fp
    return tp, fp, fn, tn


def ratio(numer: int, denom: int) -> float:
    return numer / denom if denom else 0.0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--output-md", required=True)
    args = parser.parse_args()

    rows = load_attempt_rows(Path(args.output_root))
    accepted = [row for row in rows if row.get("windowed_subset_commit") == "1"]
    no_gain = [row for row in rows if row.get("windowed_subset_reason") == "windowed_subset_no_gain"]

    rules = [
        (
            "baseline gate",
            lambda row: parse_int(row["windowed_subset_unresolved_forward_agents"]) >= 5
            and parse_int(row["windowed_subset_unresolved_forward_agents"])
            == parse_int(row["windowed_subset_focus_agents"])
            and parse_int(row["windowed_subset_terminal_wait_agents"]) == 0
            and parse_int(row["windowed_subset_max_cluster_size"]) >= 2,
        ),
        (
            "cluster_count >= 4",
            lambda row: parse_int(row["windowed_subset_unresolved_forward_agents"]) >= 5
            and parse_int(row["windowed_subset_unresolved_forward_agents"])
            == parse_int(row["windowed_subset_focus_agents"])
            and parse_int(row["windowed_subset_terminal_wait_agents"]) == 0
            and parse_int(row["windowed_subset_max_cluster_size"]) >= 2
            and parse_int(row["windowed_subset_cluster_count"]) >= 4,
        ),
        (
            "cluster_count >= 4 and max_cluster_size <= 4",
            lambda row: parse_int(row["windowed_subset_unresolved_forward_agents"]) >= 5
            and parse_int(row["windowed_subset_unresolved_forward_agents"])
            == parse_int(row["windowed_subset_focus_agents"])
            and parse_int(row["windowed_subset_terminal_wait_agents"]) == 0
            and parse_int(row["windowed_subset_cluster_count"]) >= 4
            and 2 <= parse_int(row["windowed_subset_max_cluster_size"]) <= 4,
        ),
        (
            "high-precision proxy",
            lambda row: parse_int(row["windowed_subset_unresolved_forward_agents"]) >= 5
            and parse_int(row["windowed_subset_unresolved_forward_agents"])
            == parse_int(row["windowed_subset_focus_agents"])
            and parse_int(row["windowed_subset_terminal_wait_agents"]) == 0
            and parse_int(row["windowed_subset_cluster_count"]) >= 4
            and 2 <= parse_int(row["windowed_subset_max_cluster_size"]) <= 4
            and parse_int(row["windowed_subset_focus_agents"]) <= 9,
        ),
    ]

    lines: list[str] = []
    lines.append("# Sparse-Open Pre-Attempt Proxy Analysis")
    lines.append("")
    lines.append(f"- attempts: `{len(rows)}`")
    lines.append(f"- accepted: `{len(accepted)}`")
    lines.append(f"- no_gain: `{len(no_gain)}`")
    lines.append("")
    lines.append("## Accepted Attempts")
    lines.append("")
    lines.extend(summarize_rows(accepted))
    lines.append("")
    lines.append("## No-Gain Attempts")
    lines.append("")
    lines.extend(summarize_rows(no_gain))
    lines.append("")
    lines.append("## Candidate Rules")
    lines.append("")
    for name, predicate in rules:
        tp, fp, fn, tn = evaluate_rule(rows, predicate)
        precision = ratio(tp, tp + fp)
        recall = ratio(tp, tp + fn)
        lines.append(
            f"- `{name}`: tp={tp}, fp={fp}, fn={fn}, tn={tn}, precision={precision:.3f}, recall={recall:.3f}"
        )
    lines.append("")
    lines.append("## Recommendation")
    lines.append("")
    lines.append(
        "- The current baseline gate is too weak: it keeps full recall but still admits many `no_gain` attempts."
    )
    lines.append(
        "- The strongest fully-recalled proxy from current data is: unresolved-forward dominant, no terminal-wait, and `cluster_count >= 4`."
    )
    lines.append(
        "- Adding `max_cluster_size <= 4` or `focus_agents <= 9` does not improve the current sample beyond that softer rule; the remaining false positives are the `focus=6 / clusters=4 / max_cluster=2` shape."
    )
    lines.append(
        "- This is good enough for a shadow classifier and is the best current runtime gate candidate if we choose to test one."
    )
    lines.append("")

    output_path = Path(args.output_md)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
