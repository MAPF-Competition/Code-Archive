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


def classify_no_gain(row: dict[str, str]) -> str:
    focus = parse_int(row["windowed_subset_focus_agents"])
    unresolved = parse_int(row["windowed_subset_unresolved_forward_agents"])
    terminal_wait = parse_int(row["windowed_subset_terminal_wait_agents"])
    cluster_count = parse_int(row["windowed_subset_cluster_count"])
    max_cluster_size = parse_int(row["windowed_subset_max_cluster_size"])
    requested_fw = parse_int(row["windowed_subset_requested_fw"])
    carry_over_probe = parse_int(row.get("carry_over_shadow_probe", "0"))

    if max_cluster_size <= 1:
        return "singleton_fragmented"
    if unresolved == focus and terminal_wait == 0 and cluster_count < 4:
        if carry_over_probe > 0:
            return "carry_over_aggregate_artifact"
        return "same_step_two_cluster_candidate"
    if unresolved == focus and terminal_wait == 0 and cluster_count >= 4 and requested_fw <= 1:
        return "pure_unresolved_low_forward_mass"
    if terminal_wait > 0 and unresolved == 0:
        return "terminal_wait_dominated"
    if terminal_wait > 0 and unresolved > 0:
        return "mixed_unresolved_terminal"
    if unresolved > 0 and terminal_wait == 0:
        return "partial_unresolved_no_terminal"
    return "other_no_gain"


def mean(values: list[float]) -> float:
    if not values:
        return 0.0
    return sum(values) / len(values)


def build_report(rows: list[dict[str, str]]) -> str:
    accepted = [row for row in rows if row.get("windowed_subset_commit") == "1"]
    no_gain = [row for row in rows if row.get("windowed_subset_reason") == "windowed_subset_no_gain"]

    buckets: dict[str, list[dict[str, str]]] = defaultdict(list)
    for row in no_gain:
        buckets[classify_no_gain(row)].append(row)

    raw_low_cluster_count = [
        row
        for row in no_gain
        if parse_int(row["windowed_subset_max_cluster_size"]) > 1
        and parse_int(row["windowed_subset_unresolved_forward_agents"]) ==
            parse_int(row["windowed_subset_focus_agents"])
        and parse_int(row["windowed_subset_terminal_wait_agents"]) == 0
        and parse_int(row["windowed_subset_cluster_count"]) < 4
    ]
    carry_over_artifact = buckets["carry_over_aggregate_artifact"]
    target = buckets["same_step_two_cluster_candidate"]
    lines: list[str] = []
    lines.append("# Pure-Unresolved Low-Cluster-Count Analysis")
    lines.append("")
    lines.append(f"- total attempts: `{len(rows)}`")
    lines.append(f"- accepted attempts: `{len(accepted)}`")
    lines.append(f"- no_gain attempts: `{len(no_gain)}`")
    lines.append(f"- raw low-cluster-count matches: `{len(raw_low_cluster_count)}`")
    lines.append(f"- carry-over aggregate artifacts: `{len(carry_over_artifact)}`")
    lines.append(f"- same-step two-cluster candidates: `{len(target)}`")
    lines.append("")
    lines.append("## No-Gain Breakdown")
    lines.append("")
    for name, bucket in sorted(buckets.items(), key=lambda item: (-len(item[1]), item[0])):
        lines.append(f"- `{name}`: `{len(bucket)}`")
    lines.append("")
    lines.append("## same_step_two_cluster_candidate")
    lines.append("")
    lines.append(f"- count: `{len(target)}`")
    if target:
        focus = [parse_int(row["windowed_subset_focus_agents"]) for row in target]
        unresolved = [parse_int(row["windowed_subset_unresolved_forward_agents"]) for row in target]
        clusters = [parse_int(row["windowed_subset_cluster_count"]) for row in target]
        max_cluster = [parse_int(row["windowed_subset_max_cluster_size"]) for row in target]
        requested_fw = [parse_int(row["windowed_subset_requested_fw"]) for row in target]
        actionful = [parse_int(row["windowed_subset_actionful_slots"]) for row in target]
        lines.append(
            "- mean focus/unresolved/clusters/max_cluster/requested_fw/actionful: "
            f"`{mean(focus):.3f} / {mean(unresolved):.3f} / {mean(clusters):.3f} / {mean(max_cluster):.3f} / {mean(requested_fw):.3f} / {mean(actionful):.3f}`"
        )
        lines.append(
            "- focus counts: `{}`".format(dict(Counter(focus)))
        )
        lines.append(
            "- cluster counts: `{}`".format(dict(Counter(clusters)))
        )
        lines.append(
            "- max cluster sizes: `{}`".format(dict(Counter(max_cluster)))
        )
        lines.append(
            "- requested_fw counts: `{}`".format(dict(Counter(requested_fw)))
        )
        examples = []
        seen = set()
        for row in target:
            key = (
                parse_int(row["windowed_subset_focus_agents"]),
                parse_int(row["windowed_subset_unresolved_forward_agents"]),
                parse_int(row["windowed_subset_cluster_count"]),
                parse_int(row["windowed_subset_max_cluster_size"]),
                parse_int(row["windowed_subset_requested_fw"]),
                parse_int(row["windowed_subset_actionful_slots"]),
            )
            if key in seen:
                continue
            seen.add(key)
            examples.append(key)
            if len(examples) == 3:
                break
        lines.append(f"- representative shapes: `{examples}`")
    else:
        lines.append("- no same-step two-cluster candidates found in this run")
    lines.append("")
    lines.append("## carry_over_aggregate_artifact")
    lines.append("")
    lines.append(f"- count: `{len(carry_over_artifact)}`")
    if carry_over_artifact:
        focus = [parse_int(row["windowed_subset_focus_agents"]) for row in carry_over_artifact]
        unresolved = [
            parse_int(row["windowed_subset_unresolved_forward_agents"])
            for row in carry_over_artifact
        ]
        clusters = [parse_int(row["windowed_subset_cluster_count"]) for row in carry_over_artifact]
        max_cluster = [
            parse_int(row["windowed_subset_max_cluster_size"]) for row in carry_over_artifact
        ]
        carry_over = [parse_int(row.get("carry_over_shadow_probe", "0")) for row in carry_over_artifact]
        lines.append(
            "- mean focus/unresolved/clusters/max_cluster/carry_over_probe: "
            f"`{mean(focus):.3f} / {mean(unresolved):.3f} / {mean(clusters):.3f} / {mean(max_cluster):.3f} / {mean(carry_over):.3f}`"
        )
        lines.append(
            "- representative shapes: "
            f"`{list(dict.fromkeys((f, u, c, m) for f, u, c, m in zip(focus, unresolved, clusters, max_cluster)))[:3]}`"
        )
    lines.append("")
    lines.append("## Interpretation")
    lines.append("")
    lines.append(
        "- The old `pure_unresolved_low_cluster_count` bucket was too coarse: it mixed true same-step two-cluster shapes with cross-step `carry_over` aggregates."
    )
    lines.append(
        "- When `carry_over_shadow_probe=1`, `cluster_count < 4` can come from aggregating two single-cluster steps rather than observing two large clusters in the same step."
    )
    lines.append(
        "- A `two-cluster resolver` only makes sense for same-step two-cluster episodes. If that count is zero, this line should be treated as closed rather than promoted."
    )
    lines.append("")
    lines.append("## Recommendation")
    lines.append("")
    lines.append(
        "- Do not widen `windowed_subset` for the raw low-cluster-count aggregate."
    )
    lines.append(
        "- Only reopen the `2-cluster resolver` line if a future run shows non-zero same-step two-cluster candidates."
    )
    lines.append("")
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--output-md", required=True)
    args = parser.parse_args()

    rows = load_attempt_rows(Path(args.output_root))
    report = build_report(rows)
    output_path = Path(args.output_md)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(report, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
