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
    log_paths = list(output_root.glob("host_r*/logs/generic_open_16_16_8_sparse_s240.stdout.log"))
    log_paths.extend(output_root.glob("logs/generic_open_16_16_8_sparse_s240.stdout.log"))
    for log_path in sorted(set(log_paths)):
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

    if max_cluster_size <= 1:
        return "singleton_fragmented"
    if unresolved == focus and terminal_wait == 0 and cluster_count < 4:
        return "pure_unresolved_low_cluster_count"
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
    target = buckets["pure_unresolved_low_forward_mass"]

    lines: list[str] = []
    lines.append("# Pure-Unresolved Low-Forward-Mass Analysis")
    lines.append("")
    lines.append(f"- total attempts: `{len(rows)}`")
    lines.append(f"- accepted attempts: `{len(accepted)}`")
    lines.append(f"- no_gain attempts: `{len(no_gain)}`")
    lines.append(f"- target bucket count: `{len(target)}`")
    lines.append("")

    if target:
        focus = [parse_int(row["windowed_subset_focus_agents"]) for row in target]
        unresolved = [parse_int(row["windowed_subset_unresolved_forward_agents"]) for row in target]
        clusters = [parse_int(row["windowed_subset_cluster_count"]) for row in target]
        max_cluster = [parse_int(row["windowed_subset_max_cluster_size"]) for row in target]
        requested_fw = [parse_int(row["windowed_subset_requested_fw"]) for row in target]
        accepted_fw = [parse_int(row["windowed_subset_accepted_fw"]) for row in target]
        blocked_fw = [parse_int(row["windowed_subset_blocked_fw"]) for row in target]
        actionful = [parse_int(row["windowed_subset_actionful_slots"]) for row in target]
        repaired_clusters = [parse_int(row["windowed_subset_repaired_clusters"]) for row in target]
        repaired_agents = [parse_int(row["windowed_subset_repaired_agents"]) for row in target]

        lines.append("## Shape")
        lines.append("")
        lines.append(
            "- mean focus/unresolved/clusters/max_cluster/requested_fw/accepted_fw/blocked_fw/actionful: "
            f"`{mean(focus):.3f} / {mean(unresolved):.3f} / {mean(clusters):.3f} / {mean(max_cluster):.3f} / "
            f"{mean(requested_fw):.3f} / {mean(accepted_fw):.3f} / {mean(blocked_fw):.3f} / {mean(actionful):.3f}`"
        )
        lines.append(f"- focus counts: `{dict(Counter(focus))}`")
        lines.append(f"- cluster counts: `{dict(Counter(clusters))}`")
        lines.append(f"- max cluster sizes: `{dict(Counter(max_cluster))}`")
        lines.append(f"- requested_fw counts: `{dict(Counter(requested_fw))}`")
        lines.append(f"- accepted_fw counts: `{dict(Counter(accepted_fw))}`")
        lines.append(f"- blocked_fw counts: `{dict(Counter(blocked_fw))}`")
        lines.append(f"- repaired_clusters counts: `{dict(Counter(repaired_clusters))}`")
        lines.append(f"- repaired_agents counts: `{dict(Counter(repaired_agents))}`")
        lines.append("")

        examples = []
        seen = set()
        for row in target:
            key = (
                parse_int(row["windowed_subset_focus_agents"]),
                parse_int(row["windowed_subset_unresolved_forward_agents"]),
                parse_int(row["windowed_subset_cluster_count"]),
                parse_int(row["windowed_subset_max_cluster_size"]),
                parse_int(row["windowed_subset_requested_fw"]),
                parse_int(row["windowed_subset_accepted_fw"]),
                parse_int(row["windowed_subset_actionful_slots"]),
            )
            if key in seen:
                continue
            seen.add(key)
            examples.append(key)
            if len(examples) == 5:
                break
        lines.append(f"- representative shapes: `{examples}`")
        lines.append("")

    lines.append("## Interpretation")
    lines.append("")
    lines.append(
        "- This bucket is not a cluster-structure failure. It is unresolved-forward dominant, but forward demand is weak at the attempt level."
    )
    lines.append(
        "- The defining shape is `cluster_count >= 4` with `requested_fw <= 1`, so the current `windowed_subset` attempt is spending work on episodes with almost no forward mass to unlock."
    )
    lines.append(
        "- That makes it a better candidate for earlier skip / cheap fallback routing than for a stronger repairer."
    )
    lines.append("")
    lines.append("## Recommendation")
    lines.append("")
    lines.append(
        "- Do not build a new repair path for this bucket."
    )
    lines.append(
        "- Next runtime experiment should be a shadow-only skip classifier for `pure_unresolved_low_forward_mass`, not another subset repair."
    )
    lines.append(
        "- The skip classifier should only answer whether these attempts should bypass `windowed_subset` earlier and fall through to the existing cheap path."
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
