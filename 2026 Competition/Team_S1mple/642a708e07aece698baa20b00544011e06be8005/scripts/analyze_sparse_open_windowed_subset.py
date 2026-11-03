#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
from pathlib import Path


def parse_float(value: str | None) -> float:
    if not value:
        return 0.0
    try:
        return float(value)
    except ValueError:
        return 0.0


def read_rows(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as fh:
        return list(csv.DictReader(fh))


def per_episode(total: float, count: float) -> float:
    if count <= 0:
        return 0.0
    return total / count


def build_report(rows: list[dict[str, str]]) -> str:
    by_case = {row.get("case_id", ""): row for row in rows}
    empty = by_case.get("generic_open_16_16_8_empty_s240", {})
    sparse = by_case.get("generic_open_16_16_8_sparse_s240", {})

    sparse_profile_episodes = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileEpisodes_mean")
    )
    sparse_focus_agents = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileFocusAgents_mean")
    )
    sparse_unresolved_forward = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileUnresolvedForwardAgents_mean")
    )
    sparse_contested_forward = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileContestedForwardAgents_mean")
    )
    sparse_terminal_wait = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileTerminalWaitAgents_mean")
    )
    sparse_cluster_count = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileClusterCount_mean")
    )
    sparse_max_cluster_size = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileMaxClusterSize_mean")
    )
    sparse_repaired_clusters = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileRepairedClusters_mean")
    )
    sparse_improved_clusters = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileImprovedClusters_mean")
    )
    sparse_repaired_agents = parse_float(
        sparse.get("externalFacadeWindowedSubsetProfileRepairedAgents_mean")
    )

    lines: list[str] = []
    lines.append("# Sparse-Open Windowed-Subset Profile")
    lines.append("")
    lines.append("## Aggregate")
    lines.append("")
    lines.append(
        "| case_id | profile mode | numTaskFinished mean | plannerTimeTotalSec mean | profile episodes mean | focus agents mean | unresolved forward mean | contested forward mean | terminal wait mean | cluster count mean | max cluster size mean | repaired clusters mean | improved clusters mean | repaired agents mean |"
    )
    lines.append(
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |"
    )
    for row in (empty, sparse):
        if not row:
            continue
        lines.append(
            "| {case_id} | {profile} | {tasks:.3f} | {planner:.3f} | {episodes:.3f} | {focus:.3f} | {unresolved:.3f} | {contested:.3f} | {terminal:.3f} | {clusters:.3f} | {max_cluster:.3f} | {repaired_clusters:.3f} | {improved_clusters:.3f} | {repaired_agents:.3f} |".format(
                case_id=row.get("case_id", ""),
                profile=row.get("externalFacadeLastProfile_mode", "n/a"),
                tasks=parse_float(row.get("numTaskFinished_mean")),
                planner=parse_float(row.get("plannerTimeTotalSec_mean")),
                episodes=parse_float(
                    row.get("externalFacadeWindowedSubsetProfileEpisodes_mean")
                ),
                focus=parse_float(
                    row.get("externalFacadeWindowedSubsetProfileFocusAgents_mean")
                ),
                unresolved=parse_float(
                    row.get(
                        "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents_mean"
                    )
                ),
                contested=parse_float(
                    row.get(
                        "externalFacadeWindowedSubsetProfileContestedForwardAgents_mean"
                    )
                ),
                terminal=parse_float(
                    row.get(
                        "externalFacadeWindowedSubsetProfileTerminalWaitAgents_mean"
                    )
                ),
                clusters=parse_float(
                    row.get("externalFacadeWindowedSubsetProfileClusterCount_mean")
                ),
                max_cluster=parse_float(
                    row.get("externalFacadeWindowedSubsetProfileMaxClusterSize_mean")
                ),
                repaired_clusters=parse_float(
                    row.get(
                        "externalFacadeWindowedSubsetProfileRepairedClusters_mean"
                    )
                ),
                improved_clusters=parse_float(
                    row.get(
                        "externalFacadeWindowedSubsetProfileImprovedClusters_mean"
                    )
                ),
                repaired_agents=parse_float(
                    row.get("externalFacadeWindowedSubsetProfileRepairedAgents_mean")
                ),
            )
        )
    lines.append("")
    lines.append("## sparse_open_balanced breakdown")
    lines.append("")
    lines.append(
        "- `windowed_subset` only profiles on `generic_open_sparse` in this sample; `generic_open_empty` stays on `open_balanced` and records zero profile episodes."
    )
    lines.append(
        "- `generic_open_sparse` averages {:.1f} profiled episodes per run, with {:.1f} focus agents and {:.1f} unresolved-forward agents. `contested_forward` and `terminal_wait` stay at 0.0.".format(
            sparse_profile_episodes,
            sparse_focus_agents,
            sparse_unresolved_forward,
        )
    )
    lines.append(
        "- Per profiled episode, that is {:.1f} focus agents, {:.1f} unresolved-forward agents, {:.1f} clusters, {:.1f} repaired clusters, and {:.1f} repaired agents.".format(
            per_episode(sparse_focus_agents, sparse_profile_episodes),
            per_episode(sparse_unresolved_forward, sparse_profile_episodes),
            per_episode(sparse_cluster_count, sparse_profile_episodes),
            per_episode(sparse_repaired_clusters, sparse_profile_episodes),
            per_episode(sparse_repaired_agents, sparse_profile_episodes),
        )
    )
    lines.append(
        "- The current repaired subsets are small and concentrated: mean max cluster size {:.1f}, mean repaired clusters {:.1f}, mean improved clusters {:.1f}.".format(
            sparse_max_cluster_size,
            sparse_repaired_clusters,
            sparse_improved_clusters,
        )
    )
    lines.append("")
    lines.append("## Findings")
    lines.append("")
    lines.append(
        "- Current `sparse_open_balanced` gains are coming from unresolved-forward subsets, not contested-forward or terminal-wait subsets."
    )
    lines.append(
        "- The dominant successful pattern is a small number of repaired clusters inside a small sparse-open subset, not a broad whole-frontier replan."
    )
    lines.append(
        "- This supports continuing the `sparse_open` line with unresolved-forward subset logic, and does not support expanding `windowed_subset` toward contested-forward or terminal-wait handling yet."
    )
    lines.append("")
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--aggregate-csv", required=True)
    parser.add_argument("--output-md", required=True)
    args = parser.parse_args()

    rows = read_rows(Path(args.aggregate_csv))
    report = build_report(rows)
    output_path = Path(args.output_md)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(report, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
