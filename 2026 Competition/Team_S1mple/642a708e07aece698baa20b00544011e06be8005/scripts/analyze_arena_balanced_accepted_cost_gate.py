#!/usr/bin/env python3
from __future__ import annotations

import argparse
import re
from dataclasses import dataclass
from pathlib import Path


@dataclass
class Episode:
    planner_ms: float
    accepted_cost_shadow_probe: int
    accepted_cost_shadow_reject: int
    accepted_cost_shadow_threshold_ms: float
    accepted_cost_shadow_reason: str
    actionful_ratio: float
    acceptance_ratio: float
    blocked_ratio: float
    timeout_lines_before: int


def parse_kv_line(line: str) -> dict[str, str]:
    return {k: v for k, v in (token.split("=", 1) for token in line.split()[1:] if "=" in token)}


def mean(values: list[float]) -> float:
    if not values:
        return 0.0
    return sum(values) / len(values)


def load_episodes(log_path: Path) -> tuple[list[Episode], int]:
    episodes: list[Episode] = []
    timeout_lines_since_episode = 0
    total_completions = 0
    completion_re = re.compile(r"Task\s+\d+\s+is completed")

    for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines():
        if "[timestep=" in line and "planner timeout" in line:
            timeout_lines_since_episode += 1
            continue
        if completion_re.search(line):
            total_completions += 1
            continue
        if "[LORR_EXTERNAL_PLANNER_EPISODE]" not in line:
            continue

        data = parse_kv_line(line)
        if data.get("profile") != "arena_balanced":
            timeout_lines_since_episode = 0
            continue
        if data.get("used_facade") != "1":
            timeout_lines_since_episode = 0
            continue

        active_slots = max(1, int(data.get("active_slots", "0")))
        requested_fw = int(data.get("requested_fw", "0"))
        actionful_slots = int(data.get("actionful_slots", "0"))
        accepted_fw = int(data.get("accepted_fw", "0"))
        blocked_fw = int(data.get("blocked_fw", "0"))
        episodes.append(
            Episode(
                planner_ms=float(data.get("planner_ms", "0")),
                accepted_cost_shadow_probe=int(data.get("accepted_cost_shadow_probe", "0")),
                accepted_cost_shadow_reject=int(data.get("accepted_cost_shadow_reject", "0")),
                accepted_cost_shadow_threshold_ms=float(
                    data.get("accepted_cost_shadow_threshold_ms", "0")
                ),
                accepted_cost_shadow_reason=data.get("accepted_cost_shadow_reason", "n/a"),
                actionful_ratio=actionful_slots / active_slots,
                acceptance_ratio=1.0 if requested_fw == 0 else accepted_fw / requested_fw,
                blocked_ratio=0.0 if requested_fw == 0 else blocked_fw / requested_fw,
                timeout_lines_before=timeout_lines_since_episode,
            )
        )
        timeout_lines_since_episode = 0

    return episodes, total_completions


def render_bucket(name: str, episodes: list[Episode]) -> list[str]:
    lines = [f"### {name}", ""]
    lines.append(f"- count: `{len(episodes)}`")
    if episodes:
        lines.append(
            "- mean planner_ms/actionful_ratio/acceptance_ratio/blocked_ratio/timeouts_before: "
            f"`{mean([ep.planner_ms for ep in episodes]):.3f} / "
            f"{mean([ep.actionful_ratio for ep in episodes]):.3f} / "
            f"{mean([ep.acceptance_ratio for ep in episodes]):.3f} / "
            f"{mean([ep.blocked_ratio for ep in episodes]):.3f} / "
            f"{mean([float(ep.timeout_lines_before) for ep in episodes]):.3f}`"
        )
    lines.append("")
    return lines


def build_report(output_root: Path) -> str:
    lines = ["# Arena-Balanced Accepted Cost Gate Shadow Probe", ""]
    lines.append(f"- output root: `{output_root}`")
    lines.append("")

    log_paths = sorted(output_root.glob("host_r*/logs/brc202d_500_s1000.stdout.log"))
    if not log_paths:
        lines.append("- no `brc202d_500_s1000` logs found")
        lines.append("")
        return "\n".join(lines)

    all_episodes: list[Episode] = []
    total_completions = 0
    for log_path in log_paths:
        episodes, completions = load_episodes(log_path)
        total_completions += completions
        all_episodes.extend(episodes)
        rejected = [ep for ep in episodes if ep.accepted_cost_shadow_reject == 1]
        kept = [ep for ep in episodes if ep.accepted_cost_shadow_probe == 1 and ep.accepted_cost_shadow_reject == 0]
        threshold_ms = episodes[0].accepted_cost_shadow_threshold_ms if episodes else 0.0

        lines.append(f"## {log_path.parent.parent.name}")
        lines.append("")
        lines.append(f"- log: `{log_path}`")
        lines.append(f"- accepted arena episodes: `{len(episodes)}`")
        lines.append(f"- shadow threshold ms: `{threshold_ms:.3f}`")
        lines.append(f"- shadow rejected accepted episodes: `{len(rejected)}`")
        lines.append(f"- shadow kept accepted episodes: `{len(kept)}`")
        lines.append(f"- task completion lines: `{completions}`")
        lines.append("")
        lines.extend(render_bucket("Shadow Rejected", rejected))
        lines.extend(render_bucket("Shadow Kept", kept))

    rejected_all = [ep for ep in all_episodes if ep.accepted_cost_shadow_reject == 1]
    kept_all = [
        ep for ep in all_episodes
        if ep.accepted_cost_shadow_probe == 1 and ep.accepted_cost_shadow_reject == 0
    ]
    threshold_ms = all_episodes[0].accepted_cost_shadow_threshold_ms if all_episodes else 0.0
    reject_rate = len(rejected_all) / len(all_episodes) if all_episodes else 0.0

    lines.append("## Aggregate")
    lines.append("")
    lines.append(f"- accepted arena episodes: `{len(all_episodes)}`")
    lines.append(f"- shadow threshold ms: `{threshold_ms:.3f}`")
    lines.append(f"- shadow rejected accepted episodes: `{len(rejected_all)}`")
    lines.append(f"- shadow kept accepted episodes: `{len(kept_all)}`")
    lines.append(f"- shadow reject rate: `{reject_rate:.3f}`")
    lines.append(f"- total task completion lines: `{total_completions}`")
    shadow_reason_counts: dict[str, int] = {}
    for episode in all_episodes:
        shadow_reason_counts[episode.accepted_cost_shadow_reason] = (
            shadow_reason_counts.get(episode.accepted_cost_shadow_reason, 0) + 1
        )
    lines.append(f"- shadow reasons: `{shadow_reason_counts}`")
    lines.append("")
    lines.extend(render_bucket("Aggregate Shadow Rejected", rejected_all))
    lines.extend(render_bucket("Aggregate Shadow Kept", kept_all))

    lines.append("## Interpretation")
    lines.append("")
    lines.append(
        "- If most accepted arena episodes are shadow-rejected by a simple planner-cost threshold while throughput stays at zero, the current accept rule is over-admitting expensive episodes."
    )
    lines.append(
        "- This probe only justifies a real gate if the rejected group is clearly the expensive majority and the kept group is materially cheaper; it still does not prove throughput would improve after promotion."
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
