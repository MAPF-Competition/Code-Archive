#!/usr/bin/env python3
from __future__ import annotations

import argparse
import re
from dataclasses import dataclass
from pathlib import Path


@dataclass
class Episode:
    planner_ms: float
    used_facade: int
    reason: str
    shadow_reason: str
    active_slots: int
    actionful_slots: int
    requested_fw: int
    accepted_fw: int
    blocked_fw: int
    last_timeout_timestep: int | None
    timeout_lines_before: int


def parse_kv_line(line: str) -> dict[str, str]:
    return {k: v for k, v in (token.split("=", 1) for token in line.split()[1:] if "=" in token)}


def mean(values: list[float]) -> float:
    if not values:
        return 0.0
    return sum(values) / len(values)


def load_episodes(log_path: Path) -> tuple[list[Episode], int, int]:
    episodes: list[Episode] = []
    last_timeout_timestep: int | None = None
    timeout_lines_since_episode = 0
    total_timeouts = 0
    total_completions = 0

    timeout_re = re.compile(r"\[timestep=(\d+)\]\s+planner timeout")
    completion_re = re.compile(r"Task\s+\d+\s+is completed")

    for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines():
        timeout_match = timeout_re.search(line)
        if timeout_match:
            last_timeout_timestep = int(timeout_match.group(1))
            timeout_lines_since_episode += 1
            total_timeouts += 1
            continue
        if completion_re.search(line):
            total_completions += 1
            continue
        if "[LORR_EXTERNAL_PLANNER_EPISODE]" not in line:
            continue

        data = parse_kv_line(line)
        episodes.append(
            Episode(
                planner_ms=float(data.get("planner_ms", "0")),
                used_facade=int(data.get("used_facade", "0")),
                reason=data.get("reason", ""),
                shadow_reason=data.get("shadow_reason", ""),
                active_slots=int(data.get("active_slots", "0")),
                actionful_slots=int(data.get("actionful_slots", "0")),
                requested_fw=int(data.get("requested_fw", "0")),
                accepted_fw=int(data.get("accepted_fw", "0")),
                blocked_fw=int(data.get("blocked_fw", "0")),
                last_timeout_timestep=last_timeout_timestep,
                timeout_lines_before=timeout_lines_since_episode,
            )
        )
        timeout_lines_since_episode = 0

    return episodes, total_timeouts, total_completions


def render_log(log_path: Path) -> list[str]:
    episodes, total_timeouts, total_completions = load_episodes(log_path)
    accepted = [ep for ep in episodes if ep.used_facade == 1]
    fallback = [ep for ep in episodes if ep.used_facade == 0]

    lines = [f"## {log_path.parent.parent.name}", ""]
    lines.append(f"- log: `{log_path}`")
    lines.append(f"- total episodes: `{len(episodes)}`")
    lines.append(f"- accepted episodes: `{len(accepted)}`")
    lines.append(f"- fallback episodes: `{len(fallback)}`")
    lines.append(f"- total planner timeout lines: `{total_timeouts}`")
    lines.append(f"- total task completion lines: `{total_completions}`")
    lines.append("")

    if accepted:
        lines.append("### Accepted Episode Means")
        lines.append(
            "- mean planner_ms/actionful_ratio/acceptance_ratio/blocked_ratio/timeouts_before: "
            f"`{mean([ep.planner_ms for ep in accepted]):.3f} / "
            f"{mean([ep.actionful_slots / max(1, ep.active_slots) for ep in accepted]):.3f} / "
            f"{mean([ep.accepted_fw / max(1, ep.requested_fw) for ep in accepted]):.3f} / "
            f"{mean([ep.blocked_fw / max(1, ep.requested_fw) for ep in accepted]):.3f} / "
            f"{mean([float(ep.timeout_lines_before) for ep in accepted]):.3f}`"
        )
        lines.append("")
        lines.append("### Accepted Timeline")
        lines.append("")
        for idx, ep in enumerate(accepted, 1):
            lines.append(
                f"- accepted#{idx}: `planner_ms={ep.planner_ms:.3f}` "
                f"`timeout_timestep={ep.last_timeout_timestep}` "
                f"`timeouts_before={ep.timeout_lines_before}` "
                f"`actionful_ratio={ep.actionful_slots / max(1, ep.active_slots):.3f}` "
                f"`acceptance_ratio={ep.accepted_fw / max(1, ep.requested_fw):.3f}` "
                f"`blocked_ratio={ep.blocked_fw / max(1, ep.requested_fw):.3f}`"
            )
        lines.append("")

    if fallback:
        lines.append("### Fallback Episode Means")
        lines.append(
            "- mean planner_ms/actionful_ratio/acceptance_ratio/blocked_ratio/timeouts_before: "
            f"`{mean([ep.planner_ms for ep in fallback]):.3f} / "
            f"{mean([ep.actionful_slots / max(1, ep.active_slots) for ep in fallback]):.3f} / "
            f"{mean([ep.accepted_fw / max(1, ep.requested_fw) for ep in fallback]):.3f} / "
            f"{mean([ep.blocked_fw / max(1, ep.requested_fw) for ep in fallback]):.3f} / "
            f"{mean([float(ep.timeout_lines_before) for ep in fallback]):.3f}`"
        )
        lines.append("")

    return lines


def build_report(output_root: Path) -> str:
    lines = ["# Arena-Balanced Accepted Episode Quality", ""]
    lines.append(f"- output root: `{output_root}`")
    lines.append("")

    log_paths = sorted(output_root.glob("host_r*/logs/brc202d_500_s1000.stdout.log"))
    if not log_paths:
        lines.append("- no `brc202d_500_s1000` logs found")
        lines.append("")
        return "\n".join(lines)

    for log_path in log_paths:
        lines.extend(render_log(log_path))

    lines.append("## Interpretation")
    lines.append("")
    lines.append(
        "- If accepted episodes already have high acceptance and low blocked ratios but still coincide with hundreds of later planner timeouts and zero task completions, the main failure is episode cost / downstream usefulness, not fallback classification."
    )
    lines.append(
        "- That points away from selector tuning and toward either a much cheaper arena planner or a stronger acceptance rule tied to downstream task progress rather than local forward acceptance."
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
