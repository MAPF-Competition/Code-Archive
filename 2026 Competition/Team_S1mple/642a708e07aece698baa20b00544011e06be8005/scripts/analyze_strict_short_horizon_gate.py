#!/usr/bin/env python3

from __future__ import annotations

import re
import sys
from pathlib import Path


PATTERN = re.compile(
    r"\[LORR_STRICT_SHORT_HORIZON_GATE_EPISODE\]\s+checked=(\d+)\s+admitted=(\d+)\s+"
    r"profile=([^\s]+)\s+focus_agents=(\d+)\s+near_goal_agents=(\d+)\s+"
    r"contested_agents=(\d+)\s+cluster_count=(\d+)\s+max_cluster_size=(\d+)"
)


def mean(values: list[int]) -> float:
    if not values:
        return 0.0
    return sum(values) / len(values)


def main() -> int:
    if len(sys.argv) != 2:
        raise SystemExit(
            "usage: analyze_strict_short_horizon_gate.py <entry_stdout_log>"
        )

    log_path = Path(sys.argv[1])
    records: list[dict[str, int | str]] = []
    for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines():
        match = PATTERN.search(line)
        if not match:
            continue
        records.append(
            {
                "checked": int(match[1]),
                "admitted": int(match[2]),
                "profile": match[3],
                "focus_agents": int(match[4]),
                "near_goal_agents": int(match[5]),
                "contested_agents": int(match[6]),
                "cluster_count": int(match[7]),
                "max_cluster_size": int(match[8]),
            }
        )

    checked = [record for record in records if record["checked"] == 1]
    admitted = [record for record in checked if record["admitted"] == 1]
    rejected = [record for record in checked if record["admitted"] == 0]

    print(f"# Strict Short-Horizon Gate Analysis")
    print()
    print(f"- log: `{log_path}`")
    print(f"- gate_checked_episodes: `{len(checked)}`")
    print(f"- admitted_episodes: `{len(admitted)}`")
    print(f"- rejected_episodes: `{len(rejected)}`")
    print()

    def emit_group(title: str, group: list[dict[str, int | str]]) -> None:
        print(f"## {title}")
        if not group:
            print("- none")
            print()
            return
        print(
            "- mean shape:"
            f" focus=`{mean([int(r['focus_agents']) for r in group]):.3f}`"
            f" near_goal=`{mean([int(r['near_goal_agents']) for r in group]):.3f}`"
            f" contested=`{mean([int(r['contested_agents']) for r in group]):.3f}`"
            f" clusters=`{mean([int(r['cluster_count']) for r in group]):.3f}`"
            f" max_cluster=`{mean([int(r['max_cluster_size']) for r in group]):.3f}`"
        )
        print("- episodes:")
        for index, record in enumerate(group, start=1):
            print(
                f"  {index}. profile=`{record['profile']}`"
                f" focus=`{record['focus_agents']}`"
                f" near_goal=`{record['near_goal_agents']}`"
                f" contested=`{record['contested_agents']}`"
                f" clusters=`{record['cluster_count']}`"
                f" max_cluster=`{record['max_cluster_size']}`"
            )
        print()

    emit_group("Admitted", admitted)
    emit_group("Rejected", rejected)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
