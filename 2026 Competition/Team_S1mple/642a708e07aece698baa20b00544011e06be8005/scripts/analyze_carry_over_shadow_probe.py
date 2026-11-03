#!/usr/bin/env python3

import argparse
from pathlib import Path


def parse_episode_records(output_root: Path):
    records = []
    log_paths = list(output_root.glob("host_r*/logs/*.stdout.log"))
    log_paths.extend(output_root.glob("logs/*.stdout.log"))
    for log_path in sorted(set(log_paths)):
        for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines():
            if not line.startswith("[LORR_EXTERNAL_PLANNER_EPISODE]"):
                continue
            data = {}
            for token in line.split()[1:]:
                if "=" not in token:
                    continue
                key, value = token.split("=", 1)
                data[key] = value
            if data.get("carry_over_shadow_probe") == "1":
                data["_log_path"] = str(log_path)
                records.append(data)
    return records


def parse_int(value: str) -> int:
    try:
        return int(value)
    except Exception:
        return 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--output-md", required=True)
    args = parser.parse_args()

    output_root = Path(args.output_root)
    records = parse_episode_records(output_root)
    lines = ["# Carry-Over Shadow Probe Report", "", f"- output root: `{output_root}`", ""]
    if not records:
        lines.append("- no `carry_over_shadow_probe=1` episodes found")
        Path(args.output_md).write_text("\n".join(lines) + "\n", encoding="utf-8")
        return

    improved = [row for row in records if row.get("carry_over_shadow_improved_probe") == "1"]
    baseline_actionful = [parse_int(row["carry_over_shadow_baseline_actionful"]) for row in records]
    baseline_accepted = [parse_int(row["carry_over_shadow_baseline_accepted_fw"]) for row in records]
    baseline_blocked = [parse_int(row["carry_over_shadow_baseline_blocked_fw"]) for row in records]
    repair_actionful = [parse_int(row["carry_over_shadow_repair_actionful"]) for row in records]
    repair_accepted = [parse_int(row["carry_over_shadow_repair_accepted_fw"]) for row in records]
    repair_blocked = [parse_int(row["carry_over_shadow_repair_blocked_fw"]) for row in records]
    overlap = [parse_int(row["carry_over_shadow_overlap_agents"]) for row in records]
    step0_size = [parse_int(row["carry_over_shadow_step0_max_cluster_size"]) for row in records]
    step1_size = [parse_int(row["carry_over_shadow_step1_max_cluster_size"]) for row in records]

    def mean(values):
        return (sum(values) / len(values)) if values else 0.0

    lines.extend(
        [
            f"- probes: `{len(records)}`",
            f"- improved probes: `{len(improved)}`",
            f"- improved share: `{(len(improved) / len(records)):.3f}`",
            f"- baseline mean actionful/accepted/blocked: `{mean(baseline_actionful):.3f} / {mean(baseline_accepted):.3f} / {mean(baseline_blocked):.3f}`",
            f"- repair mean actionful/accepted/blocked: `{mean(repair_actionful):.3f} / {mean(repair_accepted):.3f} / {mean(repair_blocked):.3f}`",
            f"- mean overlap agents: `{mean(overlap):.3f}`",
            f"- mean step0/step1 max cluster size: `{mean(step0_size):.3f} / {mean(step1_size):.3f}`",
            "",
            "## Episodes",
        ]
    )
    for row in records:
        lines.append(
            "- "
            + f"log=`{row['_log_path']}` "
            + f"improved=`{row.get('carry_over_shadow_improved_probe','0')}` "
            + f"overlap=`{row.get('carry_over_shadow_overlap_agents','0')}` "
            + f"step0=`{row.get('carry_over_shadow_step0_max_cluster_size','0')}` "
            + f"step1=`{row.get('carry_over_shadow_step1_max_cluster_size','0')}` "
            + f"baseline=`{row.get('carry_over_shadow_baseline_actionful','0')}/{row.get('carry_over_shadow_baseline_accepted_fw','0')}/{row.get('carry_over_shadow_baseline_blocked_fw','0')}` "
            + f"repair=`{row.get('carry_over_shadow_repair_actionful','0')}/{row.get('carry_over_shadow_repair_accepted_fw','0')}/{row.get('carry_over_shadow_repair_blocked_fw','0')}`"
        )

    Path(args.output_md).write_text("\n".join(lines) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
