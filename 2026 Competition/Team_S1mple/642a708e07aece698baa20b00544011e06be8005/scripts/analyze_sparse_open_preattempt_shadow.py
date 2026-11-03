#!/usr/bin/env python3
from __future__ import annotations

import argparse
from collections import Counter
from pathlib import Path


def parse_attempt_rows(output_root: Path) -> list[dict[str, str]]:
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


def ratio(numer: int, denom: int) -> float:
    return numer / denom if denom else 0.0


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--output-md", required=True)
    args = parser.parse_args()

    rows = parse_attempt_rows(Path(args.output_root))
    hits = [row for row in rows if row.get("windowed_subset_preattempt_shadow_hit") == "1"]
    hit_reasons = Counter(row.get("windowed_subset_reason", "n/a") for row in hits)
    hit_commits = sum(1 for row in hits if row.get("windowed_subset_commit") == "1")
    hit_no_gain = sum(1 for row in hits if row.get("windowed_subset_reason") == "windowed_subset_no_gain")
    hit_other = len(hits) - hit_commits - hit_no_gain

    lines: list[str] = []
    lines.append("# Sparse-Open Pre-Attempt Shadow Stability")
    lines.append("")
    lines.append(f"- attempts: `{len(rows)}`")
    lines.append(f"- shadow hits: `{len(hits)}`")
    lines.append(f"- shadow hit reasons: `{dict(hit_reasons)}`")
    lines.append(
        f"- shadow precision on current sample: `{ratio(hit_commits, len(hits)):.3f}` ({hit_commits}/{len(hits)})"
    )
    lines.append(
        f"- shadow recall on committed attempts: `{ratio(hit_commits, sum(1 for row in rows if row.get('windowed_subset_commit') == '1')):.3f}`"
    )
    lines.append(f"- shadow no_gain hits: `{hit_no_gain}`")
    lines.append(f"- shadow other fallback hits: `{hit_other}`")
    lines.append("")
    lines.append("## Recommendation")
    lines.append("")
    if len(hits) == 0:
        lines.append("- No shadow hits were observed. Do not promote this rule to a runtime gate.")
    elif hit_commits == 0:
        lines.append("- The classifier did not capture any accepted attempts. Do not promote it to a runtime gate.")
    else:
        lines.append(
            "- Treat this as a shadow-only classifier until it is rechecked on additional samples. Promote only if precision stays materially above the baseline gate."
        )
        lines.append(
            "- The relevant comparison is `shadow precision` versus the old baseline gate precision of roughly `0.333`."
        )
    lines.append("")

    output_path = Path(args.output_md)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
