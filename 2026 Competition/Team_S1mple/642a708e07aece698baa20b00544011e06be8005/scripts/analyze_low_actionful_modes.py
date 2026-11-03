#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
from collections import Counter, defaultdict
from pathlib import Path


TARGET_REASONS = {
    "frontier_collapse_low_actionful",
    "turn_setup_low_actionful",
    "low_actionful_ratio",
}


def read_repeats_csv(path: Path) -> list[dict[str, str]]:
    with path.open("r", encoding="utf-8", newline="") as fh:
        return list(csv.DictReader(fh))


def parse_float(value: str | None) -> float:
    if not value:
        return 0.0
    try:
        return float(value)
    except ValueError:
        return 0.0


def summarize(rows: list[dict[str, str]]) -> list[dict[str, object]]:
    grouped: dict[str, list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        case_id = row.get("case_id", "").strip()
        if case_id:
            grouped[case_id].append(row)

    summaries: list[dict[str, object]] = []
    for case_id, case_rows in sorted(grouped.items()):
        mode_counts = Counter(
            (row.get("externalFacadeEpisodeOtherExactReasonMode") or "").strip() or "n/a"
            for row in case_rows
        )
        last_reason_counts = Counter(
            (row.get("externalFacadeLastReason") or "").strip() or "n/a"
            for row in case_rows
        )
        target_mode_hits = sum(
            1
            for row in case_rows
            if (row.get("externalFacadeEpisodeOtherExactReasonMode") or "").strip()
            in TARGET_REASONS
        )
        summaries.append(
            {
                "case_id": case_id,
                "runs": len(case_rows),
                "other_mode_counts": mode_counts,
                "last_reason_counts": last_reason_counts,
                "target_mode_hits": target_mode_hits,
                "target_mode_share": target_mode_hits / len(case_rows),
                "turn_setup_mode_hits": mode_counts.get("turn_setup_low_actionful", 0),
                "frontier_collapse_mode_hits": mode_counts.get(
                    "frontier_collapse_low_actionful", 0
                ),
                "low_actionful_mode_hits": mode_counts.get("low_actionful_ratio", 0),
                "num_task_finished_mean": sum(
                    parse_float(row.get("numTaskFinished")) for row in case_rows
                )
                / len(case_rows),
                "planner_time_total_mean": sum(
                    parse_float(row.get("plannerTimeTotalSec")) for row in case_rows
                )
                / len(case_rows),
                "other_fallback_count_mean": sum(
                    parse_float(row.get("externalFacadeEpisodeOtherFallbackCount"))
                    for row in case_rows
                )
                / len(case_rows),
            }
        )
    return summaries


def render_markdown(summaries: list[dict[str, object]]) -> str:
    lines = [
        "# Low-Actionful Offline Analysis",
        "",
        "| case_id | runs | turn_setup mode hits | frontier_collapse mode hits | low_actionful mode hits | target mode share | other mode counts | last reason counts | numTaskFinished mean | plannerTimeTotalSec mean | other fallback mean |",
        "| --- | ---: | ---: | ---: | ---: | ---: | --- | --- | ---: | ---: | ---: |",
    ]
    for row in summaries:
        lines.append(
            "| {case_id} | {runs} | {turn_setup_mode_hits} | {frontier_collapse_mode_hits} | {low_actionful_mode_hits} | {target_mode_share:.3f} | `{other_mode_counts}` | `{last_reason_counts}` | {num_task_finished_mean:.3f} | {planner_time_total_mean:.3f} | {other_fallback_count_mean:.3f} |".format(
                **row
            )
        )
    return "\n".join(lines) + "\n"


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("repeats_csv", nargs="+", help="Path(s) to repeats.csv")
    parser.add_argument(
        "--output-md",
        default="",
        help="Optional markdown output path",
    )
    args = parser.parse_args()

    all_rows: list[dict[str, str]] = []
    for raw in args.repeats_csv:
        all_rows.extend(read_repeats_csv(Path(raw)))

    summaries = summarize(all_rows)
    markdown = render_markdown(summaries)
    print(markdown, end="")

    if args.output_md:
        output_path = Path(args.output_md)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(markdown, encoding="utf-8")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
