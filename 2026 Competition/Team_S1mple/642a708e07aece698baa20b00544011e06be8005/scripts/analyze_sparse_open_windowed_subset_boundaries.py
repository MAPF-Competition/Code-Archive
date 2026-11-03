#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
from collections import Counter, defaultdict
from pathlib import Path


def parse_float(value: str | None) -> float:
    if not value or value == "n/a":
        return 0.0
    try:
        return float(value)
    except ValueError:
        return 0.0


def mean(values: list[float]) -> float:
    if not values:
        return 0.0
    return sum(values) / len(values)


def load_rows(output_root: Path) -> list[dict[str, str]]:
    rows: list[dict[str, str]] = []
    for run_dir in sorted(output_root.iterdir()):
        if not run_dir.is_dir():
            continue
        summary_csv = run_dir / "summary.csv"
        if not summary_csv.exists():
            continue
        with summary_csv.open("r", encoding="utf-8", newline="") as fh:
            rows.extend(csv.DictReader(fh))
    return rows


def build_report(rows: list[dict[str, str]]) -> str:
    by_case: dict[str, list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        by_case[row.get("case_id", "")].append(row)

    lines: list[str] = []
    lines.append("# Sparse-Open Windowed-Subset Commit Boundaries")
    lines.append("")

    for case_id in sorted(by_case):
        case_rows = by_case[case_id]
        fallback_reason_counts = Counter(
            (row.get("externalFacadeEpisodeWindowedSubsetFallbackReasonMode") or "").strip()
            or "n/a"
            for row in case_rows
        )
        lines.append(f"## {case_id}")
        lines.append("")
        lines.append(
            "- runs: {} | attempts mean {:.3f} | commits mean {:.3f} | fallbacks mean {:.3f}".format(
                len(case_rows),
                mean(
                    [
                        parse_float(row.get("externalFacadeEpisodeWindowedSubsetAttemptCount"))
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(row.get("externalFacadeEpisodeWindowedSubsetCommitCount"))
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(row.get("externalFacadeEpisodeWindowedSubsetFallbackCount"))
                        for row in case_rows
                    ]
                ),
            )
        )
        lines.append(
            "- fallback reason counts: `{}`".format(dict(fallback_reason_counts))
        )
        lines.append(
            "- commit boundary: focus {:.3f}, unresolved {:.3f}, clusters {:.3f}, repaired clusters {:.3f}, repaired agents {:.3f}, actionful {:.3f}, acceptance {:.3f}, blocked {:.3f}".format(
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetCommitFocusAgentsMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetCommitUnresolvedForwardAgentsMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetCommitClusterCountMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetCommitRepairedClustersMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetCommitRepairedAgentsMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetCommitActionfulRatioMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetCommitAcceptanceRatioMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetCommitBlockedRatioMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
            )
        )
        lines.append(
            "- fallback boundary: focus {:.3f}, unresolved {:.3f}, clusters {:.3f}, repaired clusters {:.3f}, repaired agents {:.3f}, actionful {:.3f}, acceptance {:.3f}, blocked {:.3f}".format(
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetFallbackFocusAgentsMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetFallbackUnresolvedForwardAgentsMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetFallbackClusterCountMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetFallbackRepairedClustersMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetFallbackRepairedAgentsMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetFallbackActionfulRatioMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetFallbackAcceptanceRatioMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
                mean(
                    [
                        parse_float(
                            row.get(
                                "externalFacadeEpisodeWindowedSubsetFallbackBlockedRatioMean"
                            )
                        )
                        for row in case_rows
                    ]
                ),
            )
        )
        lines.append("")

    lines.append("## Findings")
    lines.append("")
    lines.append(
        "- Prioritize a commit-logic change only if fallback episodes show repaired clusters and repaired agents close to commit episodes, but materially worse acceptance/actionful or higher blocked ratio."
    )
    lines.append(
        "- If fallback episodes are structurally larger rather than merely slightly worse, changing commit thresholds is unlikely to help; subset construction would be the real issue."
    )
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-root", required=True)
    parser.add_argument("--output-md", required=True)
    args = parser.parse_args()

    rows = load_rows(Path(args.output_root))
    report = build_report(rows)
    output_path = Path(args.output_md)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_text(report + "\n", encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
