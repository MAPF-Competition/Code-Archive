#!/usr/bin/env python3
"""Aggregate repeated benchmark runs into per-run and grouped summaries."""

from __future__ import annotations

import csv
import math
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path


RUN_DIR_PATTERN = re.compile(r"^(host|container)_r(\d+)$")


def parse_cases(path: Path) -> list[dict[str, str]]:
    cases: list[dict[str, str]] = []
    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = raw_line.split("\t")
        while len(parts) < 4:
            parts.append("")
        case_id, input_file, simulation_time, note = parts[:4]
        cases.append(
            {
                "case_id": case_id,
                "input_file": input_file,
                "simulation_time": simulation_time,
                "note": note,
            }
        )
    return cases


def parse_bool(value: str) -> bool | None:
    raw = value.strip().lower()
    if not raw or raw == "n/a":
        return None
    if raw == "true":
        return True
    if raw == "false":
        return False
    raise ValueError(f"unsupported bool value: {value}")


def parse_number(value: str) -> float | int | None:
    raw = value.strip()
    if not raw or raw == "n/a":
        return None
    if re.fullmatch(r"-?\d+", raw):
        return int(raw)
    return float(raw)


def fmt_number(value: float | int | None, digits: int = 3) -> str:
    if value is None:
        return "n/a"
    if isinstance(value, int):
        return str(value)
    if math.isnan(value):
        return "n/a"
    return f"{value:.{digits}f}"


def mean(values: list[float]) -> float | None:
    if not values:
        return None
    return sum(values) / len(values)


def pstdev(values: list[float]) -> float | None:
    if not values:
        return None
    avg = mean(values)
    assert avg is not None
    return math.sqrt(sum((value - avg) ** 2 for value in values) / len(values))


def discover_run_rows(
    cases_file: Path, output_root: Path
) -> tuple[list[dict[str, object]], list[dict[str, str]]]:
    cases = parse_cases(cases_file)
    case_lookup = {case["case_id"]: case for case in cases}
    rows: list[dict[str, object]] = []

    for run_dir in sorted(output_root.iterdir()):
        if not run_dir.is_dir():
            continue
        match = RUN_DIR_PATTERN.match(run_dir.name)
        if not match:
            continue
        summary_csv = run_dir / "summary.csv"
        if not summary_csv.exists():
            continue
        environment = match.group(1)
        repeat_index = int(match.group(2))
        with summary_csv.open("r", encoding="utf-8", newline="") as fh:
            reader = csv.DictReader(fh)
            for record in reader:
                case_id = record["case_id"]
                case = case_lookup.get(case_id, {})
                rows.append(
                    {
                        "environment": environment,
                        "repeat_index": repeat_index,
                        "case_id": case_id,
                        "input_file": case.get("input_file", record.get("input_file", "")),
                        "simulation_time": int(
                            case.get("simulation_time", record.get("simulation_time", "0"))
                        ),
                        "note": case.get("note", record.get("note", "")),
                        "status": record.get("status", "missing"),
                        "exit_code": parse_number(record.get("exit_code", "")),
                        "timed_out": parse_bool(record.get("timed_out", "")),
                        "numTaskFinished": parse_number(record.get("numTaskFinished", "")),
                        "plannerEpisodes": parse_number(record.get("plannerEpisodes", "")),
                        "plannerTimeTotalSec": parse_number(
                            record.get("plannerTimeTotalSec", "")
                        ),
                        "plannerTimeMeanSec": parse_number(
                            record.get("plannerTimeMeanSec", "")
                        ),
                        "plannerTimeMaxSec": parse_number(
                            record.get("plannerTimeMaxSec", "")
                        ),
                        "guidedRelaxFusedChunks": parse_number(
                            record.get("guidedRelaxFusedChunks", "")
                        ),
                        "guidedRelaxFallbackChunks": parse_number(
                            record.get("guidedRelaxFallbackChunks", "")
                        ),
                        "guidedRelaxFusedKernelLaunches": parse_number(
                            record.get("guidedRelaxFusedKernelLaunches", "")
                        ),
                        "guidedRelaxFallbackKernelLaunches": parse_number(
                            record.get("guidedRelaxFallbackKernelLaunches", "")
                        ),
                        "guidedRelaxFusedTargetBatchHits": parse_number(
                            record.get("guidedRelaxFusedTargetBatchHits", "")
                        ),
                        "guidedRelaxFusedTargetBatchMean": parse_number(
                            record.get("guidedRelaxFusedTargetBatchMean", "")
                        ),
                        "guidedRelaxFusedTargetBatchMax": parse_number(
                            record.get("guidedRelaxFusedTargetBatchMax", "")
                        ),
                        "externalFacadeSuccesses": parse_number(
                            record.get("externalFacadeSuccesses", "")
                        ),
                        "externalFacadeFallbacks": parse_number(
                            record.get("externalFacadeFallbacks", "")
                        ),
                        "externalFacadeActionfulRatio": parse_number(
                            record.get("externalFacadeActionfulRatio", "")
                        ),
                        "externalFacadeBlockedForwardRatio": parse_number(
                            record.get("externalFacadeBlockedForwardRatio", "")
                        ),
                        "externalFacadeSparseStep0ShadowProbes": parse_number(
                            record.get("externalFacadeSparseStep0ShadowProbes", "")
                        ),
                        "externalFacadeSparseStep0ShadowSolvedClusters": parse_number(
                            record.get("externalFacadeSparseStep0ShadowSolvedClusters", "")
                        ),
                        "externalFacadeSparseStep0ShadowImprovedClusters": parse_number(
                            record.get("externalFacadeSparseStep0ShadowImprovedClusters", "")
                        ),
                        "externalFacadeSparseStep0ShadowClusterAgents": parse_number(
                            record.get("externalFacadeSparseStep0ShadowClusterAgents", "")
                        ),
                        "externalFacadeSparseStep0ShadowMaxClusterSize": parse_number(
                            record.get("externalFacadeSparseStep0ShadowMaxClusterSize", "")
                        ),
                        "externalFacadeSparseStep0ShadowBaselineActionful": parse_number(
                            record.get("externalFacadeSparseStep0ShadowBaselineActionful", "")
                        ),
                        "externalFacadeSparseStep0ShadowBaselineAcceptedForward": parse_number(
                            record.get("externalFacadeSparseStep0ShadowBaselineAcceptedForward", "")
                        ),
                        "externalFacadeSparseStep0ShadowStep2Actionful": parse_number(
                            record.get("externalFacadeSparseStep0ShadowStep2Actionful", "")
                        ),
                        "externalFacadeSparseStep0ShadowStep2AcceptedForward": parse_number(
                            record.get("externalFacadeSparseStep0ShadowStep2AcceptedForward", "")
                        ),
                        "externalFacadeDestroyRepairShadowProbes": parse_number(
                            record.get("externalFacadeDestroyRepairShadowProbes", "")
                        ),
                        "externalFacadeDestroyRepairShadowSolvedClusters": parse_number(
                            record.get("externalFacadeDestroyRepairShadowSolvedClusters", "")
                        ),
                        "externalFacadeDestroyRepairShadowImprovedClusters": parse_number(
                            record.get("externalFacadeDestroyRepairShadowImprovedClusters", "")
                        ),
                        "externalFacadeDestroyRepairShadowClusterAgents": parse_number(
                            record.get("externalFacadeDestroyRepairShadowClusterAgents", "")
                        ),
                        "externalFacadeDestroyRepairShadowMaxClusterSize": parse_number(
                            record.get("externalFacadeDestroyRepairShadowMaxClusterSize", "")
                        ),
                        "externalFacadeDestroyRepairShadowBaselineActionful": parse_number(
                            record.get("externalFacadeDestroyRepairShadowBaselineActionful", "")
                        ),
                        "externalFacadeDestroyRepairShadowBaselineAcceptedForward": parse_number(
                            record.get("externalFacadeDestroyRepairShadowBaselineAcceptedForward", "")
                        ),
                        "externalFacadeDestroyRepairShadowRepairActionful": parse_number(
                            record.get("externalFacadeDestroyRepairShadowRepairActionful", "")
                        ),
                        "externalFacadeDestroyRepairShadowRepairAcceptedForward": parse_number(
                            record.get("externalFacadeDestroyRepairShadowRepairAcceptedForward", "")
                        ),
                        "externalFacadeBlockedForwardShadowProbes": parse_number(
                            record.get("externalFacadeBlockedForwardShadowProbes", "")
                        ),
                        "externalFacadeBlockedForwardShadowSolvedClusters": parse_number(
                            record.get("externalFacadeBlockedForwardShadowSolvedClusters", "")
                        ),
                        "externalFacadeBlockedForwardShadowImprovedClusters": parse_number(
                            record.get("externalFacadeBlockedForwardShadowImprovedClusters", "")
                        ),
                        "externalFacadeBlockedForwardShadowClusterAgents": parse_number(
                            record.get("externalFacadeBlockedForwardShadowClusterAgents", "")
                        ),
                        "externalFacadeBlockedForwardShadowMaxClusterSize": parse_number(
                            record.get("externalFacadeBlockedForwardShadowMaxClusterSize", "")
                        ),
                        "externalFacadeBlockedForwardShadowBaselineActionful": parse_number(
                            record.get("externalFacadeBlockedForwardShadowBaselineActionful", "")
                        ),
                        "externalFacadeBlockedForwardShadowBaselineAcceptedForward": parse_number(
                            record.get("externalFacadeBlockedForwardShadowBaselineAcceptedForward", "")
                        ),
                        "externalFacadeBlockedForwardShadowRepairActionful": parse_number(
                            record.get("externalFacadeBlockedForwardShadowRepairActionful", "")
                        ),
                        "externalFacadeBlockedForwardShadowRepairAcceptedForward": parse_number(
                            record.get("externalFacadeBlockedForwardShadowRepairAcceptedForward", "")
                        ),
                        "externalFacadeWindowedSubsetProfileEpisodes": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileEpisodes", "")
                        ),
                        "externalFacadeWindowedSubsetProfileFocusAgents": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileFocusAgents", "")
                        ),
                        "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileUnresolvedForwardAgents", "")
                        ),
                        "externalFacadeWindowedSubsetProfileContestedForwardAgents": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileContestedForwardAgents", "")
                        ),
                        "externalFacadeWindowedSubsetProfileTerminalWaitAgents": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileTerminalWaitAgents", "")
                        ),
                        "externalFacadeWindowedSubsetProfileClusterCount": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileClusterCount", "")
                        ),
                        "externalFacadeWindowedSubsetProfileMaxClusterSize": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileMaxClusterSize", "")
                        ),
                        "externalFacadeWindowedSubsetProfileRepairedClusters": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileRepairedClusters", "")
                        ),
                        "externalFacadeWindowedSubsetProfileImprovedClusters": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileImprovedClusters", "")
                        ),
                        "externalFacadeWindowedSubsetProfileRepairedAgents": parse_number(
                            record.get("externalFacadeWindowedSubsetProfileRepairedAgents", "")
                        ),
                        "externalFacadeLastUsed": parse_number(
                            record.get("externalFacadeLastUsed", "")
                        ),
                        "externalFacadeLastHorizon": parse_number(
                            record.get("externalFacadeLastHorizon", "")
                        ),
                        "externalFacadeEpisodeCount": parse_number(
                            record.get("externalFacadeEpisodeCount", "")
                        ),
                        "externalFacadeEpisodeSuccessCount": parse_number(
                            record.get("externalFacadeEpisodeSuccessCount", "")
                        ),
                        "externalFacadeEpisodeFallbackCount": parse_number(
                            record.get("externalFacadeEpisodeFallbackCount", "")
                        ),
                        "externalFacadeEpisodeSuccessPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeSuccessPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeSuccessPlannerP90Ms": parse_number(
                            record.get("externalFacadeEpisodeSuccessPlannerP90Ms", "")
                        ),
                        "externalFacadeEpisodeSuccessPlannerMaxMs": parse_number(
                            record.get("externalFacadeEpisodeSuccessPlannerMaxMs", "")
                        ),
                        "externalFacadeEpisodeFallbackPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeFallbackPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeFallbackPlannerP90Ms": parse_number(
                            record.get("externalFacadeEpisodeFallbackPlannerP90Ms", "")
                        ),
                        "externalFacadeEpisodeFallbackPlannerMaxMs": parse_number(
                            record.get("externalFacadeEpisodeFallbackPlannerMaxMs", "")
                        ),
                        "externalFacadeEpisodeGoalCloseFallbackCount": parse_number(
                            record.get("externalFacadeEpisodeGoalCloseFallbackCount", "")
                        ),
                        "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms": parse_number(
                            record.get("externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms", "")
                        ),
                        "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs": parse_number(
                            record.get("externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs", "")
                        ),
                        "externalFacadeEpisodeGoalCloseFallbackHorizonMean": parse_number(
                            record.get("externalFacadeEpisodeGoalCloseFallbackHorizonMean", "")
                        ),
                        "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare": parse_number(
                            record.get("externalFacadeEpisodeGoalCloseFallbackShortHorizonShare", "")
                        ),
                        "externalFacadeEpisodeConflictFallbackCount": parse_number(
                            record.get("externalFacadeEpisodeConflictFallbackCount", "")
                        ),
                        "externalFacadeEpisodeConflictFallbackPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeConflictFallbackPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeConflictFallbackPlannerP90Ms": parse_number(
                            record.get("externalFacadeEpisodeConflictFallbackPlannerP90Ms", "")
                        ),
                        "externalFacadeEpisodeConflictFallbackPlannerMaxMs": parse_number(
                            record.get("externalFacadeEpisodeConflictFallbackPlannerMaxMs", "")
                        ),
                        "externalFacadeEpisodeConflictFallbackHorizonMean": parse_number(
                            record.get("externalFacadeEpisodeConflictFallbackHorizonMean", "")
                        ),
                        "externalFacadeEpisodeConflictFallbackShortHorizonShare": parse_number(
                            record.get("externalFacadeEpisodeConflictFallbackShortHorizonShare", "")
                        ),
                        "externalFacadeEpisodeOtherFallbackCount": parse_number(
                            record.get("externalFacadeEpisodeOtherFallbackCount", "")
                        ),
                        "externalFacadeEpisodeOtherFallbackPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeOtherFallbackPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeOtherFallbackHorizonMean": parse_number(
                            record.get("externalFacadeEpisodeOtherFallbackHorizonMean", "")
                        ),
                        "externalFacadeEpisodeOtherExactReasonMode": record.get(
                            "externalFacadeEpisodeOtherExactReasonMode", ""
                        ).strip()
                        or None,
                        "externalFacadeEpisodeRawBlockedFallbackCount": parse_number(
                            record.get("externalFacadeEpisodeRawBlockedFallbackCount", "")
                        ),
                        "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeRawBlockedFallbackHorizonMean": parse_number(
                            record.get("externalFacadeEpisodeRawBlockedFallbackHorizonMean", "")
                        ),
                        "externalFacadeEpisodeBlockedFallbackCount": parse_number(
                            record.get("externalFacadeEpisodeBlockedFallbackCount", "")
                        ),
                        "externalFacadeEpisodeBlockedFallbackPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeBlockedFallbackPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeBlockedFallbackHorizonMean": parse_number(
                            record.get("externalFacadeEpisodeBlockedFallbackHorizonMean", "")
                        ),
                        "externalFacadeEpisodeSparseStep0FallbackCount": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0FallbackCount", "")
                        ),
                        "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeSparseStep0FallbackHorizonMean": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0FallbackHorizonMean", "")
                        ),
                        "externalFacadeEpisodeSparseStep0ShadowProbeCount": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0ShadowProbeCount", "")
                        ),
                        "externalFacadeEpisodeSparseStep0ShadowSolvedClusters": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0ShadowSolvedClusters", "")
                        ),
                        "externalFacadeEpisodeSparseStep0ShadowImprovedClusters": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0ShadowImprovedClusters", "")
                        ),
                        "externalFacadeEpisodeSparseStep0ShadowClusterAgents": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0ShadowClusterAgents", "")
                        ),
                        "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0ShadowMaxClusterSize", "")
                        ),
                        "externalFacadeEpisodeSparseStep0ShadowBaselineActionful": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0ShadowBaselineActionful", "")
                        ),
                        "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward", "")
                        ),
                        "externalFacadeEpisodeSparseStep0ShadowStep2Actionful": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0ShadowStep2Actionful", "")
                        ),
                        "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward": parse_number(
                            record.get("externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward", "")
                        ),
                        "externalFacadeEpisodeDestroyRepairShadowProbeCount": parse_number(
                            record.get("externalFacadeEpisodeDestroyRepairShadowProbeCount", "")
                        ),
                        "externalFacadeEpisodeDestroyRepairShadowSolvedClusters": parse_number(
                            record.get("externalFacadeEpisodeDestroyRepairShadowSolvedClusters", "")
                        ),
                        "externalFacadeEpisodeDestroyRepairShadowImprovedClusters": parse_number(
                            record.get("externalFacadeEpisodeDestroyRepairShadowImprovedClusters", "")
                        ),
                        "externalFacadeEpisodeDestroyRepairShadowClusterAgents": parse_number(
                            record.get("externalFacadeEpisodeDestroyRepairShadowClusterAgents", "")
                        ),
                        "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize": parse_number(
                            record.get("externalFacadeEpisodeDestroyRepairShadowMaxClusterSize", "")
                        ),
                        "externalFacadeEpisodeDestroyRepairShadowBaselineActionful": parse_number(
                            record.get("externalFacadeEpisodeDestroyRepairShadowBaselineActionful", "")
                        ),
                        "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward": parse_number(
                            record.get("externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward", "")
                        ),
                        "externalFacadeEpisodeDestroyRepairShadowRepairActionful": parse_number(
                            record.get("externalFacadeEpisodeDestroyRepairShadowRepairActionful", "")
                        ),
                        "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward": parse_number(
                            record.get("externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward", "")
                        ),
                        "externalFacadeEpisodeBlockedForwardShadowProbeCount": parse_number(
                            record.get("externalFacadeEpisodeBlockedForwardShadowProbeCount", "")
                        ),
                        "externalFacadeEpisodeBlockedForwardShadowSolvedClusters": parse_number(
                            record.get("externalFacadeEpisodeBlockedForwardShadowSolvedClusters", "")
                        ),
                        "externalFacadeEpisodeBlockedForwardShadowImprovedClusters": parse_number(
                            record.get("externalFacadeEpisodeBlockedForwardShadowImprovedClusters", "")
                        ),
                        "externalFacadeEpisodeBlockedForwardShadowClusterAgents": parse_number(
                            record.get("externalFacadeEpisodeBlockedForwardShadowClusterAgents", "")
                        ),
                        "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize": parse_number(
                            record.get("externalFacadeEpisodeBlockedForwardShadowMaxClusterSize", "")
                        ),
                        "externalFacadeEpisodeBlockedForwardShadowBaselineActionful": parse_number(
                            record.get("externalFacadeEpisodeBlockedForwardShadowBaselineActionful", "")
                        ),
                        "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward": parse_number(
                            record.get("externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward", "")
                        ),
                        "externalFacadeEpisodeBlockedForwardShadowRepairActionful": parse_number(
                            record.get("externalFacadeEpisodeBlockedForwardShadowRepairActionful", "")
                        ),
                        "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward": parse_number(
                            record.get("externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileCount": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileCount", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileFocusAgents": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileFocusAgents", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileClusterCount": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileClusterCount", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileRepairedClusters", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileImprovedClusters", "")
                        ),
                        "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents": parse_number(
                            record.get("externalFacadeEpisodeWindowedSubsetProfileRepairedAgents", "")
                        ),
                        "externalFacadeEpisodeLowActionfulFallbackCount": parse_number(
                            record.get("externalFacadeEpisodeLowActionfulFallbackCount", "")
                        ),
                        "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeLowActionfulFallbackHorizonMean": parse_number(
                            record.get("externalFacadeEpisodeLowActionfulFallbackHorizonMean", "")
                        ),
                        "externalFacadeEpisodeSparseLowActionfulFallbackCount": parse_number(
                            record.get("externalFacadeEpisodeSparseLowActionfulFallbackCount", "")
                        ),
                        "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs": parse_number(
                            record.get("externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs", "")
                        ),
                        "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean": parse_number(
                            record.get("externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean", "")
                        ),
                        "externalFacadeLastProfile": record.get(
                            "externalFacadeLastProfile", ""
                        ).strip()
                        or None,
                        "externalFacadeLastReason": record.get(
                            "externalFacadeLastReason", ""
                        ).strip()
                        or None,
                        "externalFacadeEpisodeFallbackReasonMode": record.get(
                            "externalFacadeEpisodeFallbackReasonMode", ""
                        ).strip()
                        or None,
                        "wall_sec": parse_number(record.get("wall_sec", "")),
                        "maxrss_kb": parse_number(record.get("maxrss_kb", "")),
                        "numEntryTimeouts": parse_number(
                            record.get("numEntryTimeouts", "")
                        ),
                        "numPlannerErrors": parse_number(
                            record.get("numPlannerErrors", "")
                        ),
                        "numScheduleErrors": parse_number(
                            record.get("numScheduleErrors", "")
                        ),
                        "run_dir": str(run_dir),
                    }
                )

    rows.sort(key=lambda row: (str(row["environment"]), int(row["repeat_index"]), str(row["case_id"])))
    return rows, cases


def main() -> int:
    if len(sys.argv) != 3:
        raise SystemExit(
            "usage: summarize_repeated_benchmarks.py <cases_file> <output_root>"
        )

    cases_file = Path(sys.argv[1])
    output_root = Path(sys.argv[2])
    per_run_csv = output_root / "repeats.csv"
    aggregate_csv = output_root / "aggregate.csv"
    aggregate_md = output_root / "aggregate.md"

    rows, cases = discover_run_rows(cases_file, output_root)
    if not rows:
        raise SystemExit(f"no repeated run summaries found under {output_root}")

    per_run_fieldnames = [
        "environment",
        "repeat_index",
        "case_id",
        "input_file",
        "simulation_time",
        "note",
        "status",
        "exit_code",
        "timed_out",
        "numTaskFinished",
        "plannerEpisodes",
        "plannerTimeTotalSec",
        "plannerTimeMeanSec",
        "plannerTimeMaxSec",
        "guidedRelaxFusedChunks",
        "guidedRelaxFallbackChunks",
        "guidedRelaxFusedKernelLaunches",
        "guidedRelaxFallbackKernelLaunches",
        "guidedRelaxFusedTargetBatchHits",
        "guidedRelaxFusedTargetBatchMean",
        "guidedRelaxFusedTargetBatchMax",
        "externalFacadeSuccesses",
        "externalFacadeFallbacks",
        "externalFacadeActionfulRatio",
        "externalFacadeBlockedForwardRatio",
        "externalFacadeSparseStep0ShadowProbes",
        "externalFacadeSparseStep0ShadowSolvedClusters",
        "externalFacadeSparseStep0ShadowImprovedClusters",
        "externalFacadeSparseStep0ShadowClusterAgents",
        "externalFacadeSparseStep0ShadowMaxClusterSize",
        "externalFacadeSparseStep0ShadowBaselineActionful",
        "externalFacadeSparseStep0ShadowBaselineAcceptedForward",
        "externalFacadeSparseStep0ShadowStep2Actionful",
        "externalFacadeSparseStep0ShadowStep2AcceptedForward",
        "externalFacadeDestroyRepairShadowProbes",
        "externalFacadeDestroyRepairShadowSolvedClusters",
        "externalFacadeDestroyRepairShadowImprovedClusters",
        "externalFacadeDestroyRepairShadowClusterAgents",
        "externalFacadeDestroyRepairShadowMaxClusterSize",
        "externalFacadeDestroyRepairShadowBaselineActionful",
        "externalFacadeDestroyRepairShadowBaselineAcceptedForward",
        "externalFacadeDestroyRepairShadowRepairActionful",
        "externalFacadeDestroyRepairShadowRepairAcceptedForward",
        "externalFacadeBlockedForwardShadowProbes",
        "externalFacadeBlockedForwardShadowSolvedClusters",
        "externalFacadeBlockedForwardShadowImprovedClusters",
        "externalFacadeBlockedForwardShadowClusterAgents",
        "externalFacadeBlockedForwardShadowMaxClusterSize",
        "externalFacadeBlockedForwardShadowBaselineActionful",
        "externalFacadeBlockedForwardShadowBaselineAcceptedForward",
        "externalFacadeBlockedForwardShadowRepairActionful",
        "externalFacadeBlockedForwardShadowRepairAcceptedForward",
        "externalFacadeWindowedSubsetProfileEpisodes",
        "externalFacadeWindowedSubsetProfileFocusAgents",
        "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents",
        "externalFacadeWindowedSubsetProfileContestedForwardAgents",
        "externalFacadeWindowedSubsetProfileTerminalWaitAgents",
        "externalFacadeWindowedSubsetProfileClusterCount",
        "externalFacadeWindowedSubsetProfileMaxClusterSize",
        "externalFacadeWindowedSubsetProfileRepairedClusters",
        "externalFacadeWindowedSubsetProfileImprovedClusters",
        "externalFacadeWindowedSubsetProfileRepairedAgents",
        "externalFacadeLastUsed",
        "externalFacadeLastHorizon",
        "externalFacadeEpisodeCount",
        "externalFacadeEpisodeSuccessCount",
        "externalFacadeEpisodeFallbackCount",
        "externalFacadeEpisodeSuccessPlannerMeanMs",
        "externalFacadeEpisodeSuccessPlannerP90Ms",
        "externalFacadeEpisodeSuccessPlannerMaxMs",
        "externalFacadeEpisodeFallbackPlannerMeanMs",
        "externalFacadeEpisodeFallbackPlannerP90Ms",
        "externalFacadeEpisodeFallbackPlannerMaxMs",
        "externalFacadeEpisodeGoalCloseFallbackCount",
        "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs",
        "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms",
        "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs",
        "externalFacadeEpisodeGoalCloseFallbackHorizonMean",
        "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare",
        "externalFacadeEpisodeConflictFallbackCount",
        "externalFacadeEpisodeConflictFallbackPlannerMeanMs",
        "externalFacadeEpisodeConflictFallbackPlannerP90Ms",
        "externalFacadeEpisodeConflictFallbackPlannerMaxMs",
        "externalFacadeEpisodeConflictFallbackHorizonMean",
        "externalFacadeEpisodeConflictFallbackShortHorizonShare",
        "externalFacadeEpisodeOtherFallbackCount",
        "externalFacadeEpisodeOtherFallbackPlannerMeanMs",
        "externalFacadeEpisodeOtherFallbackHorizonMean",
        "externalFacadeEpisodeOtherExactReasonMode",
        "externalFacadeEpisodeRawBlockedFallbackCount",
        "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs",
        "externalFacadeEpisodeRawBlockedFallbackHorizonMean",
        "externalFacadeEpisodeBlockedFallbackCount",
        "externalFacadeEpisodeBlockedFallbackPlannerMeanMs",
        "externalFacadeEpisodeBlockedFallbackHorizonMean",
        "externalFacadeEpisodeSparseStep0FallbackCount",
        "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs",
        "externalFacadeEpisodeSparseStep0FallbackHorizonMean",
        "externalFacadeEpisodeSparseStep0ShadowProbeCount",
        "externalFacadeEpisodeSparseStep0ShadowSolvedClusters",
        "externalFacadeEpisodeSparseStep0ShadowImprovedClusters",
        "externalFacadeEpisodeSparseStep0ShadowClusterAgents",
        "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize",
        "externalFacadeEpisodeSparseStep0ShadowBaselineActionful",
        "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward",
        "externalFacadeEpisodeSparseStep0ShadowStep2Actionful",
        "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward",
        "externalFacadeEpisodeDestroyRepairShadowProbeCount",
        "externalFacadeEpisodeDestroyRepairShadowSolvedClusters",
        "externalFacadeEpisodeDestroyRepairShadowImprovedClusters",
        "externalFacadeEpisodeDestroyRepairShadowClusterAgents",
        "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize",
        "externalFacadeEpisodeDestroyRepairShadowBaselineActionful",
        "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward",
        "externalFacadeEpisodeDestroyRepairShadowRepairActionful",
        "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward",
        "externalFacadeEpisodeBlockedForwardShadowProbeCount",
        "externalFacadeEpisodeBlockedForwardShadowSolvedClusters",
        "externalFacadeEpisodeBlockedForwardShadowImprovedClusters",
        "externalFacadeEpisodeBlockedForwardShadowClusterAgents",
        "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize",
        "externalFacadeEpisodeBlockedForwardShadowBaselineActionful",
        "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward",
        "externalFacadeEpisodeBlockedForwardShadowRepairActionful",
        "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward",
        "externalFacadeEpisodeWindowedSubsetProfileCount",
        "externalFacadeEpisodeWindowedSubsetProfileFocusAgents",
        "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents",
        "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents",
        "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents",
        "externalFacadeEpisodeWindowedSubsetProfileClusterCount",
        "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize",
        "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters",
        "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters",
        "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents",
        "externalFacadeEpisodeLowActionfulFallbackCount",
        "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs",
        "externalFacadeEpisodeLowActionfulFallbackHorizonMean",
        "externalFacadeEpisodeSparseLowActionfulFallbackCount",
        "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs",
        "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean",
        "externalFacadeLastProfile",
        "externalFacadeLastReason",
        "externalFacadeEpisodeFallbackReasonMode",
        "wall_sec",
        "maxrss_kb",
        "numEntryTimeouts",
        "numPlannerErrors",
        "numScheduleErrors",
        "run_dir",
    ]
    with per_run_csv.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=per_run_fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    grouped: dict[tuple[str, str], list[dict[str, object]]] = defaultdict(list)
    for row in rows:
        grouped[(str(row["environment"]), str(row["case_id"]))].append(row)

    aggregate_rows: list[dict[str, object]] = []
    case_order = {case["case_id"]: index for index, case in enumerate(cases)}
    for (environment, case_id), group_rows in sorted(
        grouped.items(),
        key=lambda item: (item[0][0], case_order.get(item[0][1], 999), item[0][1]),
    ):
        status_counts = Counter(str(row["status"]) for row in group_rows)

        def collect(metric: str) -> list[float]:
            values: list[float] = []
            for row in group_rows:
                value = row.get(metric)
                if value is None:
                    continue
                values.append(float(value))
            return values

        num_task_finished = collect("numTaskFinished")
        wall_sec = collect("wall_sec")
        planner_total = collect("plannerTimeTotalSec")
        fused_launches = collect("guidedRelaxFusedKernelLaunches")
        fallback_launches = collect("guidedRelaxFallbackKernelLaunches")
        batch_mean = collect("guidedRelaxFusedTargetBatchMean")
        facade_successes = collect("externalFacadeSuccesses")
        facade_fallbacks = collect("externalFacadeFallbacks")
        facade_actionful = collect("externalFacadeActionfulRatio")
        facade_blocked = collect("externalFacadeBlockedForwardRatio")
        sparse_shadow_probes = collect("externalFacadeSparseStep0ShadowProbes")
        sparse_shadow_solved_clusters = collect(
            "externalFacadeSparseStep0ShadowSolvedClusters"
        )
        sparse_shadow_improved_clusters = collect(
            "externalFacadeSparseStep0ShadowImprovedClusters"
        )
        sparse_shadow_cluster_agents = collect(
            "externalFacadeSparseStep0ShadowClusterAgents"
        )
        sparse_shadow_max_cluster_size = collect(
            "externalFacadeSparseStep0ShadowMaxClusterSize"
        )
        sparse_shadow_baseline_actionful = collect(
            "externalFacadeSparseStep0ShadowBaselineActionful"
        )
        sparse_shadow_baseline_accepted_forward = collect(
            "externalFacadeSparseStep0ShadowBaselineAcceptedForward"
        )
        sparse_shadow_step2_actionful = collect(
            "externalFacadeSparseStep0ShadowStep2Actionful"
        )
        sparse_shadow_step2_accepted_forward = collect(
            "externalFacadeSparseStep0ShadowStep2AcceptedForward"
        )
        destroy_repair_shadow_probes = collect(
            "externalFacadeDestroyRepairShadowProbes"
        )
        destroy_repair_shadow_solved_clusters = collect(
            "externalFacadeDestroyRepairShadowSolvedClusters"
        )
        destroy_repair_shadow_improved_clusters = collect(
            "externalFacadeDestroyRepairShadowImprovedClusters"
        )
        destroy_repair_shadow_cluster_agents = collect(
            "externalFacadeDestroyRepairShadowClusterAgents"
        )
        destroy_repair_shadow_max_cluster_size = collect(
            "externalFacadeDestroyRepairShadowMaxClusterSize"
        )
        destroy_repair_shadow_baseline_actionful = collect(
            "externalFacadeDestroyRepairShadowBaselineActionful"
        )
        destroy_repair_shadow_baseline_accepted_forward = collect(
            "externalFacadeDestroyRepairShadowBaselineAcceptedForward"
        )
        destroy_repair_shadow_repair_actionful = collect(
            "externalFacadeDestroyRepairShadowRepairActionful"
        )
        destroy_repair_shadow_repair_accepted_forward = collect(
            "externalFacadeDestroyRepairShadowRepairAcceptedForward"
        )
        blocked_forward_shadow_probes = collect(
            "externalFacadeBlockedForwardShadowProbes"
        )
        blocked_forward_shadow_solved_clusters = collect(
            "externalFacadeBlockedForwardShadowSolvedClusters"
        )
        blocked_forward_shadow_improved_clusters = collect(
            "externalFacadeBlockedForwardShadowImprovedClusters"
        )
        blocked_forward_shadow_cluster_agents = collect(
            "externalFacadeBlockedForwardShadowClusterAgents"
        )
        blocked_forward_shadow_max_cluster_size = collect(
            "externalFacadeBlockedForwardShadowMaxClusterSize"
        )
        blocked_forward_shadow_baseline_actionful = collect(
            "externalFacadeBlockedForwardShadowBaselineActionful"
        )
        blocked_forward_shadow_baseline_accepted_forward = collect(
            "externalFacadeBlockedForwardShadowBaselineAcceptedForward"
        )
        blocked_forward_shadow_repair_actionful = collect(
            "externalFacadeBlockedForwardShadowRepairActionful"
        )
        blocked_forward_shadow_repair_accepted_forward = collect(
            "externalFacadeBlockedForwardShadowRepairAcceptedForward"
        )
        windowed_subset_profile_episodes = collect(
            "externalFacadeWindowedSubsetProfileEpisodes"
        )
        windowed_subset_profile_focus_agents = collect(
            "externalFacadeWindowedSubsetProfileFocusAgents"
        )
        windowed_subset_profile_unresolved_forward_agents = collect(
            "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents"
        )
        windowed_subset_profile_contested_forward_agents = collect(
            "externalFacadeWindowedSubsetProfileContestedForwardAgents"
        )
        windowed_subset_profile_terminal_wait_agents = collect(
            "externalFacadeWindowedSubsetProfileTerminalWaitAgents"
        )
        windowed_subset_profile_cluster_count = collect(
            "externalFacadeWindowedSubsetProfileClusterCount"
        )
        windowed_subset_profile_max_cluster_size = collect(
            "externalFacadeWindowedSubsetProfileMaxClusterSize"
        )
        windowed_subset_profile_repaired_clusters = collect(
            "externalFacadeWindowedSubsetProfileRepairedClusters"
        )
        windowed_subset_profile_improved_clusters = collect(
            "externalFacadeWindowedSubsetProfileImprovedClusters"
        )
        windowed_subset_profile_repaired_agents = collect(
            "externalFacadeWindowedSubsetProfileRepairedAgents"
        )
        facade_episode_count = collect("externalFacadeEpisodeCount")
        facade_episode_success_count = collect("externalFacadeEpisodeSuccessCount")
        facade_episode_fallback_count = collect("externalFacadeEpisodeFallbackCount")
        facade_episode_success_planner_mean = collect(
            "externalFacadeEpisodeSuccessPlannerMeanMs"
        )
        facade_episode_success_planner_p90 = collect(
            "externalFacadeEpisodeSuccessPlannerP90Ms"
        )
        facade_episode_success_planner_max = collect(
            "externalFacadeEpisodeSuccessPlannerMaxMs"
        )
        facade_episode_fallback_planner_mean = collect(
            "externalFacadeEpisodeFallbackPlannerMeanMs"
        )
        facade_episode_fallback_planner_p90 = collect(
            "externalFacadeEpisodeFallbackPlannerP90Ms"
        )
        facade_episode_fallback_planner_max = collect(
            "externalFacadeEpisodeFallbackPlannerMaxMs"
        )
        goal_close_fallback_count = collect("externalFacadeEpisodeGoalCloseFallbackCount")
        goal_close_fallback_planner_mean = collect(
            "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs"
        )
        goal_close_fallback_planner_p90 = collect(
            "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms"
        )
        goal_close_fallback_planner_max = collect(
            "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs"
        )
        goal_close_fallback_horizon_mean = collect(
            "externalFacadeEpisodeGoalCloseFallbackHorizonMean"
        )
        goal_close_fallback_short_share = collect(
            "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare"
        )
        conflict_fallback_count = collect("externalFacadeEpisodeConflictFallbackCount")
        conflict_fallback_planner_mean = collect(
            "externalFacadeEpisodeConflictFallbackPlannerMeanMs"
        )
        conflict_fallback_planner_p90 = collect(
            "externalFacadeEpisodeConflictFallbackPlannerP90Ms"
        )
        conflict_fallback_planner_max = collect(
            "externalFacadeEpisodeConflictFallbackPlannerMaxMs"
        )
        conflict_fallback_horizon_mean = collect(
            "externalFacadeEpisodeConflictFallbackHorizonMean"
        )
        conflict_fallback_short_share = collect(
            "externalFacadeEpisodeConflictFallbackShortHorizonShare"
        )
        other_fallback_count = collect("externalFacadeEpisodeOtherFallbackCount")
        other_fallback_planner_mean = collect(
            "externalFacadeEpisodeOtherFallbackPlannerMeanMs"
        )
        other_fallback_horizon_mean = collect(
            "externalFacadeEpisodeOtherFallbackHorizonMean"
        )
        other_exact_reason_counts = Counter(
            str(row["externalFacadeEpisodeOtherExactReasonMode"])
            for row in group_rows
            if row.get("externalFacadeEpisodeOtherExactReasonMode")
        )
        other_exact_reason_mode = None
        if other_exact_reason_counts:
            other_exact_reason_mode = sorted(
                other_exact_reason_counts.items(),
                key=lambda item: (-item[1], item[0]),
            )[0][0]
        raw_blocked_count = collect("externalFacadeEpisodeRawBlockedFallbackCount")
        raw_blocked_planner_mean = collect(
            "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs"
        )
        raw_blocked_horizon_mean = collect(
            "externalFacadeEpisodeRawBlockedFallbackHorizonMean"
        )
        blocked_count = collect("externalFacadeEpisodeBlockedFallbackCount")
        blocked_planner_mean = collect(
            "externalFacadeEpisodeBlockedFallbackPlannerMeanMs"
        )
        blocked_horizon_mean = collect(
            "externalFacadeEpisodeBlockedFallbackHorizonMean"
        )
        sparse_step0_count = collect("externalFacadeEpisodeSparseStep0FallbackCount")
        sparse_step0_planner_mean = collect(
            "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs"
        )
        sparse_step0_horizon_mean = collect(
            "externalFacadeEpisodeSparseStep0FallbackHorizonMean"
        )
        sparse_step0_shadow_probe_count = collect(
            "externalFacadeEpisodeSparseStep0ShadowProbeCount"
        )
        sparse_step0_shadow_solved_clusters = collect(
            "externalFacadeEpisodeSparseStep0ShadowSolvedClusters"
        )
        sparse_step0_shadow_improved_clusters = collect(
            "externalFacadeEpisodeSparseStep0ShadowImprovedClusters"
        )
        sparse_step0_shadow_cluster_agents = collect(
            "externalFacadeEpisodeSparseStep0ShadowClusterAgents"
        )
        sparse_step0_shadow_max_cluster_size = collect(
            "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize"
        )
        sparse_step0_shadow_baseline_actionful = collect(
            "externalFacadeEpisodeSparseStep0ShadowBaselineActionful"
        )
        sparse_step0_shadow_baseline_accepted_forward = collect(
            "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward"
        )
        sparse_step0_shadow_step2_actionful = collect(
            "externalFacadeEpisodeSparseStep0ShadowStep2Actionful"
        )
        sparse_step0_shadow_step2_accepted_forward = collect(
            "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward"
        )
        destroy_repair_shadow_probe_count = collect(
            "externalFacadeEpisodeDestroyRepairShadowProbeCount"
        )
        destroy_repair_shadow_episode_solved_clusters = collect(
            "externalFacadeEpisodeDestroyRepairShadowSolvedClusters"
        )
        destroy_repair_shadow_episode_improved_clusters = collect(
            "externalFacadeEpisodeDestroyRepairShadowImprovedClusters"
        )
        destroy_repair_shadow_episode_cluster_agents = collect(
            "externalFacadeEpisodeDestroyRepairShadowClusterAgents"
        )
        destroy_repair_shadow_episode_max_cluster_size = collect(
            "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize"
        )
        destroy_repair_shadow_episode_baseline_actionful = collect(
            "externalFacadeEpisodeDestroyRepairShadowBaselineActionful"
        )
        destroy_repair_shadow_episode_baseline_accepted_forward = collect(
            "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward"
        )
        destroy_repair_shadow_episode_repair_actionful = collect(
            "externalFacadeEpisodeDestroyRepairShadowRepairActionful"
        )
        destroy_repair_shadow_episode_repair_accepted_forward = collect(
            "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward"
        )
        blocked_forward_shadow_probe_count = collect(
            "externalFacadeEpisodeBlockedForwardShadowProbeCount"
        )
        blocked_forward_shadow_episode_solved_clusters = collect(
            "externalFacadeEpisodeBlockedForwardShadowSolvedClusters"
        )
        blocked_forward_shadow_episode_improved_clusters = collect(
            "externalFacadeEpisodeBlockedForwardShadowImprovedClusters"
        )
        blocked_forward_shadow_episode_cluster_agents = collect(
            "externalFacadeEpisodeBlockedForwardShadowClusterAgents"
        )
        blocked_forward_shadow_episode_max_cluster_size = collect(
            "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize"
        )
        blocked_forward_shadow_episode_baseline_actionful = collect(
            "externalFacadeEpisodeBlockedForwardShadowBaselineActionful"
        )
        blocked_forward_shadow_episode_baseline_accepted_forward = collect(
            "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward"
        )
        blocked_forward_shadow_episode_repair_actionful = collect(
            "externalFacadeEpisodeBlockedForwardShadowRepairActionful"
        )
        blocked_forward_shadow_episode_repair_accepted_forward = collect(
            "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward"
        )
        windowed_subset_episode_count = collect(
            "externalFacadeEpisodeWindowedSubsetProfileCount"
        )
        windowed_subset_episode_focus_agents = collect(
            "externalFacadeEpisodeWindowedSubsetProfileFocusAgents"
        )
        windowed_subset_episode_unresolved_forward_agents = collect(
            "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents"
        )
        windowed_subset_episode_contested_forward_agents = collect(
            "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents"
        )
        windowed_subset_episode_terminal_wait_agents = collect(
            "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents"
        )
        windowed_subset_episode_cluster_count = collect(
            "externalFacadeEpisodeWindowedSubsetProfileClusterCount"
        )
        windowed_subset_episode_max_cluster_size = collect(
            "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize"
        )
        windowed_subset_episode_repaired_clusters = collect(
            "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters"
        )
        windowed_subset_episode_improved_clusters = collect(
            "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters"
        )
        windowed_subset_episode_repaired_agents = collect(
            "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents"
        )
        low_actionful_count = collect("externalFacadeEpisodeLowActionfulFallbackCount")
        low_actionful_planner_mean = collect(
            "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs"
        )
        low_actionful_horizon_mean = collect(
            "externalFacadeEpisodeLowActionfulFallbackHorizonMean"
        )
        sparse_low_actionful_count = collect(
            "externalFacadeEpisodeSparseLowActionfulFallbackCount"
        )
        sparse_low_actionful_planner_mean = collect(
            "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs"
        )
        sparse_low_actionful_horizon_mean = collect(
            "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean"
        )
        entry_timeouts = collect("numEntryTimeouts")
        last_profile_counts = Counter(
            str(row["externalFacadeLastProfile"])
            for row in group_rows
            if row.get("externalFacadeLastProfile")
        )
        last_profile_mode = None
        if last_profile_counts:
            last_profile_mode = sorted(
                last_profile_counts.items(),
                key=lambda item: (-item[1], item[0]),
            )[0][0]
        last_reason_counts = Counter(
            str(row["externalFacadeLastReason"])
            for row in group_rows
            if row.get("externalFacadeLastReason")
        )
        last_reason_mode = None
        if last_reason_counts:
            last_reason_mode = sorted(
                last_reason_counts.items(),
                key=lambda item: (-item[1], item[0]),
            )[0][0]
        episode_fallback_reason_counts = Counter(
            str(row["externalFacadeEpisodeFallbackReasonMode"])
            for row in group_rows
            if row.get("externalFacadeEpisodeFallbackReasonMode")
        )
        episode_fallback_reason_mode = None
        if episode_fallback_reason_counts:
            episode_fallback_reason_mode = sorted(
                episode_fallback_reason_counts.items(),
                key=lambda item: (-item[1], item[0]),
            )[0][0]

        aggregate_rows.append(
            {
                "environment": environment,
                "case_id": case_id,
                "repeat_count": len(group_rows),
                "ok_runs": status_counts.get("ok", 0),
                "failed_runs": status_counts.get("failed", 0),
                "timed_out_runs": status_counts.get("timed_out", 0),
                "status_set": ",".join(sorted(status_counts)),
                "numTaskFinished_mean": mean(num_task_finished),
                "numTaskFinished_std": pstdev(num_task_finished),
                "numTaskFinished_min": min(num_task_finished) if num_task_finished else None,
                "numTaskFinished_max": max(num_task_finished) if num_task_finished else None,
                "wall_sec_mean": mean(wall_sec),
                "wall_sec_std": pstdev(wall_sec),
                "wall_sec_min": min(wall_sec) if wall_sec else None,
                "wall_sec_max": max(wall_sec) if wall_sec else None,
                "plannerTimeTotalSec_mean": mean(planner_total),
                "plannerTimeTotalSec_std": pstdev(planner_total),
                "guidedRelaxFusedKernelLaunches_mean": mean(fused_launches),
                "guidedRelaxFusedKernelLaunches_std": pstdev(fused_launches),
                "guidedRelaxFallbackKernelLaunches_mean": mean(fallback_launches),
                "guidedRelaxFallbackKernelLaunches_std": pstdev(fallback_launches),
                "guidedRelaxFusedTargetBatchMean_mean": mean(batch_mean),
                "guidedRelaxFusedTargetBatchMean_std": pstdev(batch_mean),
                "externalFacadeSuccesses_mean": mean(facade_successes),
                "externalFacadeSuccesses_std": pstdev(facade_successes),
                "externalFacadeFallbacks_mean": mean(facade_fallbacks),
                "externalFacadeFallbacks_std": pstdev(facade_fallbacks),
                "externalFacadeActionfulRatio_mean": mean(facade_actionful),
                "externalFacadeActionfulRatio_std": pstdev(facade_actionful),
                "externalFacadeBlockedForwardRatio_mean": mean(facade_blocked),
                "externalFacadeBlockedForwardRatio_std": pstdev(facade_blocked),
                "externalFacadeSparseStep0ShadowProbes_mean": mean(sparse_shadow_probes),
                "externalFacadeSparseStep0ShadowProbes_std": pstdev(sparse_shadow_probes),
                "externalFacadeSparseStep0ShadowSolvedClusters_mean": mean(
                    sparse_shadow_solved_clusters
                ),
                "externalFacadeSparseStep0ShadowSolvedClusters_std": pstdev(
                    sparse_shadow_solved_clusters
                ),
                "externalFacadeSparseStep0ShadowImprovedClusters_mean": mean(
                    sparse_shadow_improved_clusters
                ),
                "externalFacadeSparseStep0ShadowImprovedClusters_std": pstdev(
                    sparse_shadow_improved_clusters
                ),
                "externalFacadeSparseStep0ShadowClusterAgents_mean": mean(
                    sparse_shadow_cluster_agents
                ),
                "externalFacadeSparseStep0ShadowClusterAgents_std": pstdev(
                    sparse_shadow_cluster_agents
                ),
                "externalFacadeSparseStep0ShadowMaxClusterSize_mean": mean(
                    sparse_shadow_max_cluster_size
                ),
                "externalFacadeSparseStep0ShadowMaxClusterSize_std": pstdev(
                    sparse_shadow_max_cluster_size
                ),
                "externalFacadeSparseStep0ShadowBaselineActionful_mean": mean(
                    sparse_shadow_baseline_actionful
                ),
                "externalFacadeSparseStep0ShadowBaselineActionful_std": pstdev(
                    sparse_shadow_baseline_actionful
                ),
                "externalFacadeSparseStep0ShadowBaselineAcceptedForward_mean": mean(
                    sparse_shadow_baseline_accepted_forward
                ),
                "externalFacadeSparseStep0ShadowBaselineAcceptedForward_std": pstdev(
                    sparse_shadow_baseline_accepted_forward
                ),
                "externalFacadeSparseStep0ShadowStep2Actionful_mean": mean(
                    sparse_shadow_step2_actionful
                ),
                "externalFacadeSparseStep0ShadowStep2Actionful_std": pstdev(
                    sparse_shadow_step2_actionful
                ),
                "externalFacadeSparseStep0ShadowStep2AcceptedForward_mean": mean(
                    sparse_shadow_step2_accepted_forward
                ),
                "externalFacadeSparseStep0ShadowStep2AcceptedForward_std": pstdev(
                    sparse_shadow_step2_accepted_forward
                ),
                "externalFacadeDestroyRepairShadowProbes_mean": mean(
                    destroy_repair_shadow_probes
                ),
                "externalFacadeDestroyRepairShadowProbes_std": pstdev(
                    destroy_repair_shadow_probes
                ),
                "externalFacadeDestroyRepairShadowSolvedClusters_mean": mean(
                    destroy_repair_shadow_solved_clusters
                ),
                "externalFacadeDestroyRepairShadowSolvedClusters_std": pstdev(
                    destroy_repair_shadow_solved_clusters
                ),
                "externalFacadeDestroyRepairShadowImprovedClusters_mean": mean(
                    destroy_repair_shadow_improved_clusters
                ),
                "externalFacadeDestroyRepairShadowImprovedClusters_std": pstdev(
                    destroy_repair_shadow_improved_clusters
                ),
                "externalFacadeDestroyRepairShadowClusterAgents_mean": mean(
                    destroy_repair_shadow_cluster_agents
                ),
                "externalFacadeDestroyRepairShadowClusterAgents_std": pstdev(
                    destroy_repair_shadow_cluster_agents
                ),
                "externalFacadeDestroyRepairShadowMaxClusterSize_mean": mean(
                    destroy_repair_shadow_max_cluster_size
                ),
                "externalFacadeDestroyRepairShadowMaxClusterSize_std": pstdev(
                    destroy_repair_shadow_max_cluster_size
                ),
                "externalFacadeDestroyRepairShadowBaselineActionful_mean": mean(
                    destroy_repair_shadow_baseline_actionful
                ),
                "externalFacadeDestroyRepairShadowBaselineActionful_std": pstdev(
                    destroy_repair_shadow_baseline_actionful
                ),
                "externalFacadeDestroyRepairShadowBaselineAcceptedForward_mean": mean(
                    destroy_repair_shadow_baseline_accepted_forward
                ),
                "externalFacadeDestroyRepairShadowBaselineAcceptedForward_std": pstdev(
                    destroy_repair_shadow_baseline_accepted_forward
                ),
                "externalFacadeDestroyRepairShadowRepairActionful_mean": mean(
                    destroy_repair_shadow_repair_actionful
                ),
                "externalFacadeDestroyRepairShadowRepairActionful_std": pstdev(
                    destroy_repair_shadow_repair_actionful
                ),
                "externalFacadeDestroyRepairShadowRepairAcceptedForward_mean": mean(
                    destroy_repair_shadow_repair_accepted_forward
                ),
                "externalFacadeDestroyRepairShadowRepairAcceptedForward_std": pstdev(
                    destroy_repair_shadow_repair_accepted_forward
                ),
                "externalFacadeBlockedForwardShadowProbes_mean": mean(
                    blocked_forward_shadow_probes
                ),
                "externalFacadeBlockedForwardShadowProbes_std": pstdev(
                    blocked_forward_shadow_probes
                ),
                "externalFacadeBlockedForwardShadowSolvedClusters_mean": mean(
                    blocked_forward_shadow_solved_clusters
                ),
                "externalFacadeBlockedForwardShadowSolvedClusters_std": pstdev(
                    blocked_forward_shadow_solved_clusters
                ),
                "externalFacadeBlockedForwardShadowImprovedClusters_mean": mean(
                    blocked_forward_shadow_improved_clusters
                ),
                "externalFacadeBlockedForwardShadowImprovedClusters_std": pstdev(
                    blocked_forward_shadow_improved_clusters
                ),
                "externalFacadeBlockedForwardShadowClusterAgents_mean": mean(
                    blocked_forward_shadow_cluster_agents
                ),
                "externalFacadeBlockedForwardShadowClusterAgents_std": pstdev(
                    blocked_forward_shadow_cluster_agents
                ),
                "externalFacadeBlockedForwardShadowMaxClusterSize_mean": mean(
                    blocked_forward_shadow_max_cluster_size
                ),
                "externalFacadeBlockedForwardShadowMaxClusterSize_std": pstdev(
                    blocked_forward_shadow_max_cluster_size
                ),
                "externalFacadeBlockedForwardShadowBaselineActionful_mean": mean(
                    blocked_forward_shadow_baseline_actionful
                ),
                "externalFacadeBlockedForwardShadowBaselineActionful_std": pstdev(
                    blocked_forward_shadow_baseline_actionful
                ),
                "externalFacadeBlockedForwardShadowBaselineAcceptedForward_mean": mean(
                    blocked_forward_shadow_baseline_accepted_forward
                ),
                "externalFacadeBlockedForwardShadowBaselineAcceptedForward_std": pstdev(
                    blocked_forward_shadow_baseline_accepted_forward
                ),
                "externalFacadeBlockedForwardShadowRepairActionful_mean": mean(
                    blocked_forward_shadow_repair_actionful
                ),
                "externalFacadeBlockedForwardShadowRepairActionful_std": pstdev(
                    blocked_forward_shadow_repair_actionful
                ),
                "externalFacadeBlockedForwardShadowRepairAcceptedForward_mean": mean(
                    blocked_forward_shadow_repair_accepted_forward
                ),
                "externalFacadeBlockedForwardShadowRepairAcceptedForward_std": pstdev(
                    blocked_forward_shadow_repair_accepted_forward
                ),
                "externalFacadeWindowedSubsetProfileEpisodes_mean": mean(
                    windowed_subset_profile_episodes
                ),
                "externalFacadeWindowedSubsetProfileEpisodes_std": pstdev(
                    windowed_subset_profile_episodes
                ),
                "externalFacadeWindowedSubsetProfileFocusAgents_mean": mean(
                    windowed_subset_profile_focus_agents
                ),
                "externalFacadeWindowedSubsetProfileFocusAgents_std": pstdev(
                    windowed_subset_profile_focus_agents
                ),
                "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents_mean": mean(
                    windowed_subset_profile_unresolved_forward_agents
                ),
                "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents_std": pstdev(
                    windowed_subset_profile_unresolved_forward_agents
                ),
                "externalFacadeWindowedSubsetProfileContestedForwardAgents_mean": mean(
                    windowed_subset_profile_contested_forward_agents
                ),
                "externalFacadeWindowedSubsetProfileContestedForwardAgents_std": pstdev(
                    windowed_subset_profile_contested_forward_agents
                ),
                "externalFacadeWindowedSubsetProfileTerminalWaitAgents_mean": mean(
                    windowed_subset_profile_terminal_wait_agents
                ),
                "externalFacadeWindowedSubsetProfileTerminalWaitAgents_std": pstdev(
                    windowed_subset_profile_terminal_wait_agents
                ),
                "externalFacadeWindowedSubsetProfileClusterCount_mean": mean(
                    windowed_subset_profile_cluster_count
                ),
                "externalFacadeWindowedSubsetProfileClusterCount_std": pstdev(
                    windowed_subset_profile_cluster_count
                ),
                "externalFacadeWindowedSubsetProfileMaxClusterSize_mean": mean(
                    windowed_subset_profile_max_cluster_size
                ),
                "externalFacadeWindowedSubsetProfileMaxClusterSize_std": pstdev(
                    windowed_subset_profile_max_cluster_size
                ),
                "externalFacadeWindowedSubsetProfileRepairedClusters_mean": mean(
                    windowed_subset_profile_repaired_clusters
                ),
                "externalFacadeWindowedSubsetProfileRepairedClusters_std": pstdev(
                    windowed_subset_profile_repaired_clusters
                ),
                "externalFacadeWindowedSubsetProfileImprovedClusters_mean": mean(
                    windowed_subset_profile_improved_clusters
                ),
                "externalFacadeWindowedSubsetProfileImprovedClusters_std": pstdev(
                    windowed_subset_profile_improved_clusters
                ),
                "externalFacadeWindowedSubsetProfileRepairedAgents_mean": mean(
                    windowed_subset_profile_repaired_agents
                ),
                "externalFacadeWindowedSubsetProfileRepairedAgents_std": pstdev(
                    windowed_subset_profile_repaired_agents
                ),
                "externalFacadeEpisodeCount_mean": mean(facade_episode_count),
                "externalFacadeEpisodeCount_std": pstdev(facade_episode_count),
                "externalFacadeEpisodeSuccessCount_mean": mean(
                    facade_episode_success_count
                ),
                "externalFacadeEpisodeSuccessCount_std": pstdev(
                    facade_episode_success_count
                ),
                "externalFacadeEpisodeFallbackCount_mean": mean(
                    facade_episode_fallback_count
                ),
                "externalFacadeEpisodeFallbackCount_std": pstdev(
                    facade_episode_fallback_count
                ),
                "externalFacadeEpisodeSuccessPlannerMeanMs_mean": mean(
                    facade_episode_success_planner_mean
                ),
                "externalFacadeEpisodeSuccessPlannerMeanMs_std": pstdev(
                    facade_episode_success_planner_mean
                ),
                "externalFacadeEpisodeSuccessPlannerP90Ms_mean": mean(
                    facade_episode_success_planner_p90
                ),
                "externalFacadeEpisodeSuccessPlannerP90Ms_std": pstdev(
                    facade_episode_success_planner_p90
                ),
                "externalFacadeEpisodeSuccessPlannerMaxMs_mean": mean(
                    facade_episode_success_planner_max
                ),
                "externalFacadeEpisodeSuccessPlannerMaxMs_std": pstdev(
                    facade_episode_success_planner_max
                ),
                "externalFacadeEpisodeFallbackPlannerMeanMs_mean": mean(
                    facade_episode_fallback_planner_mean
                ),
                "externalFacadeEpisodeFallbackPlannerMeanMs_std": pstdev(
                    facade_episode_fallback_planner_mean
                ),
                "externalFacadeEpisodeFallbackPlannerP90Ms_mean": mean(
                    facade_episode_fallback_planner_p90
                ),
                "externalFacadeEpisodeFallbackPlannerP90Ms_std": pstdev(
                    facade_episode_fallback_planner_p90
                ),
                "externalFacadeEpisodeFallbackPlannerMaxMs_mean": mean(
                    facade_episode_fallback_planner_max
                ),
                "externalFacadeEpisodeFallbackPlannerMaxMs_std": pstdev(
                    facade_episode_fallback_planner_max
                ),
                "externalFacadeEpisodeGoalCloseFallbackCount_mean": mean(
                    goal_close_fallback_count
                ),
                "externalFacadeEpisodeGoalCloseFallbackCount_std": pstdev(
                    goal_close_fallback_count
                ),
                "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs_mean": mean(
                    goal_close_fallback_planner_mean
                ),
                "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs_std": pstdev(
                    goal_close_fallback_planner_mean
                ),
                "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms_mean": mean(
                    goal_close_fallback_planner_p90
                ),
                "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms_std": pstdev(
                    goal_close_fallback_planner_p90
                ),
                "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs_mean": mean(
                    goal_close_fallback_planner_max
                ),
                "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs_std": pstdev(
                    goal_close_fallback_planner_max
                ),
                "externalFacadeEpisodeGoalCloseFallbackHorizonMean_mean": mean(
                    goal_close_fallback_horizon_mean
                ),
                "externalFacadeEpisodeGoalCloseFallbackHorizonMean_std": pstdev(
                    goal_close_fallback_horizon_mean
                ),
                "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare_mean": mean(
                    goal_close_fallback_short_share
                ),
                "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare_std": pstdev(
                    goal_close_fallback_short_share
                ),
                "externalFacadeEpisodeConflictFallbackCount_mean": mean(
                    conflict_fallback_count
                ),
                "externalFacadeEpisodeConflictFallbackCount_std": pstdev(
                    conflict_fallback_count
                ),
                "externalFacadeEpisodeConflictFallbackPlannerMeanMs_mean": mean(
                    conflict_fallback_planner_mean
                ),
                "externalFacadeEpisodeConflictFallbackPlannerMeanMs_std": pstdev(
                    conflict_fallback_planner_mean
                ),
                "externalFacadeEpisodeConflictFallbackPlannerP90Ms_mean": mean(
                    conflict_fallback_planner_p90
                ),
                "externalFacadeEpisodeConflictFallbackPlannerP90Ms_std": pstdev(
                    conflict_fallback_planner_p90
                ),
                "externalFacadeEpisodeConflictFallbackPlannerMaxMs_mean": mean(
                    conflict_fallback_planner_max
                ),
                "externalFacadeEpisodeConflictFallbackPlannerMaxMs_std": pstdev(
                    conflict_fallback_planner_max
                ),
                "externalFacadeEpisodeConflictFallbackHorizonMean_mean": mean(
                    conflict_fallback_horizon_mean
                ),
                "externalFacadeEpisodeConflictFallbackHorizonMean_std": pstdev(
                    conflict_fallback_horizon_mean
                ),
                "externalFacadeEpisodeConflictFallbackShortHorizonShare_mean": mean(
                    conflict_fallback_short_share
                ),
                "externalFacadeEpisodeConflictFallbackShortHorizonShare_std": pstdev(
                    conflict_fallback_short_share
                ),
                "externalFacadeEpisodeOtherFallbackCount_mean": mean(
                    other_fallback_count
                ),
                "externalFacadeEpisodeOtherFallbackCount_std": pstdev(
                    other_fallback_count
                ),
                "externalFacadeEpisodeOtherFallbackPlannerMeanMs_mean": mean(
                    other_fallback_planner_mean
                ),
                "externalFacadeEpisodeOtherFallbackPlannerMeanMs_std": pstdev(
                    other_fallback_planner_mean
                ),
                "externalFacadeEpisodeOtherFallbackHorizonMean_mean": mean(
                    other_fallback_horizon_mean
                ),
                "externalFacadeEpisodeOtherFallbackHorizonMean_std": pstdev(
                    other_fallback_horizon_mean
                ),
                "externalFacadeEpisodeOtherExactReasonMode_mode": other_exact_reason_mode,
                "externalFacadeEpisodeRawBlockedFallbackCount_mean": mean(raw_blocked_count),
                "externalFacadeEpisodeRawBlockedFallbackCount_std": pstdev(raw_blocked_count),
                "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs_mean": mean(
                    raw_blocked_planner_mean
                ),
                "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs_std": pstdev(
                    raw_blocked_planner_mean
                ),
                "externalFacadeEpisodeRawBlockedFallbackHorizonMean_mean": mean(
                    raw_blocked_horizon_mean
                ),
                "externalFacadeEpisodeRawBlockedFallbackHorizonMean_std": pstdev(
                    raw_blocked_horizon_mean
                ),
                "externalFacadeEpisodeBlockedFallbackCount_mean": mean(blocked_count),
                "externalFacadeEpisodeBlockedFallbackCount_std": pstdev(blocked_count),
                "externalFacadeEpisodeBlockedFallbackPlannerMeanMs_mean": mean(
                    blocked_planner_mean
                ),
                "externalFacadeEpisodeBlockedFallbackPlannerMeanMs_std": pstdev(
                    blocked_planner_mean
                ),
                "externalFacadeEpisodeBlockedFallbackHorizonMean_mean": mean(
                    blocked_horizon_mean
                ),
                "externalFacadeEpisodeBlockedFallbackHorizonMean_std": pstdev(
                    blocked_horizon_mean
                ),
                "externalFacadeEpisodeSparseStep0FallbackCount_mean": mean(
                    sparse_step0_count
                ),
                "externalFacadeEpisodeSparseStep0FallbackCount_std": pstdev(
                    sparse_step0_count
                ),
                "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs_mean": mean(
                    sparse_step0_planner_mean
                ),
                "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs_std": pstdev(
                    sparse_step0_planner_mean
                ),
                "externalFacadeEpisodeSparseStep0FallbackHorizonMean_mean": mean(
                    sparse_step0_horizon_mean
                ),
                "externalFacadeEpisodeSparseStep0FallbackHorizonMean_std": pstdev(
                    sparse_step0_horizon_mean
                ),
                "externalFacadeEpisodeSparseStep0ShadowProbeCount_mean": mean(
                    sparse_step0_shadow_probe_count
                ),
                "externalFacadeEpisodeSparseStep0ShadowProbeCount_std": pstdev(
                    sparse_step0_shadow_probe_count
                ),
                "externalFacadeEpisodeSparseStep0ShadowSolvedClusters_mean": mean(
                    sparse_step0_shadow_solved_clusters
                ),
                "externalFacadeEpisodeSparseStep0ShadowSolvedClusters_std": pstdev(
                    sparse_step0_shadow_solved_clusters
                ),
                "externalFacadeEpisodeSparseStep0ShadowImprovedClusters_mean": mean(
                    sparse_step0_shadow_improved_clusters
                ),
                "externalFacadeEpisodeSparseStep0ShadowImprovedClusters_std": pstdev(
                    sparse_step0_shadow_improved_clusters
                ),
                "externalFacadeEpisodeSparseStep0ShadowClusterAgents_mean": mean(
                    sparse_step0_shadow_cluster_agents
                ),
                "externalFacadeEpisodeSparseStep0ShadowClusterAgents_std": pstdev(
                    sparse_step0_shadow_cluster_agents
                ),
                "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize_mean": mean(
                    sparse_step0_shadow_max_cluster_size
                ),
                "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize_std": pstdev(
                    sparse_step0_shadow_max_cluster_size
                ),
                "externalFacadeEpisodeSparseStep0ShadowBaselineActionful_mean": mean(
                    sparse_step0_shadow_baseline_actionful
                ),
                "externalFacadeEpisodeSparseStep0ShadowBaselineActionful_std": pstdev(
                    sparse_step0_shadow_baseline_actionful
                ),
                "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward_mean": mean(
                    sparse_step0_shadow_baseline_accepted_forward
                ),
                "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward_std": pstdev(
                    sparse_step0_shadow_baseline_accepted_forward
                ),
                "externalFacadeEpisodeSparseStep0ShadowStep2Actionful_mean": mean(
                    sparse_step0_shadow_step2_actionful
                ),
                "externalFacadeEpisodeSparseStep0ShadowStep2Actionful_std": pstdev(
                    sparse_step0_shadow_step2_actionful
                ),
                "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward_mean": mean(
                    sparse_step0_shadow_step2_accepted_forward
                ),
                "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward_std": pstdev(
                    sparse_step0_shadow_step2_accepted_forward
                ),
                "externalFacadeEpisodeDestroyRepairShadowProbeCount_mean": mean(
                    destroy_repair_shadow_probe_count
                ),
                "externalFacadeEpisodeDestroyRepairShadowProbeCount_std": pstdev(
                    destroy_repair_shadow_probe_count
                ),
                "externalFacadeEpisodeDestroyRepairShadowSolvedClusters_mean": mean(
                    destroy_repair_shadow_episode_solved_clusters
                ),
                "externalFacadeEpisodeDestroyRepairShadowSolvedClusters_std": pstdev(
                    destroy_repair_shadow_episode_solved_clusters
                ),
                "externalFacadeEpisodeDestroyRepairShadowImprovedClusters_mean": mean(
                    destroy_repair_shadow_episode_improved_clusters
                ),
                "externalFacadeEpisodeDestroyRepairShadowImprovedClusters_std": pstdev(
                    destroy_repair_shadow_episode_improved_clusters
                ),
                "externalFacadeEpisodeDestroyRepairShadowClusterAgents_mean": mean(
                    destroy_repair_shadow_episode_cluster_agents
                ),
                "externalFacadeEpisodeDestroyRepairShadowClusterAgents_std": pstdev(
                    destroy_repair_shadow_episode_cluster_agents
                ),
                "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize_mean": mean(
                    destroy_repair_shadow_episode_max_cluster_size
                ),
                "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize_std": pstdev(
                    destroy_repair_shadow_episode_max_cluster_size
                ),
                "externalFacadeEpisodeDestroyRepairShadowBaselineActionful_mean": mean(
                    destroy_repair_shadow_episode_baseline_actionful
                ),
                "externalFacadeEpisodeDestroyRepairShadowBaselineActionful_std": pstdev(
                    destroy_repair_shadow_episode_baseline_actionful
                ),
                "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward_mean": mean(
                    destroy_repair_shadow_episode_baseline_accepted_forward
                ),
                "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward_std": pstdev(
                    destroy_repair_shadow_episode_baseline_accepted_forward
                ),
                "externalFacadeEpisodeDestroyRepairShadowRepairActionful_mean": mean(
                    destroy_repair_shadow_episode_repair_actionful
                ),
                "externalFacadeEpisodeDestroyRepairShadowRepairActionful_std": pstdev(
                    destroy_repair_shadow_episode_repair_actionful
                ),
                "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward_mean": mean(
                    destroy_repair_shadow_episode_repair_accepted_forward
                ),
                "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward_std": pstdev(
                    destroy_repair_shadow_episode_repair_accepted_forward
                ),
                "externalFacadeEpisodeBlockedForwardShadowProbeCount_mean": mean(
                    blocked_forward_shadow_probe_count
                ),
                "externalFacadeEpisodeBlockedForwardShadowProbeCount_std": pstdev(
                    blocked_forward_shadow_probe_count
                ),
                "externalFacadeEpisodeBlockedForwardShadowSolvedClusters_mean": mean(
                    blocked_forward_shadow_episode_solved_clusters
                ),
                "externalFacadeEpisodeBlockedForwardShadowSolvedClusters_std": pstdev(
                    blocked_forward_shadow_episode_solved_clusters
                ),
                "externalFacadeEpisodeBlockedForwardShadowImprovedClusters_mean": mean(
                    blocked_forward_shadow_episode_improved_clusters
                ),
                "externalFacadeEpisodeBlockedForwardShadowImprovedClusters_std": pstdev(
                    blocked_forward_shadow_episode_improved_clusters
                ),
                "externalFacadeEpisodeBlockedForwardShadowClusterAgents_mean": mean(
                    blocked_forward_shadow_episode_cluster_agents
                ),
                "externalFacadeEpisodeBlockedForwardShadowClusterAgents_std": pstdev(
                    blocked_forward_shadow_episode_cluster_agents
                ),
                "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize_mean": mean(
                    blocked_forward_shadow_episode_max_cluster_size
                ),
                "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize_std": pstdev(
                    blocked_forward_shadow_episode_max_cluster_size
                ),
                "externalFacadeEpisodeBlockedForwardShadowBaselineActionful_mean": mean(
                    blocked_forward_shadow_episode_baseline_actionful
                ),
                "externalFacadeEpisodeBlockedForwardShadowBaselineActionful_std": pstdev(
                    blocked_forward_shadow_episode_baseline_actionful
                ),
                "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward_mean": mean(
                    blocked_forward_shadow_episode_baseline_accepted_forward
                ),
                "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward_std": pstdev(
                    blocked_forward_shadow_episode_baseline_accepted_forward
                ),
                "externalFacadeEpisodeBlockedForwardShadowRepairActionful_mean": mean(
                    blocked_forward_shadow_episode_repair_actionful
                ),
                "externalFacadeEpisodeBlockedForwardShadowRepairActionful_std": pstdev(
                    blocked_forward_shadow_episode_repair_actionful
                ),
                "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward_mean": mean(
                    blocked_forward_shadow_episode_repair_accepted_forward
                ),
                "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward_std": pstdev(
                    blocked_forward_shadow_episode_repair_accepted_forward
                ),
                "externalFacadeEpisodeWindowedSubsetProfileCount_mean": mean(
                    windowed_subset_episode_count
                ),
                "externalFacadeEpisodeWindowedSubsetProfileCount_std": pstdev(
                    windowed_subset_episode_count
                ),
                "externalFacadeEpisodeWindowedSubsetProfileFocusAgents_mean": mean(
                    windowed_subset_episode_focus_agents
                ),
                "externalFacadeEpisodeWindowedSubsetProfileFocusAgents_std": pstdev(
                    windowed_subset_episode_focus_agents
                ),
                "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents_mean": mean(
                    windowed_subset_episode_unresolved_forward_agents
                ),
                "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents_std": pstdev(
                    windowed_subset_episode_unresolved_forward_agents
                ),
                "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents_mean": mean(
                    windowed_subset_episode_contested_forward_agents
                ),
                "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents_std": pstdev(
                    windowed_subset_episode_contested_forward_agents
                ),
                "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents_mean": mean(
                    windowed_subset_episode_terminal_wait_agents
                ),
                "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents_std": pstdev(
                    windowed_subset_episode_terminal_wait_agents
                ),
                "externalFacadeEpisodeWindowedSubsetProfileClusterCount_mean": mean(
                    windowed_subset_episode_cluster_count
                ),
                "externalFacadeEpisodeWindowedSubsetProfileClusterCount_std": pstdev(
                    windowed_subset_episode_cluster_count
                ),
                "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize_mean": mean(
                    windowed_subset_episode_max_cluster_size
                ),
                "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize_std": pstdev(
                    windowed_subset_episode_max_cluster_size
                ),
                "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters_mean": mean(
                    windowed_subset_episode_repaired_clusters
                ),
                "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters_std": pstdev(
                    windowed_subset_episode_repaired_clusters
                ),
                "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters_mean": mean(
                    windowed_subset_episode_improved_clusters
                ),
                "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters_std": pstdev(
                    windowed_subset_episode_improved_clusters
                ),
                "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents_mean": mean(
                    windowed_subset_episode_repaired_agents
                ),
                "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents_std": pstdev(
                    windowed_subset_episode_repaired_agents
                ),
                "externalFacadeEpisodeLowActionfulFallbackCount_mean": mean(
                    low_actionful_count
                ),
                "externalFacadeEpisodeLowActionfulFallbackCount_std": pstdev(
                    low_actionful_count
                ),
                "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs_mean": mean(
                    low_actionful_planner_mean
                ),
                "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs_std": pstdev(
                    low_actionful_planner_mean
                ),
                "externalFacadeEpisodeLowActionfulFallbackHorizonMean_mean": mean(
                    low_actionful_horizon_mean
                ),
                "externalFacadeEpisodeLowActionfulFallbackHorizonMean_std": pstdev(
                    low_actionful_horizon_mean
                ),
                "externalFacadeEpisodeSparseLowActionfulFallbackCount_mean": mean(
                    sparse_low_actionful_count
                ),
                "externalFacadeEpisodeSparseLowActionfulFallbackCount_std": pstdev(
                    sparse_low_actionful_count
                ),
                "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs_mean": mean(
                    sparse_low_actionful_planner_mean
                ),
                "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs_std": pstdev(
                    sparse_low_actionful_planner_mean
                ),
                "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean_mean": mean(
                    sparse_low_actionful_horizon_mean
                ),
                "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean_std": pstdev(
                    sparse_low_actionful_horizon_mean
                ),
                "externalFacadeLastProfile_mode": last_profile_mode,
                "externalFacadeLastReason_mode": last_reason_mode,
                "externalFacadeEpisodeFallbackReasonMode_mode": episode_fallback_reason_mode,
                "numEntryTimeouts_mean": mean(entry_timeouts),
                "numEntryTimeouts_std": pstdev(entry_timeouts),
            }
        )

    aggregate_fieldnames = [
        "environment",
        "case_id",
        "repeat_count",
        "ok_runs",
        "failed_runs",
        "timed_out_runs",
        "status_set",
        "numTaskFinished_mean",
        "numTaskFinished_std",
        "numTaskFinished_min",
        "numTaskFinished_max",
        "wall_sec_mean",
        "wall_sec_std",
        "wall_sec_min",
        "wall_sec_max",
        "plannerTimeTotalSec_mean",
        "plannerTimeTotalSec_std",
        "guidedRelaxFusedKernelLaunches_mean",
        "guidedRelaxFusedKernelLaunches_std",
        "guidedRelaxFallbackKernelLaunches_mean",
        "guidedRelaxFallbackKernelLaunches_std",
        "guidedRelaxFusedTargetBatchMean_mean",
        "guidedRelaxFusedTargetBatchMean_std",
        "externalFacadeSuccesses_mean",
        "externalFacadeSuccesses_std",
        "externalFacadeFallbacks_mean",
        "externalFacadeFallbacks_std",
        "externalFacadeActionfulRatio_mean",
        "externalFacadeActionfulRatio_std",
        "externalFacadeBlockedForwardRatio_mean",
        "externalFacadeBlockedForwardRatio_std",
        "externalFacadeSparseStep0ShadowProbes_mean",
        "externalFacadeSparseStep0ShadowProbes_std",
        "externalFacadeSparseStep0ShadowSolvedClusters_mean",
        "externalFacadeSparseStep0ShadowSolvedClusters_std",
        "externalFacadeSparseStep0ShadowImprovedClusters_mean",
        "externalFacadeSparseStep0ShadowImprovedClusters_std",
        "externalFacadeSparseStep0ShadowClusterAgents_mean",
        "externalFacadeSparseStep0ShadowClusterAgents_std",
        "externalFacadeSparseStep0ShadowMaxClusterSize_mean",
        "externalFacadeSparseStep0ShadowMaxClusterSize_std",
        "externalFacadeSparseStep0ShadowBaselineActionful_mean",
        "externalFacadeSparseStep0ShadowBaselineActionful_std",
        "externalFacadeSparseStep0ShadowBaselineAcceptedForward_mean",
        "externalFacadeSparseStep0ShadowBaselineAcceptedForward_std",
        "externalFacadeSparseStep0ShadowStep2Actionful_mean",
        "externalFacadeSparseStep0ShadowStep2Actionful_std",
        "externalFacadeSparseStep0ShadowStep2AcceptedForward_mean",
        "externalFacadeSparseStep0ShadowStep2AcceptedForward_std",
        "externalFacadeDestroyRepairShadowProbes_mean",
        "externalFacadeDestroyRepairShadowProbes_std",
        "externalFacadeDestroyRepairShadowSolvedClusters_mean",
        "externalFacadeDestroyRepairShadowSolvedClusters_std",
        "externalFacadeDestroyRepairShadowImprovedClusters_mean",
        "externalFacadeDestroyRepairShadowImprovedClusters_std",
        "externalFacadeDestroyRepairShadowClusterAgents_mean",
        "externalFacadeDestroyRepairShadowClusterAgents_std",
        "externalFacadeDestroyRepairShadowMaxClusterSize_mean",
        "externalFacadeDestroyRepairShadowMaxClusterSize_std",
        "externalFacadeDestroyRepairShadowBaselineActionful_mean",
        "externalFacadeDestroyRepairShadowBaselineActionful_std",
        "externalFacadeDestroyRepairShadowBaselineAcceptedForward_mean",
        "externalFacadeDestroyRepairShadowBaselineAcceptedForward_std",
        "externalFacadeDestroyRepairShadowRepairActionful_mean",
        "externalFacadeDestroyRepairShadowRepairActionful_std",
        "externalFacadeDestroyRepairShadowRepairAcceptedForward_mean",
        "externalFacadeDestroyRepairShadowRepairAcceptedForward_std",
        "externalFacadeBlockedForwardShadowProbes_mean",
        "externalFacadeBlockedForwardShadowProbes_std",
        "externalFacadeBlockedForwardShadowSolvedClusters_mean",
        "externalFacadeBlockedForwardShadowSolvedClusters_std",
        "externalFacadeBlockedForwardShadowImprovedClusters_mean",
        "externalFacadeBlockedForwardShadowImprovedClusters_std",
        "externalFacadeBlockedForwardShadowClusterAgents_mean",
        "externalFacadeBlockedForwardShadowClusterAgents_std",
        "externalFacadeBlockedForwardShadowMaxClusterSize_mean",
        "externalFacadeBlockedForwardShadowMaxClusterSize_std",
        "externalFacadeBlockedForwardShadowBaselineActionful_mean",
        "externalFacadeBlockedForwardShadowBaselineActionful_std",
        "externalFacadeBlockedForwardShadowBaselineAcceptedForward_mean",
        "externalFacadeBlockedForwardShadowBaselineAcceptedForward_std",
        "externalFacadeBlockedForwardShadowRepairActionful_mean",
        "externalFacadeBlockedForwardShadowRepairActionful_std",
        "externalFacadeBlockedForwardShadowRepairAcceptedForward_mean",
        "externalFacadeBlockedForwardShadowRepairAcceptedForward_std",
        "externalFacadeWindowedSubsetProfileEpisodes_mean",
        "externalFacadeWindowedSubsetProfileEpisodes_std",
        "externalFacadeWindowedSubsetProfileFocusAgents_mean",
        "externalFacadeWindowedSubsetProfileFocusAgents_std",
        "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents_mean",
        "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents_std",
        "externalFacadeWindowedSubsetProfileContestedForwardAgents_mean",
        "externalFacadeWindowedSubsetProfileContestedForwardAgents_std",
        "externalFacadeWindowedSubsetProfileTerminalWaitAgents_mean",
        "externalFacadeWindowedSubsetProfileTerminalWaitAgents_std",
        "externalFacadeWindowedSubsetProfileClusterCount_mean",
        "externalFacadeWindowedSubsetProfileClusterCount_std",
        "externalFacadeWindowedSubsetProfileMaxClusterSize_mean",
        "externalFacadeWindowedSubsetProfileMaxClusterSize_std",
        "externalFacadeWindowedSubsetProfileRepairedClusters_mean",
        "externalFacadeWindowedSubsetProfileRepairedClusters_std",
        "externalFacadeWindowedSubsetProfileImprovedClusters_mean",
        "externalFacadeWindowedSubsetProfileImprovedClusters_std",
        "externalFacadeWindowedSubsetProfileRepairedAgents_mean",
        "externalFacadeWindowedSubsetProfileRepairedAgents_std",
        "externalFacadeEpisodeCount_mean",
        "externalFacadeEpisodeCount_std",
        "externalFacadeEpisodeSuccessCount_mean",
        "externalFacadeEpisodeSuccessCount_std",
        "externalFacadeEpisodeFallbackCount_mean",
        "externalFacadeEpisodeFallbackCount_std",
        "externalFacadeEpisodeSuccessPlannerMeanMs_mean",
        "externalFacadeEpisodeSuccessPlannerMeanMs_std",
        "externalFacadeEpisodeSuccessPlannerP90Ms_mean",
        "externalFacadeEpisodeSuccessPlannerP90Ms_std",
        "externalFacadeEpisodeSuccessPlannerMaxMs_mean",
        "externalFacadeEpisodeSuccessPlannerMaxMs_std",
        "externalFacadeEpisodeFallbackPlannerMeanMs_mean",
        "externalFacadeEpisodeFallbackPlannerMeanMs_std",
        "externalFacadeEpisodeFallbackPlannerP90Ms_mean",
        "externalFacadeEpisodeFallbackPlannerP90Ms_std",
        "externalFacadeEpisodeFallbackPlannerMaxMs_mean",
        "externalFacadeEpisodeFallbackPlannerMaxMs_std",
        "externalFacadeEpisodeGoalCloseFallbackCount_mean",
        "externalFacadeEpisodeGoalCloseFallbackCount_std",
        "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs_mean",
        "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs_std",
        "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms_mean",
        "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms_std",
        "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs_mean",
        "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs_std",
        "externalFacadeEpisodeGoalCloseFallbackHorizonMean_mean",
        "externalFacadeEpisodeGoalCloseFallbackHorizonMean_std",
        "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare_mean",
        "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare_std",
        "externalFacadeEpisodeConflictFallbackCount_mean",
        "externalFacadeEpisodeConflictFallbackCount_std",
        "externalFacadeEpisodeConflictFallbackPlannerMeanMs_mean",
        "externalFacadeEpisodeConflictFallbackPlannerMeanMs_std",
        "externalFacadeEpisodeConflictFallbackPlannerP90Ms_mean",
        "externalFacadeEpisodeConflictFallbackPlannerP90Ms_std",
        "externalFacadeEpisodeConflictFallbackPlannerMaxMs_mean",
        "externalFacadeEpisodeConflictFallbackPlannerMaxMs_std",
        "externalFacadeEpisodeConflictFallbackHorizonMean_mean",
        "externalFacadeEpisodeConflictFallbackHorizonMean_std",
        "externalFacadeEpisodeConflictFallbackShortHorizonShare_mean",
        "externalFacadeEpisodeConflictFallbackShortHorizonShare_std",
        "externalFacadeEpisodeOtherFallbackCount_mean",
        "externalFacadeEpisodeOtherFallbackCount_std",
        "externalFacadeEpisodeOtherFallbackPlannerMeanMs_mean",
        "externalFacadeEpisodeOtherFallbackPlannerMeanMs_std",
        "externalFacadeEpisodeOtherFallbackHorizonMean_mean",
        "externalFacadeEpisodeOtherFallbackHorizonMean_std",
        "externalFacadeEpisodeOtherExactReasonMode_mode",
        "externalFacadeEpisodeRawBlockedFallbackCount_mean",
        "externalFacadeEpisodeRawBlockedFallbackCount_std",
        "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs_mean",
        "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs_std",
        "externalFacadeEpisodeRawBlockedFallbackHorizonMean_mean",
        "externalFacadeEpisodeRawBlockedFallbackHorizonMean_std",
        "externalFacadeEpisodeBlockedFallbackCount_mean",
        "externalFacadeEpisodeBlockedFallbackCount_std",
        "externalFacadeEpisodeBlockedFallbackPlannerMeanMs_mean",
        "externalFacadeEpisodeBlockedFallbackPlannerMeanMs_std",
        "externalFacadeEpisodeBlockedFallbackHorizonMean_mean",
        "externalFacadeEpisodeBlockedFallbackHorizonMean_std",
        "externalFacadeEpisodeSparseStep0FallbackCount_mean",
        "externalFacadeEpisodeSparseStep0FallbackCount_std",
        "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs_mean",
        "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs_std",
        "externalFacadeEpisodeSparseStep0FallbackHorizonMean_mean",
        "externalFacadeEpisodeSparseStep0FallbackHorizonMean_std",
        "externalFacadeEpisodeSparseStep0ShadowProbeCount_mean",
        "externalFacadeEpisodeSparseStep0ShadowProbeCount_std",
        "externalFacadeEpisodeSparseStep0ShadowSolvedClusters_mean",
        "externalFacadeEpisodeSparseStep0ShadowSolvedClusters_std",
        "externalFacadeEpisodeSparseStep0ShadowImprovedClusters_mean",
        "externalFacadeEpisodeSparseStep0ShadowImprovedClusters_std",
        "externalFacadeEpisodeSparseStep0ShadowClusterAgents_mean",
        "externalFacadeEpisodeSparseStep0ShadowClusterAgents_std",
        "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize_mean",
        "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize_std",
        "externalFacadeEpisodeSparseStep0ShadowBaselineActionful_mean",
        "externalFacadeEpisodeSparseStep0ShadowBaselineActionful_std",
        "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward_mean",
        "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward_std",
        "externalFacadeEpisodeSparseStep0ShadowStep2Actionful_mean",
        "externalFacadeEpisodeSparseStep0ShadowStep2Actionful_std",
        "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward_mean",
        "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward_std",
        "externalFacadeEpisodeDestroyRepairShadowProbeCount_mean",
        "externalFacadeEpisodeDestroyRepairShadowProbeCount_std",
        "externalFacadeEpisodeDestroyRepairShadowSolvedClusters_mean",
        "externalFacadeEpisodeDestroyRepairShadowSolvedClusters_std",
        "externalFacadeEpisodeDestroyRepairShadowImprovedClusters_mean",
        "externalFacadeEpisodeDestroyRepairShadowImprovedClusters_std",
        "externalFacadeEpisodeDestroyRepairShadowClusterAgents_mean",
        "externalFacadeEpisodeDestroyRepairShadowClusterAgents_std",
        "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize_mean",
        "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize_std",
        "externalFacadeEpisodeDestroyRepairShadowBaselineActionful_mean",
        "externalFacadeEpisodeDestroyRepairShadowBaselineActionful_std",
        "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward_mean",
        "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward_std",
        "externalFacadeEpisodeDestroyRepairShadowRepairActionful_mean",
        "externalFacadeEpisodeDestroyRepairShadowRepairActionful_std",
        "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward_mean",
        "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward_std",
        "externalFacadeEpisodeBlockedForwardShadowProbeCount_mean",
        "externalFacadeEpisodeBlockedForwardShadowProbeCount_std",
        "externalFacadeEpisodeBlockedForwardShadowSolvedClusters_mean",
        "externalFacadeEpisodeBlockedForwardShadowSolvedClusters_std",
        "externalFacadeEpisodeBlockedForwardShadowImprovedClusters_mean",
        "externalFacadeEpisodeBlockedForwardShadowImprovedClusters_std",
        "externalFacadeEpisodeBlockedForwardShadowClusterAgents_mean",
        "externalFacadeEpisodeBlockedForwardShadowClusterAgents_std",
        "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize_mean",
        "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize_std",
        "externalFacadeEpisodeBlockedForwardShadowBaselineActionful_mean",
        "externalFacadeEpisodeBlockedForwardShadowBaselineActionful_std",
        "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward_mean",
        "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward_std",
        "externalFacadeEpisodeBlockedForwardShadowRepairActionful_mean",
        "externalFacadeEpisodeBlockedForwardShadowRepairActionful_std",
        "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward_mean",
        "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward_std",
        "externalFacadeEpisodeWindowedSubsetProfileCount_mean",
        "externalFacadeEpisodeWindowedSubsetProfileCount_std",
        "externalFacadeEpisodeWindowedSubsetProfileFocusAgents_mean",
        "externalFacadeEpisodeWindowedSubsetProfileFocusAgents_std",
        "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents_mean",
        "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents_std",
        "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents_mean",
        "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents_std",
        "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents_mean",
        "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents_std",
        "externalFacadeEpisodeWindowedSubsetProfileClusterCount_mean",
        "externalFacadeEpisodeWindowedSubsetProfileClusterCount_std",
        "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize_mean",
        "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize_std",
        "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters_mean",
        "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters_std",
        "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters_mean",
        "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters_std",
        "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents_mean",
        "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents_std",
        "externalFacadeEpisodeLowActionfulFallbackCount_mean",
        "externalFacadeEpisodeLowActionfulFallbackCount_std",
        "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs_mean",
        "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs_std",
        "externalFacadeEpisodeLowActionfulFallbackHorizonMean_mean",
        "externalFacadeEpisodeLowActionfulFallbackHorizonMean_std",
        "externalFacadeEpisodeSparseLowActionfulFallbackCount_mean",
        "externalFacadeEpisodeSparseLowActionfulFallbackCount_std",
        "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs_mean",
        "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs_std",
        "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean_mean",
        "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean_std",
        "externalFacadeLastProfile_mode",
        "externalFacadeLastReason_mode",
        "externalFacadeEpisodeFallbackReasonMode_mode",
        "numEntryTimeouts_mean",
        "numEntryTimeouts_std",
    ]
    with aggregate_csv.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=aggregate_fieldnames)
        writer.writeheader()
        writer.writerows(aggregate_rows)

    md_lines = [
        "# Repeated Benchmark Aggregate",
        "",
        f"- Cases file: `{cases_file}`",
        f"- Output root: `{output_root}`",
        f"- Per-run CSV: `{per_run_csv}`",
        f"- Aggregate CSV: `{aggregate_csv}`",
        "",
        "| Env | Case | Repeats | OK | Failed | Timed Out | numTaskFinished mean±std | Range | Wall mean±std (s) | Planner Total mean±std (s) | Fused Launches mean±std | Fallback Launches mean±std | Batch Mean mean±std | Facade S mean±std | Facade F mean±std | Facade Actionful mean±std | Facade Blocked mean±std | Facade Ep S/F mean±std | Facade Ep Planner Mean S/F (ms) | Facade Ep Planner P90 S/F (ms) | Facade Ep Planner Max S/F (ms) | GoalClose Fallbacks | Conflict Fallbacks | Other Fallbacks | Other Breakdown | Facade Profile | Facade Reason | Facade Ep Fallback Reason | Entry Timeouts mean±std |",
        "|---|---|---:|---:|---:|---:|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for row in aggregate_rows:
        md_lines.append(
            "| {environment} | {case_id} | {repeat_count} | {ok_runs} | {failed_runs} | {timed_out_runs} | {ntf_mean} +- {ntf_std} | {ntf_min}..{ntf_max} | {wall_mean} +- {wall_std} | {planner_mean} +- {planner_std} | {fused_mean} +- {fused_std} | {fallback_mean} +- {fallback_std} | {batch_mean} +- {batch_std} | {facade_s_mean} +- {facade_s_std} | {facade_f_mean} +- {facade_f_std} | {facade_a_mean} +- {facade_a_std} | {facade_b_mean} +- {facade_b_std} | {facade_ep_s_mean} +- {facade_ep_s_std} / {facade_ep_f_mean} +- {facade_ep_f_std} | {facade_ep_s_planner_mean} +- {facade_ep_s_planner_std} / {facade_ep_f_planner_mean} +- {facade_ep_f_planner_std} | {facade_ep_s_p90_mean} +- {facade_ep_s_p90_std} / {facade_ep_f_p90_mean} +- {facade_ep_f_p90_std} | {facade_ep_s_max_mean} +- {facade_ep_s_max_std} / {facade_ep_f_max_mean} +- {facade_ep_f_max_std} | {goal_close_bucket} | {conflict_bucket} | {other_bucket} | {other_breakdown} | {facade_profile} | {facade_reason} | {facade_ep_reason} | {timeout_mean} +- {timeout_std} |".format(
                environment=row["environment"],
                case_id=row["case_id"],
                repeat_count=row["repeat_count"],
                ok_runs=row["ok_runs"],
                failed_runs=row["failed_runs"],
                timed_out_runs=row["timed_out_runs"],
                ntf_mean=fmt_number(row["numTaskFinished_mean"]),
                ntf_std=fmt_number(row["numTaskFinished_std"]),
                ntf_min=fmt_number(row["numTaskFinished_min"]),
                ntf_max=fmt_number(row["numTaskFinished_max"]),
                wall_mean=fmt_number(row["wall_sec_mean"]),
                wall_std=fmt_number(row["wall_sec_std"]),
                planner_mean=fmt_number(row["plannerTimeTotalSec_mean"]),
                planner_std=fmt_number(row["plannerTimeTotalSec_std"]),
                fused_mean=fmt_number(row["guidedRelaxFusedKernelLaunches_mean"]),
                fused_std=fmt_number(row["guidedRelaxFusedKernelLaunches_std"]),
                fallback_mean=fmt_number(
                    row["guidedRelaxFallbackKernelLaunches_mean"]
                ),
                fallback_std=fmt_number(
                    row["guidedRelaxFallbackKernelLaunches_std"]
                ),
                batch_mean=fmt_number(
                    row["guidedRelaxFusedTargetBatchMean_mean"]
                ),
                batch_std=fmt_number(
                    row["guidedRelaxFusedTargetBatchMean_std"]
                ),
                facade_s_mean=fmt_number(row["externalFacadeSuccesses_mean"]),
                facade_s_std=fmt_number(row["externalFacadeSuccesses_std"]),
                facade_f_mean=fmt_number(row["externalFacadeFallbacks_mean"]),
                facade_f_std=fmt_number(row["externalFacadeFallbacks_std"]),
                facade_a_mean=fmt_number(row["externalFacadeActionfulRatio_mean"]),
                facade_a_std=fmt_number(row["externalFacadeActionfulRatio_std"]),
                facade_b_mean=fmt_number(row["externalFacadeBlockedForwardRatio_mean"]),
                facade_b_std=fmt_number(row["externalFacadeBlockedForwardRatio_std"]),
                facade_ep_s_mean=fmt_number(
                    row["externalFacadeEpisodeSuccessCount_mean"]
                ),
                facade_ep_s_std=fmt_number(
                    row["externalFacadeEpisodeSuccessCount_std"]
                ),
                facade_ep_f_mean=fmt_number(
                    row["externalFacadeEpisodeFallbackCount_mean"]
                ),
                facade_ep_f_std=fmt_number(
                    row["externalFacadeEpisodeFallbackCount_std"]
                ),
                facade_ep_s_planner_mean=fmt_number(
                    row["externalFacadeEpisodeSuccessPlannerMeanMs_mean"]
                ),
                facade_ep_s_planner_std=fmt_number(
                    row["externalFacadeEpisodeSuccessPlannerMeanMs_std"]
                ),
                facade_ep_f_planner_mean=fmt_number(
                    row["externalFacadeEpisodeFallbackPlannerMeanMs_mean"]
                ),
                facade_ep_f_planner_std=fmt_number(
                    row["externalFacadeEpisodeFallbackPlannerMeanMs_std"]
                ),
                facade_ep_s_p90_mean=fmt_number(
                    row["externalFacadeEpisodeSuccessPlannerP90Ms_mean"]
                ),
                facade_ep_s_p90_std=fmt_number(
                    row["externalFacadeEpisodeSuccessPlannerP90Ms_std"]
                ),
                facade_ep_f_p90_mean=fmt_number(
                    row["externalFacadeEpisodeFallbackPlannerP90Ms_mean"]
                ),
                facade_ep_f_p90_std=fmt_number(
                    row["externalFacadeEpisodeFallbackPlannerP90Ms_std"]
                ),
                facade_ep_s_max_mean=fmt_number(
                    row["externalFacadeEpisodeSuccessPlannerMaxMs_mean"]
                ),
                facade_ep_s_max_std=fmt_number(
                    row["externalFacadeEpisodeSuccessPlannerMaxMs_std"]
                ),
                facade_ep_f_max_mean=fmt_number(
                    row["externalFacadeEpisodeFallbackPlannerMaxMs_mean"]
                ),
                facade_ep_f_max_std=fmt_number(
                    row["externalFacadeEpisodeFallbackPlannerMaxMs_std"]
                ),
                goal_close_bucket="{count} +- {count_std}@{planner}/h{horizon}/short{short}".format(
                    count=fmt_number(
                        row["externalFacadeEpisodeGoalCloseFallbackCount_mean"]
                    ),
                    count_std=fmt_number(
                        row["externalFacadeEpisodeGoalCloseFallbackCount_std"]
                    ),
                    planner=fmt_number(
                        row["externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs_mean"]
                    ),
                    horizon=fmt_number(
                        row["externalFacadeEpisodeGoalCloseFallbackHorizonMean_mean"]
                    ),
                    short=fmt_number(
                        row["externalFacadeEpisodeGoalCloseFallbackShortHorizonShare_mean"]
                    ),
                ),
                conflict_bucket="{count} +- {count_std}@{planner}/h{horizon}/short{short}".format(
                    count=fmt_number(
                        row["externalFacadeEpisodeConflictFallbackCount_mean"]
                    ),
                    count_std=fmt_number(
                        row["externalFacadeEpisodeConflictFallbackCount_std"]
                    ),
                    planner=fmt_number(
                        row["externalFacadeEpisodeConflictFallbackPlannerMeanMs_mean"]
                    ),
                    horizon=fmt_number(
                        row["externalFacadeEpisodeConflictFallbackHorizonMean_mean"]
                    ),
                    short=fmt_number(
                        row["externalFacadeEpisodeConflictFallbackShortHorizonShare_mean"]
                    ),
                ),
                other_bucket="{count} +- {count_std}@{planner}/h{horizon}".format(
                    count=fmt_number(
                        row["externalFacadeEpisodeOtherFallbackCount_mean"]
                    ),
                    count_std=fmt_number(
                        row["externalFacadeEpisodeOtherFallbackCount_std"]
                    ),
                    planner=fmt_number(
                        row["externalFacadeEpisodeOtherFallbackPlannerMeanMs_mean"]
                    ),
                    horizon=fmt_number(
                        row["externalFacadeEpisodeOtherFallbackHorizonMean_mean"]
                    ),
                ),
                other_breakdown="mode={mode};raw={raw}/h{raw_h};blk={blk}/h{blk_h};s0={s0}/h{s0_h};la={la}/h{la_h};sla={sla}/h{sla_h}".format(
                    mode=row["externalFacadeEpisodeOtherExactReasonMode_mode"] or "n/a",
                    raw=fmt_number(
                        row["externalFacadeEpisodeRawBlockedFallbackCount_mean"]
                    ),
                    raw_h=fmt_number(
                        row["externalFacadeEpisodeRawBlockedFallbackHorizonMean_mean"]
                    ),
                    blk=fmt_number(
                        row["externalFacadeEpisodeBlockedFallbackCount_mean"]
                    ),
                    blk_h=fmt_number(
                        row["externalFacadeEpisodeBlockedFallbackHorizonMean_mean"]
                    ),
                    s0=fmt_number(
                        row["externalFacadeEpisodeSparseStep0FallbackCount_mean"]
                    ),
                    s0_h=fmt_number(
                        row["externalFacadeEpisodeSparseStep0FallbackHorizonMean_mean"]
                    ),
                    la=fmt_number(
                        row["externalFacadeEpisodeLowActionfulFallbackCount_mean"]
                    ),
                    la_h=fmt_number(
                        row["externalFacadeEpisodeLowActionfulFallbackHorizonMean_mean"]
                    ),
                    sla=fmt_number(
                        row["externalFacadeEpisodeSparseLowActionfulFallbackCount_mean"]
                    ),
                    sla_h=fmt_number(
                        row["externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean_mean"]
                    ),
                ),
                facade_profile=row["externalFacadeLastProfile_mode"] or "n/a",
                facade_reason=row["externalFacadeLastReason_mode"] or "n/a",
                facade_ep_reason=row["externalFacadeEpisodeFallbackReasonMode_mode"] or "n/a",
                timeout_mean=fmt_number(row["numEntryTimeouts_mean"]),
                timeout_std=fmt_number(row["numEntryTimeouts_std"]),
            )
        )

    aggregate_md.write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    print(aggregate_md)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
