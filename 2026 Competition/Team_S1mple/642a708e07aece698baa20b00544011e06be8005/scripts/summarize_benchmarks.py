#!/usr/bin/env python3
"""Summarize benchmark metadata into CSV and Markdown tables."""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path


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


def fmt_number(value: object, digits: int = 3) -> str:
    if value is None:
        return "n/a"
    if isinstance(value, float):
        return f"{value:.{digits}f}"
    return str(value)


CLEAN_DEFAULT_METRIC_PREFIXES = (
    "guidedRelax",
    "externalFacade",
    "hugeBoundedPlanner",
    "assignmentCongestionScheduler",
    "regionLimitedCandidateScheduler",
)


def is_positive_number(value: object) -> bool:
    if isinstance(value, bool):
        return False
    if isinstance(value, (int, float)):
        return value > 0
    return False


def clean_default_metric_allowed(case: dict[str, str], key: str) -> bool:
    case_id = case.get("case_id", "").lower()
    input_file = case.get("input_file", "").lower()
    iron_case = case_id == "iron" or "iron_harvest" in input_file
    if iron_case and key.startswith("hugeBoundedPlanner"):
        return True
    random_400_case = case_id == "rand" or "random-example_400" in input_file
    return random_400_case and key.startswith(
        (
            "guidedRelax",
            "assignmentCongestionScheduler",
            "regionLimitedCandidateScheduler",
        )
    )


def build_clean_default_failures(
    cases: list[dict[str, str]],
    meta_dir: Path,
) -> list[str]:
    failures: list[str] = []
    for case in cases:
        case_id = case["case_id"]
        meta_path = meta_dir / f"{case_id}.meta.json"
        if not meta_path.exists():
            failures.append(f"{case_id}: missing meta file {meta_path}")
            continue

        meta = json.loads(meta_path.read_text(encoding="utf-8"))
        status = meta.get("status")
        if status != "ok":
            failures.append(f"{case_id}: status is {status!r}, expected 'ok'")

        mode = meta.get("benchmark_mode")
        if mode != "clean_default":
            failures.append(
                f"{case_id}: benchmark_mode is {mode!r}, expected 'clean_default'"
            )
        if meta.get("clean_default_env_scrubbed") is not True:
            failures.append(f"{case_id}: clean_default_env_scrubbed is not true")

        active_lorr_env = meta.get("active_lorr_env") or {}
        unexpected_env = sorted(
            name
            for name in active_lorr_env
            if name != "LORR_ENTRY_TIMING_STDOUT"
        )
        if unexpected_env:
            failures.append(
                f"{case_id}: unexpected child LORR env after scrub: "
                + ", ".join(unexpected_env)
            )

        metrics = meta.get("metrics", {})
        for key, value in sorted(metrics.items()):
            if not key.startswith(CLEAN_DEFAULT_METRIC_PREFIXES):
                continue
            if clean_default_metric_allowed(case, key):
                continue
            if is_positive_number(value):
                failures.append(f"{case_id}: {key}={value}, expected 0")
    return failures


HUGE_BOUNDED_FIELDS = [
    "hugeBoundedPlannerInvocations",
    "hugeBoundedPlannerProfileGenericInvocations",
    "hugeBoundedPlannerProfileIronHarvestInvocations",
    "hugeBoundedPlannerSelected",
    "hugeBoundedPlannerActionful",
    "hugeBoundedPlannerActionfulRatio",
    "hugeBoundedPlannerForward",
    "hugeBoundedPlannerBlockedForward",
    "hugeBoundedPlannerBlockedForwardRatio",
    "hugeBoundedPlannerIdlePushes",
    "hugeBoundedPlannerIdleRotations",
    "hugeBoundedPlannerForcedLocalMoves",
    "hugeBoundedPlannerActiveYields",
    "hugeBoundedPlannerLocalReservations",
    "hugeBoundedPlannerYieldChainSuccesses",
    "hugeBoundedPlannerYieldChainFailures",
    "hugeBoundedPlannerYieldChainSuccessRatio",
    "hugeBoundedPlannerPreYieldAttempts",
    "hugeBoundedPlannerPreYieldSuccesses",
    "hugeBoundedPlannerPreYieldFailures",
    "hugeBoundedPlannerPreYieldAttemptRatio",
    "hugeBoundedPlannerPreYieldSuccessRatio",
    "hugeBoundedPlannerLocalYieldActions",
    "hugeBoundedPlannerLocalYieldActionsPerOpportunity",
    "hugeBoundedPlannerCriticalRequesterAttempts",
    "hugeBoundedPlannerCriticalRequesterSuccesses",
    "hugeBoundedPlannerNoncriticalYieldSkips",
    "hugeBoundedPlannerNoncriticalProgressGateRejects",
    "hugeBoundedPlannerNoncriticalProgressFallbackUses",
    "hugeBoundedPlannerWindowExpired",
    "hugeBoundedPlannerWindowDefaultFallbacks",
    "hugeBoundedPlannerQualityRejected",
    "hugeBoundedPlannerQualityDefaultFallbacks",
    "hugeBoundedPlannerRequesterCorridorAgents",
    "hugeBoundedPlannerRequesterCorridorReservations",
    "hugeBoundedPlannerRequesterCorridorContractAgents",
    "hugeBoundedPlannerRequesterCorridorContractReservations",
    "hugeBoundedPlannerRequesterCorridorContractEtaReadyAgents",
    "hugeBoundedPlannerRequesterCorridorContractDeadendAgents",
    "hugeBoundedPlannerRequesterCorridorContractDeferred",
    "hugeBoundedPlannerProactiveRequesterCandidates",
    "hugeBoundedPlannerProactiveRequesterCorridors",
    "hugeBoundedPlannerProactiveRequesterActiveLimitSkips",
    "hugeBoundedPlannerTaskFrontierSimulatedAdvances",
    "hugeBoundedPlannerTaskFrontierContinuationActions",
    "hugeBoundedPlannerTaskFrontierContinuationGuardChecks",
    "hugeBoundedPlannerTaskFrontierContinuationGuardDisabled",
    "hugeBoundedPlannerTaskFrontierContinuationGuardActiveAssignmentSum",
    "hugeBoundedPlannerTaskFrontierContinuationGuardActiveAssignmentMin",
    "hugeBoundedPlannerTaskFrontierContinuationGuardActiveAssignmentMax",
    "hugeBoundedPlannerTaskFrontierContinuationGuardActiveAssignmentLast",
    "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegAssignmentSum",
    "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegPctSum",
    "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegPctMin",
    "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegPctMax",
    "hugeBoundedPlannerTaskFrontierContinuationGuardFinalLegPctLast",
    "hugeBoundedPlannerTaskFrontierContinuationGuardMinActiveRequiredMax",
    "hugeBoundedPlannerOpenedFrontierWaitAgents",
    "hugeBoundedPlannerOpenedFrontierWaitReadyAgents",
    "hugeBoundedPlannerOpenedFrontierWaitSelected",
    "hugeBoundedPlannerOpenedFrontierWaitActions",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedActions",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedDeadendActions",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedFollowSelected",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedFollowActions",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryAttempts",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryActions",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryRequesterCorridorAttempts",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryRequesterCorridorActions",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryRequesterCorridorEtaReadyAttempts",
    "hugeBoundedPlannerOpenedFrontierWaitGuidedBlockedRetryRequesterCorridorEtaReadyActions",
    "hugeBoundedPlannerYieldSuccessProbes",
    "hugeBoundedPlannerYieldSuccessRequesterTaskEvent10",
    "hugeBoundedPlannerYieldSuccessRequesterTaskEvent50",
    "hugeBoundedPlannerYieldSuccessRequesterTaskEvent200",
    "hugeBoundedPlannerYieldSuccessRequesterTaskEvent300",
    "hugeBoundedPlannerYieldSuccessRequesterEtaSlack50TaskEvent",
    "hugeBoundedPlannerYieldSuccessRequesterDelayAdjustedEtaSlack50TaskEvent",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueProbes",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueTaskEvent10",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueTaskEvent50",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueExpired",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayed",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayAdjustedTaskEvent50",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayAdjustedExpired",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDuePending",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50Probes",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50TaskEvent50",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50TaskEvent50WithMargin",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50EtaSlackTaskEvent",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50DelayAdjustedEtaSlackTaskEvent",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50Expired",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50Delayed",
    "hugeBoundedPlannerYieldSuccessRequesterTaskEvent10Ratio",
    "hugeBoundedPlannerYieldSuccessRequesterTaskEvent50Ratio",
    "hugeBoundedPlannerYieldSuccessRequesterTaskEvent200Ratio",
    "hugeBoundedPlannerYieldSuccessRequesterTaskEvent300Ratio",
    "hugeBoundedPlannerYieldSuccessRequesterEtaSlack50TaskEventRatio",
    "hugeBoundedPlannerYieldSuccessRequesterDelayAdjustedEtaSlack50TaskEventRatio",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueTaskEvent10Ratio",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueTaskEvent50Ratio",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayAdjustedTaskEvent50Ratio",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueExpiredRatio",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayAdjustedExpiredRatio",
    "hugeBoundedPlannerYieldSuccessRequesterEtaDueDelayedRatio",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50TaskEvent50Ratio",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50TaskEvent50WithMarginRatio",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50EtaSlackTaskEventRatio",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50DelayAdjustedEtaSlackTaskEventRatio",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50ExpiredRatio",
    "hugeBoundedPlannerYieldSuccessRequesterReachable50DelayedRatio",
    "hugeBoundedPlannerYieldSuccessAnyTaskEvent10",
    "hugeBoundedPlannerYieldSuccessAnyTaskEvent50",
    "hugeBoundedPlannerYieldSuccessAnyTaskEvent200",
    "hugeBoundedPlannerYieldSuccessAnyTaskEvent300",
    "hugeBoundedPlannerYieldSuccessAnyTaskEvent10Ratio",
    "hugeBoundedPlannerYieldSuccessAnyTaskEvent50Ratio",
    "hugeBoundedPlannerYieldSuccessAnyTaskEvent200Ratio",
    "hugeBoundedPlannerYieldSuccessAnyTaskEvent300Ratio",
    "hugeBoundedPlannerYieldSuccessPending",
    "hugeBoundedPlannerYieldSuccessDuplicateSkips",
    "hugeCompletionSchedulerInvocations",
    "hugeCompletionSchedulerTasks",
    "hugeCompletionSchedulerKept",
    "hugeCompletionSchedulerCongestionAwareInvocations",
    "hugeCompletionSchedulerCongestionAwareRatio",
    "hugeCompletionSchedulerPickupCostSum",
    "hugeCompletionSchedulerRemainingCostSum",
    "hugeCompletionSchedulerCongestionPenaltySum",
    "hugeCompletionSchedulerSelectionScoreSum",
    "hugeCompletionSchedulerGuidedRefineRequested",
    "hugeCompletionSchedulerGuidedRefineCandidates",
    "hugeCompletionSchedulerGuidedRefineTargets",
    "hugeCompletionSchedulerGuidedRefineCostUpdates",
    "hugeCompletionSchedulerGuidedRefinePickupCostSum",
    "hugeCompletionSchedulerGuidedRejectRequested",
    "hugeCompletionSchedulerGuidedRejectCandidates",
    "hugeCompletionSchedulerGuidedRejectTargets",
    "hugeCompletionSchedulerGuidedRejectCostUpdates",
    "hugeCompletionSchedulerGuidedRejectCount",
    "hugeCompletionSchedulerGuidedProbeAgents",
    "hugeCompletionSchedulerGuidedRejectPickupCostSum",
    "hugeCompletionSchedulerGuidedRejectDeltaSum",
    "hugeAssignmentSchedulerInvocations",
    "hugeAssignmentSchedulerTasks",
    "hugeAssignmentSchedulerAssigned",
    "hugeAssignmentSchedulerRegionLimitedInvocations",
    "hugeAssignmentSchedulerRegionLimitedRatio",
    "hugeAssignmentSchedulerBinnedHits",
    "hugeAssignmentSchedulerBinnedHitRatio",
    "hugeAssignmentSchedulerFallbacks",
    "hugeAssignmentSchedulerScannedAgents",
    "hugeAssignmentSchedulerFullScanAgents",
    "ironLongRunRhythmRecords",
    "ironLongRunRhythmCompletionCandidateTasksSum",
    "ironLongRunRhythmCompletionCandidateKeptSum",
    "ironLongRunRhythmCompletionCandidateKeptMin",
    "ironLongRunRhythmCompletionCandidateKeptMax",
    "ironLongRunRhythmCompletionCandidateKeptLast",
    "ironLongRunRhythmAssignmentTasksSum",
    "ironLongRunRhythmAssignmentAssignedSum",
    "ironLongRunRhythmAssignmentAssignedMin",
    "ironLongRunRhythmAssignmentAssignedMax",
    "ironLongRunRhythmAssignmentAssignedLast",
    "ironLongRunRhythmActiveAssignmentsLast",
    "ironLongRunRhythmAssignmentBudgetLast",
    "ironLongRunRhythmFreeAgentsAfterLast",
    "ironLongRunRhythmFreeTasksAfterLast",
    "ironLongRunRhythmIntervalEndLast",
    "ironLongRunRhythmFloor0To1000",
    "ironLongRunRhythmFloor1000To2000",
    "ironLongRunRhythmFloor2000To3000",
    "ironLongRunRhythmFloor3000To4000",
    "ironLongRunRhythmFloor4000To5000",
    "ironLongRunRhythmFloorChecks",
    "ironLongRunRhythmFloorViolations",
    "ironLongRunRhythmFloorMarginMin",
    "ironLongRunRhythmFloorMarginLast",
    "ironLongRunRhythmFloorViolation0To1000",
    "ironLongRunRhythmFloorViolation1000To2000",
    "ironLongRunRhythmFloorViolation2000To3000",
    "ironLongRunRhythmFloorViolation3000To4000",
    "ironLongRunRhythmFloorViolation4000To5000",
    "ironLongRunRhythmTotalAssignedFloor",
    "ironLongRunRhythmTotalKeptFloor",
    "ironLongRunRhythmTotalFloorViolations",
    "ironLongRunRhythmTotalAssignedFloorMargin",
    "ironLongRunRhythmTotalKeptFloorMargin",
]

CITY_COMPLETION_FIELDS = [
    "cityCompletionSchedulerInvocations",
    "cityCompletionSchedulerTasks",
    "cityCompletionSchedulerPenaltyTasks",
    "cityCompletionSchedulerPenaltyTaskRatio",
    "cityCompletionSchedulerPenaltySum",
    "cityCompletionSchedulerPenaltyMean",
    "cityCompletionSchedulerWeightMean",
    "cityCompletionSchedulerBinSizeMean",
    "cityCompletionSchedulerLastTimestep",
    "cityCompletionSchedulerMaxTimestep",
]

ASSIGNMENT_CONGESTION_FIELDS = [
    "assignmentCongestionSchedulerInvocations",
    "assignmentCongestionSchedulerAgents",
    "assignmentCongestionSchedulerTasks",
    "assignmentCongestionSchedulerRefinedEdges",
    "assignmentCongestionSchedulerFallbackEdges",
    "assignmentCongestionSchedulerEdges",
    "assignmentCongestionSchedulerPenalizedEdges",
    "assignmentCongestionSchedulerPenalizedEdgeRatio",
    "assignmentCongestionSchedulerEdgePenaltySum",
    "assignmentCongestionSchedulerEdgePenaltyMean",
    "assignmentCongestionSchedulerMaxEdgePenalty",
    "assignmentCongestionSchedulerTaskRawSum",
    "assignmentCongestionSchedulerTaskPenaltySum",
    "assignmentCongestionSchedulerTaskPenaltyMean",
    "assignmentCongestionSchedulerAgentRawSum",
    "assignmentCongestionSchedulerTaskWeightMean",
    "assignmentCongestionSchedulerAgentWeightMean",
    "assignmentCongestionSchedulerDivisorMean",
    "assignmentCongestionSchedulerCapMean",
    "assignmentCongestionSchedulerBinSizeMean",
    "assignmentCongestionSchedulerLastTimestep",
    "assignmentCongestionSchedulerMaxTimestep",
]

REGION_LIMITED_CANDIDATE_FIELDS = [
    "regionLimitedCandidateSchedulerInvocations",
    "regionLimitedCandidateSchedulerTasks",
    "regionLimitedCandidateSchedulerKept",
    "regionLimitedCandidateSchedulerKeepRatio",
    "regionLimitedCandidateSchedulerBudgetMean",
    "regionLimitedCandidateSchedulerCongestionAwareInvocations",
    "regionLimitedCandidateSchedulerCongestionAwareRatio",
    "regionLimitedCandidateSchedulerBalancedInvocations",
    "regionLimitedCandidateSchedulerBalancedRatio",
    "regionLimitedCandidateSchedulerActiveBins",
    "regionLimitedCandidateSchedulerActiveBinsMean",
    "regionLimitedCandidateSchedulerBalanceQuotaMean",
    "regionLimitedCandidateSchedulerBalanceReservePctMean",
    "regionLimitedCandidateSchedulerBalanceReserveBudgetMean",
    "regionLimitedCandidateSchedulerBalancedGlobalKept",
    "regionLimitedCandidateSchedulerBalancedGlobalKeptRatio",
    "regionLimitedCandidateSchedulerBalancedKept",
    "regionLimitedCandidateSchedulerOverflowKept",
    "regionLimitedCandidateSchedulerBalancedKeptRatio",
    "regionLimitedCandidateSchedulerPickupCostSum",
    "regionLimitedCandidateSchedulerRemainingCostSum",
    "regionLimitedCandidateSchedulerCongestionPenaltySum",
    "regionLimitedCandidateSchedulerScoreSum",
    "regionLimitedCandidateSchedulerLastTimestep",
    "regionLimitedCandidateSchedulerMaxTimestep",
]

EXECUTOR_STAGED_FIELDS = [
    "executorStagedActionCapSamples",
    "executorStagedActionCapMean",
    "executorStagedActionCapMax",
    "executorStagedActionInitialNonwait",
    "executorStagedActionInitialAtCapAgents",
    "executorStagedActionInitialMax",
    "executorStagedActionAppendedNonwait",
    "executorStagedActionThrottleSkips",
    "executorStagedActionThrottleAgents",
    "executorStagedActionThrottleRatio",
]


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Summarize benchmark metadata into CSV and Markdown tables."
    )
    parser.add_argument("cases_file", type=Path)
    parser.add_argument("output_root", type=Path)
    parser.add_argument(
        "--assert-clean-default",
        action="store_true",
        help=(
            "fail if any case uses guided relax, external facade, huge bounded "
            "planner, or unexpected child LORR_* environment"
        ),
    )
    args = parser.parse_args()

    cases_file = args.cases_file
    output_root = args.output_root
    meta_dir = output_root / "meta"
    summary_csv = output_root / "summary.csv"
    summary_md = output_root / "summary.md"

    cases = parse_cases(cases_file)
    clean_default_failures = (
        build_clean_default_failures(cases, meta_dir)
        if args.assert_clean_default
        else []
    )

    rows: list[dict[str, object]] = []
    for case in cases:
        meta_path = meta_dir / f"{case['case_id']}.meta.json"
        payload: dict[str, object] = {
            "case_id": case["case_id"],
            "input_file": case["input_file"],
            "simulation_time": int(case["simulation_time"]),
            "note": case["note"],
            "status": "missing",
            "exit_code": None,
            "timed_out": None,
            "memory_exceeded": None,
            "wall_sec": None,
            "maxrss_kb": None,
            "peak_rss_kb": None,
            "memory_limit_gib": None,
            "memory_limit_kb": None,
            "numTaskFinished": None,
            "plannerEpisodes": None,
            "plannerTimeTotalSec": None,
            "plannerTimeMeanSec": None,
            "plannerTimeMaxSec": None,
            "guidedRelaxFusedChunks": None,
            "guidedRelaxFallbackChunks": None,
            "guidedRelaxFusedKernelLaunches": None,
            "guidedRelaxFallbackKernelLaunches": None,
            "guidedRelaxFusedTargetBatchHits": None,
            "guidedRelaxFusedTargetBatchMean": None,
            "guidedRelaxFusedTargetBatchMax": None,
            "externalFacadeSuccesses": None,
            "externalFacadeFallbacks": None,
            "externalFacadeActiveSlots": None,
            "externalFacadeActionfulSlots": None,
            "externalFacadeActionfulRatio": None,
            "externalFacadeRequestedForward": None,
            "externalFacadeAcceptedForward": None,
            "externalFacadeBlockedForward": None,
            "externalFacadeBlockedForwardRatio": None,
            "externalFacadeSparseStep0ShadowProbes": None,
            "externalFacadeSparseStep0ShadowSolvedClusters": None,
            "externalFacadeSparseStep0ShadowImprovedClusters": None,
            "externalFacadeSparseStep0ShadowClusterAgents": None,
            "externalFacadeSparseStep0ShadowMaxClusterSize": None,
            "externalFacadeSparseStep0ShadowBaselineActionful": None,
            "externalFacadeSparseStep0ShadowBaselineAcceptedForward": None,
            "externalFacadeSparseStep0ShadowStep2Actionful": None,
            "externalFacadeSparseStep0ShadowStep2AcceptedForward": None,
            "externalFacadeDestroyRepairShadowProbes": None,
            "externalFacadeDestroyRepairShadowSolvedClusters": None,
            "externalFacadeDestroyRepairShadowImprovedClusters": None,
            "externalFacadeDestroyRepairShadowClusterAgents": None,
            "externalFacadeDestroyRepairShadowMaxClusterSize": None,
            "externalFacadeDestroyRepairShadowBaselineActionful": None,
            "externalFacadeDestroyRepairShadowBaselineAcceptedForward": None,
            "externalFacadeDestroyRepairShadowRepairActionful": None,
            "externalFacadeDestroyRepairShadowRepairAcceptedForward": None,
            "externalFacadeBlockedForwardShadowProbes": None,
            "externalFacadeBlockedForwardShadowSolvedClusters": None,
            "externalFacadeBlockedForwardShadowImprovedClusters": None,
            "externalFacadeBlockedForwardShadowClusterAgents": None,
            "externalFacadeBlockedForwardShadowMaxClusterSize": None,
            "externalFacadeBlockedForwardShadowBaselineActionful": None,
            "externalFacadeBlockedForwardShadowBaselineAcceptedForward": None,
            "externalFacadeBlockedForwardShadowRepairActionful": None,
            "externalFacadeBlockedForwardShadowRepairAcceptedForward": None,
            "externalFacadeWindowedSubsetProfileEpisodes": None,
            "externalFacadeWindowedSubsetProfileFocusAgents": None,
            "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents": None,
            "externalFacadeWindowedSubsetProfileContestedForwardAgents": None,
            "externalFacadeWindowedSubsetProfileTerminalWaitAgents": None,
            "externalFacadeWindowedSubsetProfileClusterCount": None,
            "externalFacadeWindowedSubsetProfileMaxClusterSize": None,
            "externalFacadeWindowedSubsetProfileRepairedClusters": None,
            "externalFacadeWindowedSubsetProfileImprovedClusters": None,
            "externalFacadeWindowedSubsetProfileRepairedAgents": None,
            "externalFacadeWindowedSubsetAttempts": None,
            "externalFacadeWindowedSubsetCommits": None,
            "externalFacadeWindowedSubsetFallbacks": None,
            "externalFacadeLastUsed": None,
            "externalFacadeLastHorizon": None,
            "externalFacadeLastProfile": None,
            "externalFacadeLastReason": None,
            "externalFacadeStrictShortHorizonGateChecks": None,
            "externalFacadeStrictShortHorizonGateAdmits": None,
            "externalFacadeStrictShortHorizonGateRejects": None,
            "externalFacadeStrictShortHorizonGateAdmitFocusAgentsMean": None,
            "externalFacadeStrictShortHorizonGateAdmitNearGoalAgentsMean": None,
            "externalFacadeStrictShortHorizonGateAdmitContestedAgentsMean": None,
            "externalFacadeStrictShortHorizonGateAdmitClusterCountMean": None,
            "externalFacadeStrictShortHorizonGateAdmitMaxClusterSizeMean": None,
            "externalFacadeStrictShortHorizonGateRejectFocusAgentsMean": None,
            "externalFacadeStrictShortHorizonGateRejectNearGoalAgentsMean": None,
            "externalFacadeStrictShortHorizonGateRejectContestedAgentsMean": None,
            "externalFacadeStrictShortHorizonGateRejectClusterCountMean": None,
            "externalFacadeStrictShortHorizonGateRejectMaxClusterSizeMean": None,
            "externalFacadeShortHorizonSubsetPrimaryAttempts": None,
            "externalFacadeShortHorizonSubsetPrimaryCommits": None,
            "externalFacadeShortHorizonSubsetPrimaryFallbacks": None,
            "externalFacadeShortHorizonSubsetPrimaryLastProfile": None,
            "externalFacadeShortHorizonSubsetPrimaryLastReason": None,
            "externalFacadeShortHorizonSubsetPrimaryLastFrontierSize": None,
            "externalFacadeShortHorizonSubsetPrimaryLastSubsetSize": None,
            "externalFacadeShortHorizonSubsetPrimaryLastHorizon": None,
            "externalFacadeShortHorizonSubsetPrimaryBaseAcceptedForward": None,
            "externalFacadeShortHorizonSubsetPrimaryFinalAcceptedForward": None,
            "externalFacadeShortHorizonSubsetPrimaryChangedAgents": None,
            "externalFacadeShortHorizonSubsetPrimaryChangedSlots": None,
            "externalFacadeShortHorizonSubsetPrimarySolvedClusters": None,
            "externalFacadeShortHorizonSubsetPrimaryLastBaseAcceptedForward": None,
            "externalFacadeShortHorizonSubsetPrimaryLastFinalAcceptedForward": None,
            "externalFacadeShortHorizonSubsetPrimaryLastChangedAgents": None,
            "externalFacadeShortHorizonSubsetPrimaryLastChangedSlots": None,
            "externalFacadeShortHorizonSubsetPrimaryLastSolvedClusters": None,
            "externalFacadeEpisodeCount": None,
            "externalFacadeEpisodeStrictShortHorizonGateCheckCount": None,
            "externalFacadeEpisodeStrictShortHorizonGateAdmitCount": None,
            "externalFacadeEpisodeStrictShortHorizonGateRejectCount": None,
            "externalFacadeEpisodeStrictShortHorizonGateAdmitProfileMode": None,
            "externalFacadeEpisodeStrictShortHorizonGateAdmitFocusAgentsMean": None,
            "externalFacadeEpisodeStrictShortHorizonGateAdmitNearGoalAgentsMean": None,
            "externalFacadeEpisodeStrictShortHorizonGateAdmitContestedAgentsMean": None,
            "externalFacadeEpisodeStrictShortHorizonGateAdmitClusterCountMean": None,
            "externalFacadeEpisodeStrictShortHorizonGateAdmitMaxClusterSizeMean": None,
            "externalFacadeEpisodeStrictShortHorizonGateRejectProfileMode": None,
            "externalFacadeEpisodeStrictShortHorizonGateRejectFocusAgentsMean": None,
            "externalFacadeEpisodeStrictShortHorizonGateRejectNearGoalAgentsMean": None,
            "externalFacadeEpisodeStrictShortHorizonGateRejectContestedAgentsMean": None,
            "externalFacadeEpisodeStrictShortHorizonGateRejectClusterCountMean": None,
            "externalFacadeEpisodeStrictShortHorizonGateRejectMaxClusterSizeMean": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryAttemptCount": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryCommitCount": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryFallbackCount": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryProfileMode": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryReasonMode": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryFrontierSizeMean": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimarySubsetSizeMean": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryHorizonMean": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryBaseAcceptedForwardMean": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryFinalAcceptedForwardMean": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedAgentsMean": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedSlotsMean": None,
            "externalFacadeEpisodeShortHorizonSubsetPrimarySolvedClustersMean": None,
            "externalFacadeEpisodeSuccessCount": None,
            "externalFacadeEpisodeFallbackCount": None,
            "externalFacadeEpisodeSuccessPlannerMeanMs": None,
            "externalFacadeEpisodeSuccessPlannerP90Ms": None,
            "externalFacadeEpisodeSuccessPlannerMaxMs": None,
            "externalFacadeEpisodeFallbackPlannerMeanMs": None,
            "externalFacadeEpisodeFallbackPlannerP90Ms": None,
            "externalFacadeEpisodeFallbackPlannerMaxMs": None,
            "externalFacadeEpisodeFallbackReasonMode": None,
            "externalFacadeEpisodeGoalCloseFallbackCount": None,
            "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs": None,
            "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms": None,
            "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs": None,
            "externalFacadeEpisodeGoalCloseFallbackHorizonMean": None,
            "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare": None,
            "externalFacadeEpisodeConflictFallbackCount": None,
            "externalFacadeEpisodeConflictFallbackPlannerMeanMs": None,
            "externalFacadeEpisodeConflictFallbackPlannerP90Ms": None,
            "externalFacadeEpisodeConflictFallbackPlannerMaxMs": None,
            "externalFacadeEpisodeConflictFallbackHorizonMean": None,
            "externalFacadeEpisodeConflictFallbackShortHorizonShare": None,
            "externalFacadeEpisodeOtherFallbackCount": None,
            "externalFacadeEpisodeOtherFallbackPlannerMeanMs": None,
            "externalFacadeEpisodeOtherFallbackHorizonMean": None,
            "externalFacadeEpisodeOtherExactReasonMode": None,
            "externalFacadeEpisodeRawBlockedFallbackCount": None,
            "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs": None,
            "externalFacadeEpisodeRawBlockedFallbackHorizonMean": None,
            "externalFacadeEpisodeBlockedFallbackCount": None,
            "externalFacadeEpisodeBlockedFallbackPlannerMeanMs": None,
            "externalFacadeEpisodeBlockedFallbackHorizonMean": None,
            "externalFacadeEpisodeSparseStep0FallbackCount": None,
            "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs": None,
            "externalFacadeEpisodeSparseStep0FallbackHorizonMean": None,
            "externalFacadeEpisodeSparseStep0ShadowProbeCount": None,
            "externalFacadeEpisodeSparseStep0ShadowSolvedClusters": None,
            "externalFacadeEpisodeSparseStep0ShadowImprovedClusters": None,
            "externalFacadeEpisodeSparseStep0ShadowClusterAgents": None,
            "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize": None,
            "externalFacadeEpisodeSparseStep0ShadowBaselineActionful": None,
            "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward": None,
            "externalFacadeEpisodeSparseStep0ShadowStep2Actionful": None,
            "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward": None,
            "externalFacadeEpisodeDestroyRepairShadowProbeCount": None,
            "externalFacadeEpisodeDestroyRepairShadowSolvedClusters": None,
            "externalFacadeEpisodeDestroyRepairShadowImprovedClusters": None,
            "externalFacadeEpisodeDestroyRepairShadowClusterAgents": None,
            "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize": None,
            "externalFacadeEpisodeDestroyRepairShadowBaselineActionful": None,
            "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward": None,
            "externalFacadeEpisodeDestroyRepairShadowRepairActionful": None,
            "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward": None,
            "externalFacadeEpisodeBlockedForwardShadowProbeCount": None,
            "externalFacadeEpisodeBlockedForwardShadowSolvedClusters": None,
            "externalFacadeEpisodeBlockedForwardShadowImprovedClusters": None,
            "externalFacadeEpisodeBlockedForwardShadowClusterAgents": None,
            "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize": None,
            "externalFacadeEpisodeBlockedForwardShadowBaselineActionful": None,
            "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward": None,
            "externalFacadeEpisodeBlockedForwardShadowRepairActionful": None,
            "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward": None,
            "externalFacadeEpisodeWindowedSubsetProfileCount": None,
            "externalFacadeEpisodeWindowedSubsetProfileFocusAgents": None,
            "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents": None,
            "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents": None,
            "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents": None,
            "externalFacadeEpisodeWindowedSubsetProfileClusterCount": None,
            "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize": None,
            "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters": None,
            "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters": None,
            "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents": None,
            "externalFacadeEpisodeWindowedSubsetAttemptCount": None,
            "externalFacadeEpisodeWindowedSubsetCommitCount": None,
            "externalFacadeEpisodeWindowedSubsetFallbackCount": None,
            "externalFacadeEpisodeWindowedSubsetFallbackReasonMode": None,
            "externalFacadeEpisodeWindowedSubsetCommitFocusAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitUnresolvedForwardAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitContestedForwardAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitTerminalWaitAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitClusterCountMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitMaxClusterSizeMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitRepairedClustersMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitImprovedClustersMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitRepairedAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitActionfulRatioMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitAcceptanceRatioMean": None,
            "externalFacadeEpisodeWindowedSubsetCommitBlockedRatioMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackFocusAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackUnresolvedForwardAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackContestedForwardAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackTerminalWaitAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackClusterCountMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackMaxClusterSizeMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackRepairedClustersMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackImprovedClustersMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackRepairedAgentsMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackActionfulRatioMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackAcceptanceRatioMean": None,
            "externalFacadeEpisodeWindowedSubsetFallbackBlockedRatioMean": None,
            "externalFacadeEpisodeLowActionfulFallbackCount": None,
            "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs": None,
            "externalFacadeEpisodeLowActionfulFallbackHorizonMean": None,
            "externalFacadeEpisodeSparseLowActionfulFallbackCount": None,
            "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs": None,
            "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean": None,
            "numEntryTimeouts": None,
            "numPlannerErrors": None,
            "numScheduleErrors": None,
        }
        payload.update({field: None for field in HUGE_BOUNDED_FIELDS})
        payload.update({field: None for field in CITY_COMPLETION_FIELDS})
        payload.update({field: None for field in ASSIGNMENT_CONGESTION_FIELDS})
        payload.update({field: None for field in REGION_LIMITED_CANDIDATE_FIELDS})
        payload.update({field: None for field in EXECUTOR_STAGED_FIELDS})
        if meta_path.exists():
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
            metrics = meta.get("metrics", {})
            payload.update(
                {
                    field: metrics.get(field)
                    for field in HUGE_BOUNDED_FIELDS
                }
            )
            payload.update(
                {
                    field: metrics.get(field)
                    for field in CITY_COMPLETION_FIELDS
                }
            )
            payload.update(
                {
                    field: metrics.get(field)
                    for field in ASSIGNMENT_CONGESTION_FIELDS
                }
            )
            payload.update(
                {
                    field: metrics.get(field)
                    for field in REGION_LIMITED_CANDIDATE_FIELDS
                }
            )
            payload.update(
                {
                    field: metrics.get(field)
                    for field in EXECUTOR_STAGED_FIELDS
                }
            )
            payload.update(
                {
                    "status": meta.get("status"),
                    "exit_code": meta.get("exit_code"),
                    "timed_out": meta.get("timed_out"),
                    "memory_exceeded": meta.get("memory_exceeded"),
                    "wall_sec": meta.get("wall_sec"),
                    "maxrss_kb": meta.get("maxrss_kb"),
                    "peak_rss_kb": meta.get("peak_rss_kb"),
                    "memory_limit_gib": meta.get("memory_limit_gib"),
                    "memory_limit_kb": meta.get("memory_limit_kb"),
                    "numTaskFinished": metrics.get("numTaskFinished"),
                    "taskFinishedFloor": metrics.get("taskFinishedFloor"),
                    "taskFinishedFloorMargin": metrics.get("taskFinishedFloorMargin"),
                    "plannerEpisodes": metrics.get("plannerEpisodes"),
                    "plannerTimeTotalSec": metrics.get("plannerTimeTotalSec"),
                    "plannerTimeMeanSec": metrics.get("plannerTimeMeanSec"),
                    "plannerTimeMaxSec": metrics.get("plannerTimeMaxSec"),
                    "guidedRelaxFusedChunks": metrics.get("guidedRelaxFusedChunks"),
                    "guidedRelaxFallbackChunks": metrics.get("guidedRelaxFallbackChunks"),
                    "guidedRelaxFusedKernelLaunches": metrics.get(
                        "guidedRelaxFusedKernelLaunches"
                    ),
                    "guidedRelaxFallbackKernelLaunches": metrics.get(
                        "guidedRelaxFallbackKernelLaunches"
                    ),
                    "guidedRelaxFusedTargetBatchHits": metrics.get(
                        "guidedRelaxFusedTargetBatchHits"
                    ),
                    "guidedRelaxFusedTargetBatchMean": metrics.get(
                        "guidedRelaxFusedTargetBatchMean"
                    ),
                    "guidedRelaxFusedTargetBatchMax": metrics.get(
                        "guidedRelaxFusedTargetBatchMax"
                    ),
                    "externalFacadeSuccesses": metrics.get("externalFacadeSuccesses"),
                    "externalFacadeFallbacks": metrics.get("externalFacadeFallbacks"),
                    "externalFacadeActiveSlots": metrics.get("externalFacadeActiveSlots"),
                    "externalFacadeActionfulSlots": metrics.get("externalFacadeActionfulSlots"),
                    "externalFacadeActionfulRatio": metrics.get("externalFacadeActionfulRatio"),
                    "externalFacadeRequestedForward": metrics.get(
                        "externalFacadeRequestedForward"
                    ),
                    "externalFacadeAcceptedForward": metrics.get(
                        "externalFacadeAcceptedForward"
                    ),
                    "externalFacadeBlockedForward": metrics.get(
                        "externalFacadeBlockedForward"
                    ),
                    "externalFacadeBlockedForwardRatio": metrics.get(
                        "externalFacadeBlockedForwardRatio"
                    ),
                    "externalFacadeSparseStep0ShadowProbes": metrics.get(
                        "externalFacadeSparseStep0ShadowProbes"
                    ),
                    "externalFacadeSparseStep0ShadowSolvedClusters": metrics.get(
                        "externalFacadeSparseStep0ShadowSolvedClusters"
                    ),
                    "externalFacadeSparseStep0ShadowImprovedClusters": metrics.get(
                        "externalFacadeSparseStep0ShadowImprovedClusters"
                    ),
                    "externalFacadeSparseStep0ShadowClusterAgents": metrics.get(
                        "externalFacadeSparseStep0ShadowClusterAgents"
                    ),
                    "externalFacadeSparseStep0ShadowMaxClusterSize": metrics.get(
                        "externalFacadeSparseStep0ShadowMaxClusterSize"
                    ),
                    "externalFacadeSparseStep0ShadowBaselineActionful": metrics.get(
                        "externalFacadeSparseStep0ShadowBaselineActionful"
                    ),
                    "externalFacadeSparseStep0ShadowBaselineAcceptedForward": metrics.get(
                        "externalFacadeSparseStep0ShadowBaselineAcceptedForward"
                    ),
                    "externalFacadeSparseStep0ShadowStep2Actionful": metrics.get(
                        "externalFacadeSparseStep0ShadowStep2Actionful"
                    ),
                    "externalFacadeSparseStep0ShadowStep2AcceptedForward": metrics.get(
                        "externalFacadeSparseStep0ShadowStep2AcceptedForward"
                    ),
                    "externalFacadeDestroyRepairShadowProbes": metrics.get(
                        "externalFacadeDestroyRepairShadowProbes"
                    ),
                    "externalFacadeDestroyRepairShadowSolvedClusters": metrics.get(
                        "externalFacadeDestroyRepairShadowSolvedClusters"
                    ),
                    "externalFacadeDestroyRepairShadowImprovedClusters": metrics.get(
                        "externalFacadeDestroyRepairShadowImprovedClusters"
                    ),
                    "externalFacadeDestroyRepairShadowClusterAgents": metrics.get(
                        "externalFacadeDestroyRepairShadowClusterAgents"
                    ),
                    "externalFacadeDestroyRepairShadowMaxClusterSize": metrics.get(
                        "externalFacadeDestroyRepairShadowMaxClusterSize"
                    ),
                    "externalFacadeDestroyRepairShadowBaselineActionful": metrics.get(
                        "externalFacadeDestroyRepairShadowBaselineActionful"
                    ),
                    "externalFacadeDestroyRepairShadowBaselineAcceptedForward": metrics.get(
                        "externalFacadeDestroyRepairShadowBaselineAcceptedForward"
                    ),
                    "externalFacadeDestroyRepairShadowRepairActionful": metrics.get(
                        "externalFacadeDestroyRepairShadowRepairActionful"
                    ),
                    "externalFacadeDestroyRepairShadowRepairAcceptedForward": metrics.get(
                        "externalFacadeDestroyRepairShadowRepairAcceptedForward"
                    ),
                    "externalFacadeBlockedForwardShadowProbes": metrics.get(
                        "externalFacadeBlockedForwardShadowProbes"
                    ),
                    "externalFacadeBlockedForwardShadowSolvedClusters": metrics.get(
                        "externalFacadeBlockedForwardShadowSolvedClusters"
                    ),
                    "externalFacadeBlockedForwardShadowImprovedClusters": metrics.get(
                        "externalFacadeBlockedForwardShadowImprovedClusters"
                    ),
                    "externalFacadeBlockedForwardShadowClusterAgents": metrics.get(
                        "externalFacadeBlockedForwardShadowClusterAgents"
                    ),
                    "externalFacadeBlockedForwardShadowMaxClusterSize": metrics.get(
                        "externalFacadeBlockedForwardShadowMaxClusterSize"
                    ),
                    "externalFacadeBlockedForwardShadowBaselineActionful": metrics.get(
                        "externalFacadeBlockedForwardShadowBaselineActionful"
                    ),
                    "externalFacadeBlockedForwardShadowBaselineAcceptedForward": metrics.get(
                        "externalFacadeBlockedForwardShadowBaselineAcceptedForward"
                    ),
                    "externalFacadeBlockedForwardShadowRepairActionful": metrics.get(
                        "externalFacadeBlockedForwardShadowRepairActionful"
                    ),
                    "externalFacadeBlockedForwardShadowRepairAcceptedForward": metrics.get(
                        "externalFacadeBlockedForwardShadowRepairAcceptedForward"
                    ),
                    "externalFacadeWindowedSubsetProfileEpisodes": metrics.get(
                        "externalFacadeWindowedSubsetProfileEpisodes"
                    ),
                    "externalFacadeWindowedSubsetProfileFocusAgents": metrics.get(
                        "externalFacadeWindowedSubsetProfileFocusAgents"
                    ),
                    "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents": metrics.get(
                        "externalFacadeWindowedSubsetProfileUnresolvedForwardAgents"
                    ),
                    "externalFacadeWindowedSubsetProfileContestedForwardAgents": metrics.get(
                        "externalFacadeWindowedSubsetProfileContestedForwardAgents"
                    ),
                    "externalFacadeWindowedSubsetProfileTerminalWaitAgents": metrics.get(
                        "externalFacadeWindowedSubsetProfileTerminalWaitAgents"
                    ),
                    "externalFacadeWindowedSubsetProfileClusterCount": metrics.get(
                        "externalFacadeWindowedSubsetProfileClusterCount"
                    ),
                    "externalFacadeWindowedSubsetProfileMaxClusterSize": metrics.get(
                        "externalFacadeWindowedSubsetProfileMaxClusterSize"
                    ),
                    "externalFacadeWindowedSubsetProfileRepairedClusters": metrics.get(
                        "externalFacadeWindowedSubsetProfileRepairedClusters"
                    ),
                    "externalFacadeWindowedSubsetProfileImprovedClusters": metrics.get(
                        "externalFacadeWindowedSubsetProfileImprovedClusters"
                    ),
                    "externalFacadeWindowedSubsetProfileRepairedAgents": metrics.get(
                        "externalFacadeWindowedSubsetProfileRepairedAgents"
                    ),
                    "externalFacadeWindowedSubsetAttempts": metrics.get(
                        "externalFacadeWindowedSubsetAttempts"
                    ),
                    "externalFacadeWindowedSubsetCommits": metrics.get(
                        "externalFacadeWindowedSubsetCommits"
                    ),
                    "externalFacadeWindowedSubsetFallbacks": metrics.get(
                        "externalFacadeWindowedSubsetFallbacks"
                    ),
                    "externalFacadeLastUsed": metrics.get("externalFacadeLastUsed"),
                    "externalFacadeLastHorizon": metrics.get("externalFacadeLastHorizon"),
                    "externalFacadeLastProfile": metrics.get("externalFacadeLastProfile"),
                    "externalFacadeLastReason": metrics.get("externalFacadeLastReason"),
                    "externalFacadeStrictShortHorizonGateChecks": metrics.get(
                        "externalFacadeStrictShortHorizonGateChecks"
                    ),
                    "externalFacadeStrictShortHorizonGateAdmits": metrics.get(
                        "externalFacadeStrictShortHorizonGateAdmits"
                    ),
                    "externalFacadeStrictShortHorizonGateRejects": metrics.get(
                        "externalFacadeStrictShortHorizonGateRejects"
                    ),
                    "externalFacadeStrictShortHorizonGateAdmitFocusAgentsMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateAdmitFocusAgentsMean"
                    ),
                    "externalFacadeStrictShortHorizonGateAdmitNearGoalAgentsMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateAdmitNearGoalAgentsMean"
                    ),
                    "externalFacadeStrictShortHorizonGateAdmitContestedAgentsMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateAdmitContestedAgentsMean"
                    ),
                    "externalFacadeStrictShortHorizonGateAdmitClusterCountMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateAdmitClusterCountMean"
                    ),
                    "externalFacadeStrictShortHorizonGateAdmitMaxClusterSizeMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateAdmitMaxClusterSizeMean"
                    ),
                    "externalFacadeStrictShortHorizonGateRejectFocusAgentsMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateRejectFocusAgentsMean"
                    ),
                    "externalFacadeStrictShortHorizonGateRejectNearGoalAgentsMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateRejectNearGoalAgentsMean"
                    ),
                    "externalFacadeStrictShortHorizonGateRejectContestedAgentsMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateRejectContestedAgentsMean"
                    ),
                    "externalFacadeStrictShortHorizonGateRejectClusterCountMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateRejectClusterCountMean"
                    ),
                    "externalFacadeStrictShortHorizonGateRejectMaxClusterSizeMean": metrics.get(
                        "externalFacadeStrictShortHorizonGateRejectMaxClusterSizeMean"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryAttempts": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryAttempts"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryCommits": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryCommits"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryFallbacks": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryFallbacks"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastProfile": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastProfile"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastReason": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastReason"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastFrontierSize": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastFrontierSize"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastSubsetSize": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastSubsetSize"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastHorizon": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastHorizon"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryBaseAcceptedForward": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryBaseAcceptedForward"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryFinalAcceptedForward": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryFinalAcceptedForward"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryChangedAgents": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryChangedAgents"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryChangedSlots": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryChangedSlots"
                    ),
                    "externalFacadeShortHorizonSubsetPrimarySolvedClusters": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimarySolvedClusters"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastBaseAcceptedForward": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastBaseAcceptedForward"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastFinalAcceptedForward": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastFinalAcceptedForward"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastChangedAgents": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastChangedAgents"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastChangedSlots": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastChangedSlots"
                    ),
                    "externalFacadeShortHorizonSubsetPrimaryLastSolvedClusters": metrics.get(
                        "externalFacadeShortHorizonSubsetPrimaryLastSolvedClusters"
                    ),
                    "externalFacadeEpisodeCount": metrics.get(
                        "externalFacadeEpisodeCount"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateCheckCount": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateCheckCount"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateAdmitCount": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateAdmitCount"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateRejectCount": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateRejectCount"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateAdmitProfileMode": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateAdmitProfileMode"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateAdmitFocusAgentsMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateAdmitFocusAgentsMean"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateAdmitNearGoalAgentsMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateAdmitNearGoalAgentsMean"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateAdmitContestedAgentsMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateAdmitContestedAgentsMean"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateAdmitClusterCountMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateAdmitClusterCountMean"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateAdmitMaxClusterSizeMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateAdmitMaxClusterSizeMean"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateRejectProfileMode": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateRejectProfileMode"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateRejectFocusAgentsMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateRejectFocusAgentsMean"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateRejectNearGoalAgentsMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateRejectNearGoalAgentsMean"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateRejectContestedAgentsMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateRejectContestedAgentsMean"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateRejectClusterCountMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateRejectClusterCountMean"
                    ),
                    "externalFacadeEpisodeStrictShortHorizonGateRejectMaxClusterSizeMean": metrics.get(
                        "externalFacadeEpisodeStrictShortHorizonGateRejectMaxClusterSizeMean"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryAttemptCount": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryAttemptCount"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryCommitCount": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryCommitCount"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryFallbackCount": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryFallbackCount"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryProfileMode": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryProfileMode"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryReasonMode": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryReasonMode"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryFrontierSizeMean": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryFrontierSizeMean"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimarySubsetSizeMean": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimarySubsetSizeMean"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryHorizonMean": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryHorizonMean"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryBaseAcceptedForwardMean": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryBaseAcceptedForwardMean"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryFinalAcceptedForwardMean": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryFinalAcceptedForwardMean"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedAgentsMean": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedAgentsMean"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedSlotsMean": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedSlotsMean"
                    ),
                    "externalFacadeEpisodeShortHorizonSubsetPrimarySolvedClustersMean": metrics.get(
                        "externalFacadeEpisodeShortHorizonSubsetPrimarySolvedClustersMean"
                    ),
                    "externalFacadeEpisodeSuccessCount": metrics.get(
                        "externalFacadeEpisodeSuccessCount"
                    ),
                    "externalFacadeEpisodeFallbackCount": metrics.get(
                        "externalFacadeEpisodeFallbackCount"
                    ),
                    "externalFacadeEpisodeSuccessPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeSuccessPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeSuccessPlannerP90Ms": metrics.get(
                        "externalFacadeEpisodeSuccessPlannerP90Ms"
                    ),
                    "externalFacadeEpisodeSuccessPlannerMaxMs": metrics.get(
                        "externalFacadeEpisodeSuccessPlannerMaxMs"
                    ),
                    "externalFacadeEpisodeFallbackPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeFallbackPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeFallbackPlannerP90Ms": metrics.get(
                        "externalFacadeEpisodeFallbackPlannerP90Ms"
                    ),
                    "externalFacadeEpisodeFallbackPlannerMaxMs": metrics.get(
                        "externalFacadeEpisodeFallbackPlannerMaxMs"
                    ),
                    "externalFacadeEpisodeFallbackReasonMode": metrics.get(
                        "externalFacadeEpisodeFallbackReasonMode"
                    ),
                    "externalFacadeEpisodeGoalCloseFallbackCount": metrics.get(
                        "externalFacadeEpisodeGoalCloseFallbackCount"
                    ),
                    "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms": metrics.get(
                        "externalFacadeEpisodeGoalCloseFallbackPlannerP90Ms"
                    ),
                    "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs": metrics.get(
                        "externalFacadeEpisodeGoalCloseFallbackPlannerMaxMs"
                    ),
                    "externalFacadeEpisodeGoalCloseFallbackHorizonMean": metrics.get(
                        "externalFacadeEpisodeGoalCloseFallbackHorizonMean"
                    ),
                    "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare": metrics.get(
                        "externalFacadeEpisodeGoalCloseFallbackShortHorizonShare"
                    ),
                    "externalFacadeEpisodeConflictFallbackCount": metrics.get(
                        "externalFacadeEpisodeConflictFallbackCount"
                    ),
                    "externalFacadeEpisodeConflictFallbackPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeConflictFallbackPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeConflictFallbackPlannerP90Ms": metrics.get(
                        "externalFacadeEpisodeConflictFallbackPlannerP90Ms"
                    ),
                    "externalFacadeEpisodeConflictFallbackPlannerMaxMs": metrics.get(
                        "externalFacadeEpisodeConflictFallbackPlannerMaxMs"
                    ),
                    "externalFacadeEpisodeConflictFallbackHorizonMean": metrics.get(
                        "externalFacadeEpisodeConflictFallbackHorizonMean"
                    ),
                    "externalFacadeEpisodeConflictFallbackShortHorizonShare": metrics.get(
                        "externalFacadeEpisodeConflictFallbackShortHorizonShare"
                    ),
                    "externalFacadeEpisodeOtherFallbackCount": metrics.get(
                        "externalFacadeEpisodeOtherFallbackCount"
                    ),
                    "externalFacadeEpisodeOtherFallbackPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeOtherFallbackPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeOtherFallbackHorizonMean": metrics.get(
                        "externalFacadeEpisodeOtherFallbackHorizonMean"
                    ),
                    "externalFacadeEpisodeOtherExactReasonMode": metrics.get(
                        "externalFacadeEpisodeOtherExactReasonMode"
                    ),
                    "externalFacadeEpisodeRawBlockedFallbackCount": metrics.get(
                        "externalFacadeEpisodeRawBlockedFallbackCount"
                    ),
                    "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeRawBlockedFallbackPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeRawBlockedFallbackHorizonMean": metrics.get(
                        "externalFacadeEpisodeRawBlockedFallbackHorizonMean"
                    ),
                    "externalFacadeEpisodeBlockedFallbackCount": metrics.get(
                        "externalFacadeEpisodeBlockedFallbackCount"
                    ),
                    "externalFacadeEpisodeBlockedFallbackPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeBlockedFallbackPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeBlockedFallbackHorizonMean": metrics.get(
                        "externalFacadeEpisodeBlockedFallbackHorizonMean"
                    ),
                    "externalFacadeEpisodeSparseStep0FallbackCount": metrics.get(
                        "externalFacadeEpisodeSparseStep0FallbackCount"
                    ),
                    "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeSparseStep0FallbackPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeSparseStep0FallbackHorizonMean": metrics.get(
                        "externalFacadeEpisodeSparseStep0FallbackHorizonMean"
                    ),
                    "externalFacadeEpisodeSparseStep0ShadowProbeCount": metrics.get(
                        "externalFacadeEpisodeSparseStep0ShadowProbeCount"
                    ),
                    "externalFacadeEpisodeSparseStep0ShadowSolvedClusters": metrics.get(
                        "externalFacadeEpisodeSparseStep0ShadowSolvedClusters"
                    ),
                    "externalFacadeEpisodeSparseStep0ShadowImprovedClusters": metrics.get(
                        "externalFacadeEpisodeSparseStep0ShadowImprovedClusters"
                    ),
                    "externalFacadeEpisodeSparseStep0ShadowClusterAgents": metrics.get(
                        "externalFacadeEpisodeSparseStep0ShadowClusterAgents"
                    ),
                    "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize": metrics.get(
                        "externalFacadeEpisodeSparseStep0ShadowMaxClusterSize"
                    ),
                    "externalFacadeEpisodeSparseStep0ShadowBaselineActionful": metrics.get(
                        "externalFacadeEpisodeSparseStep0ShadowBaselineActionful"
                    ),
                    "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward": metrics.get(
                        "externalFacadeEpisodeSparseStep0ShadowBaselineAcceptedForward"
                    ),
                    "externalFacadeEpisodeSparseStep0ShadowStep2Actionful": metrics.get(
                        "externalFacadeEpisodeSparseStep0ShadowStep2Actionful"
                    ),
                    "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward": metrics.get(
                        "externalFacadeEpisodeSparseStep0ShadowStep2AcceptedForward"
                    ),
                    "externalFacadeEpisodeDestroyRepairShadowProbeCount": metrics.get(
                        "externalFacadeEpisodeDestroyRepairShadowProbeCount"
                    ),
                    "externalFacadeEpisodeDestroyRepairShadowSolvedClusters": metrics.get(
                        "externalFacadeEpisodeDestroyRepairShadowSolvedClusters"
                    ),
                    "externalFacadeEpisodeDestroyRepairShadowImprovedClusters": metrics.get(
                        "externalFacadeEpisodeDestroyRepairShadowImprovedClusters"
                    ),
                    "externalFacadeEpisodeDestroyRepairShadowClusterAgents": metrics.get(
                        "externalFacadeEpisodeDestroyRepairShadowClusterAgents"
                    ),
                    "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize": metrics.get(
                        "externalFacadeEpisodeDestroyRepairShadowMaxClusterSize"
                    ),
                    "externalFacadeEpisodeDestroyRepairShadowBaselineActionful": metrics.get(
                        "externalFacadeEpisodeDestroyRepairShadowBaselineActionful"
                    ),
                    "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward": metrics.get(
                        "externalFacadeEpisodeDestroyRepairShadowBaselineAcceptedForward"
                    ),
                    "externalFacadeEpisodeDestroyRepairShadowRepairActionful": metrics.get(
                        "externalFacadeEpisodeDestroyRepairShadowRepairActionful"
                    ),
                    "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward": metrics.get(
                        "externalFacadeEpisodeDestroyRepairShadowRepairAcceptedForward"
                    ),
                    "externalFacadeEpisodeBlockedForwardShadowProbeCount": metrics.get(
                        "externalFacadeEpisodeBlockedForwardShadowProbeCount"
                    ),
                    "externalFacadeEpisodeBlockedForwardShadowSolvedClusters": metrics.get(
                        "externalFacadeEpisodeBlockedForwardShadowSolvedClusters"
                    ),
                    "externalFacadeEpisodeBlockedForwardShadowImprovedClusters": metrics.get(
                        "externalFacadeEpisodeBlockedForwardShadowImprovedClusters"
                    ),
                    "externalFacadeEpisodeBlockedForwardShadowClusterAgents": metrics.get(
                        "externalFacadeEpisodeBlockedForwardShadowClusterAgents"
                    ),
                    "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize": metrics.get(
                        "externalFacadeEpisodeBlockedForwardShadowMaxClusterSize"
                    ),
                    "externalFacadeEpisodeBlockedForwardShadowBaselineActionful": metrics.get(
                        "externalFacadeEpisodeBlockedForwardShadowBaselineActionful"
                    ),
                    "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward": metrics.get(
                        "externalFacadeEpisodeBlockedForwardShadowBaselineAcceptedForward"
                    ),
                    "externalFacadeEpisodeBlockedForwardShadowRepairActionful": metrics.get(
                        "externalFacadeEpisodeBlockedForwardShadowRepairActionful"
                    ),
                    "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward": metrics.get(
                        "externalFacadeEpisodeBlockedForwardShadowRepairAcceptedForward"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileCount": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileCount"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileFocusAgents": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileFocusAgents"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileUnresolvedForwardAgents"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileContestedForwardAgents"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileTerminalWaitAgents"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileClusterCount": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileClusterCount"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileMaxClusterSize"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileRepairedClusters"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileImprovedClusters"
                    ),
                    "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetProfileRepairedAgents"
                    ),
                    "externalFacadeEpisodeWindowedSubsetAttemptCount": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetAttemptCount"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitCount": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitCount"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackCount": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackCount"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackReasonMode": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackReasonMode"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitFocusAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitFocusAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitUnresolvedForwardAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitUnresolvedForwardAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitContestedForwardAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitContestedForwardAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitTerminalWaitAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitTerminalWaitAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitClusterCountMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitClusterCountMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitMaxClusterSizeMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitMaxClusterSizeMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitRepairedClustersMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitRepairedClustersMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitImprovedClustersMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitImprovedClustersMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitRepairedAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitRepairedAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitActionfulRatioMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitActionfulRatioMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitAcceptanceRatioMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitAcceptanceRatioMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetCommitBlockedRatioMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetCommitBlockedRatioMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackFocusAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackFocusAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackUnresolvedForwardAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackUnresolvedForwardAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackContestedForwardAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackContestedForwardAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackTerminalWaitAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackTerminalWaitAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackClusterCountMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackClusterCountMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackMaxClusterSizeMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackMaxClusterSizeMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackRepairedClustersMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackRepairedClustersMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackImprovedClustersMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackImprovedClustersMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackRepairedAgentsMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackRepairedAgentsMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackActionfulRatioMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackActionfulRatioMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackAcceptanceRatioMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackAcceptanceRatioMean"
                    ),
                    "externalFacadeEpisodeWindowedSubsetFallbackBlockedRatioMean": metrics.get(
                        "externalFacadeEpisodeWindowedSubsetFallbackBlockedRatioMean"
                    ),
                    "externalFacadeEpisodeLowActionfulFallbackCount": metrics.get(
                        "externalFacadeEpisodeLowActionfulFallbackCount"
                    ),
                    "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeLowActionfulFallbackHorizonMean": metrics.get(
                        "externalFacadeEpisodeLowActionfulFallbackHorizonMean"
                    ),
                    "externalFacadeEpisodeSparseLowActionfulFallbackCount": metrics.get(
                        "externalFacadeEpisodeSparseLowActionfulFallbackCount"
                    ),
                    "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs": metrics.get(
                        "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs"
                    ),
                    "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean": metrics.get(
                        "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean"
                    ),
                    "numEntryTimeouts": metrics.get("numEntryTimeouts"),
                    "numPlannerErrors": metrics.get("numPlannerErrors"),
                    "numScheduleErrors": metrics.get("numScheduleErrors"),
                }
            )
        rows.append(payload)

    fieldnames = [
        "case_id",
        "input_file",
        "simulation_time",
        "note",
        "status",
        "exit_code",
        "timed_out",
        "numTaskFinished",
        "taskFinishedFloor",
        "taskFinishedFloorMargin",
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
        *EXECUTOR_STAGED_FIELDS,
        *HUGE_BOUNDED_FIELDS,
        *CITY_COMPLETION_FIELDS,
        *ASSIGNMENT_CONGESTION_FIELDS,
        *REGION_LIMITED_CANDIDATE_FIELDS,
        "externalFacadeSuccesses",
        "externalFacadeFallbacks",
        "externalFacadeActiveSlots",
        "externalFacadeActionfulSlots",
        "externalFacadeActionfulRatio",
        "externalFacadeRequestedForward",
        "externalFacadeAcceptedForward",
        "externalFacadeBlockedForward",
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
        "externalFacadeWindowedSubsetAttempts",
        "externalFacadeWindowedSubsetCommits",
        "externalFacadeWindowedSubsetFallbacks",
        "externalFacadeLastUsed",
        "externalFacadeLastHorizon",
        "externalFacadeLastProfile",
        "externalFacadeLastReason",
        "externalFacadeStrictShortHorizonGateChecks",
        "externalFacadeStrictShortHorizonGateAdmits",
        "externalFacadeStrictShortHorizonGateRejects",
        "externalFacadeStrictShortHorizonGateAdmitFocusAgentsMean",
        "externalFacadeStrictShortHorizonGateAdmitNearGoalAgentsMean",
        "externalFacadeStrictShortHorizonGateAdmitContestedAgentsMean",
        "externalFacadeStrictShortHorizonGateAdmitClusterCountMean",
        "externalFacadeStrictShortHorizonGateAdmitMaxClusterSizeMean",
        "externalFacadeStrictShortHorizonGateRejectFocusAgentsMean",
        "externalFacadeStrictShortHorizonGateRejectNearGoalAgentsMean",
        "externalFacadeStrictShortHorizonGateRejectContestedAgentsMean",
        "externalFacadeStrictShortHorizonGateRejectClusterCountMean",
        "externalFacadeStrictShortHorizonGateRejectMaxClusterSizeMean",
        "externalFacadeShortHorizonSubsetPrimaryAttempts",
        "externalFacadeShortHorizonSubsetPrimaryCommits",
        "externalFacadeShortHorizonSubsetPrimaryFallbacks",
        "externalFacadeShortHorizonSubsetPrimaryLastProfile",
        "externalFacadeShortHorizonSubsetPrimaryLastReason",
        "externalFacadeShortHorizonSubsetPrimaryLastFrontierSize",
        "externalFacadeShortHorizonSubsetPrimaryLastSubsetSize",
        "externalFacadeShortHorizonSubsetPrimaryLastHorizon",
        "externalFacadeShortHorizonSubsetPrimaryBaseAcceptedForward",
        "externalFacadeShortHorizonSubsetPrimaryFinalAcceptedForward",
        "externalFacadeShortHorizonSubsetPrimaryChangedAgents",
        "externalFacadeShortHorizonSubsetPrimaryChangedSlots",
        "externalFacadeShortHorizonSubsetPrimarySolvedClusters",
        "externalFacadeShortHorizonSubsetPrimaryLastBaseAcceptedForward",
        "externalFacadeShortHorizonSubsetPrimaryLastFinalAcceptedForward",
        "externalFacadeShortHorizonSubsetPrimaryLastChangedAgents",
        "externalFacadeShortHorizonSubsetPrimaryLastChangedSlots",
        "externalFacadeShortHorizonSubsetPrimaryLastSolvedClusters",
        "externalFacadeEpisodeCount",
        "externalFacadeEpisodeStrictShortHorizonGateCheckCount",
        "externalFacadeEpisodeStrictShortHorizonGateAdmitCount",
        "externalFacadeEpisodeStrictShortHorizonGateRejectCount",
        "externalFacadeEpisodeStrictShortHorizonGateAdmitProfileMode",
        "externalFacadeEpisodeStrictShortHorizonGateAdmitFocusAgentsMean",
        "externalFacadeEpisodeStrictShortHorizonGateAdmitNearGoalAgentsMean",
        "externalFacadeEpisodeStrictShortHorizonGateAdmitContestedAgentsMean",
        "externalFacadeEpisodeStrictShortHorizonGateAdmitClusterCountMean",
        "externalFacadeEpisodeStrictShortHorizonGateAdmitMaxClusterSizeMean",
        "externalFacadeEpisodeStrictShortHorizonGateRejectProfileMode",
        "externalFacadeEpisodeStrictShortHorizonGateRejectFocusAgentsMean",
        "externalFacadeEpisodeStrictShortHorizonGateRejectNearGoalAgentsMean",
        "externalFacadeEpisodeStrictShortHorizonGateRejectContestedAgentsMean",
        "externalFacadeEpisodeStrictShortHorizonGateRejectClusterCountMean",
        "externalFacadeEpisodeStrictShortHorizonGateRejectMaxClusterSizeMean",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryAttemptCount",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryCommitCount",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryFallbackCount",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryProfileMode",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryReasonMode",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryFrontierSizeMean",
        "externalFacadeEpisodeShortHorizonSubsetPrimarySubsetSizeMean",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryHorizonMean",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryBaseAcceptedForwardMean",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryFinalAcceptedForwardMean",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedAgentsMean",
        "externalFacadeEpisodeShortHorizonSubsetPrimaryChangedSlotsMean",
        "externalFacadeEpisodeShortHorizonSubsetPrimarySolvedClustersMean",
        "externalFacadeEpisodeSuccessCount",
        "externalFacadeEpisodeFallbackCount",
        "externalFacadeEpisodeSuccessPlannerMeanMs",
        "externalFacadeEpisodeSuccessPlannerP90Ms",
        "externalFacadeEpisodeSuccessPlannerMaxMs",
        "externalFacadeEpisodeFallbackPlannerMeanMs",
        "externalFacadeEpisodeFallbackPlannerP90Ms",
        "externalFacadeEpisodeFallbackPlannerMaxMs",
        "externalFacadeEpisodeFallbackReasonMode",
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
        "externalFacadeEpisodeWindowedSubsetAttemptCount",
        "externalFacadeEpisodeWindowedSubsetCommitCount",
        "externalFacadeEpisodeWindowedSubsetFallbackCount",
        "externalFacadeEpisodeWindowedSubsetFallbackReasonMode",
        "externalFacadeEpisodeWindowedSubsetCommitFocusAgentsMean",
        "externalFacadeEpisodeWindowedSubsetCommitUnresolvedForwardAgentsMean",
        "externalFacadeEpisodeWindowedSubsetCommitContestedForwardAgentsMean",
        "externalFacadeEpisodeWindowedSubsetCommitTerminalWaitAgentsMean",
        "externalFacadeEpisodeWindowedSubsetCommitClusterCountMean",
        "externalFacadeEpisodeWindowedSubsetCommitMaxClusterSizeMean",
        "externalFacadeEpisodeWindowedSubsetCommitRepairedClustersMean",
        "externalFacadeEpisodeWindowedSubsetCommitImprovedClustersMean",
        "externalFacadeEpisodeWindowedSubsetCommitRepairedAgentsMean",
        "externalFacadeEpisodeWindowedSubsetCommitActionfulRatioMean",
        "externalFacadeEpisodeWindowedSubsetCommitAcceptanceRatioMean",
        "externalFacadeEpisodeWindowedSubsetCommitBlockedRatioMean",
        "externalFacadeEpisodeWindowedSubsetFallbackFocusAgentsMean",
        "externalFacadeEpisodeWindowedSubsetFallbackUnresolvedForwardAgentsMean",
        "externalFacadeEpisodeWindowedSubsetFallbackContestedForwardAgentsMean",
        "externalFacadeEpisodeWindowedSubsetFallbackTerminalWaitAgentsMean",
        "externalFacadeEpisodeWindowedSubsetFallbackClusterCountMean",
        "externalFacadeEpisodeWindowedSubsetFallbackMaxClusterSizeMean",
        "externalFacadeEpisodeWindowedSubsetFallbackRepairedClustersMean",
        "externalFacadeEpisodeWindowedSubsetFallbackImprovedClustersMean",
        "externalFacadeEpisodeWindowedSubsetFallbackRepairedAgentsMean",
        "externalFacadeEpisodeWindowedSubsetFallbackActionfulRatioMean",
        "externalFacadeEpisodeWindowedSubsetFallbackAcceptanceRatioMean",
        "externalFacadeEpisodeWindowedSubsetFallbackBlockedRatioMean",
        "externalFacadeEpisodeLowActionfulFallbackCount",
        "externalFacadeEpisodeLowActionfulFallbackPlannerMeanMs",
        "externalFacadeEpisodeLowActionfulFallbackHorizonMean",
        "externalFacadeEpisodeSparseLowActionfulFallbackCount",
        "externalFacadeEpisodeSparseLowActionfulFallbackPlannerMeanMs",
        "externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean",
        "wall_sec",
        "maxrss_kb",
        "peak_rss_kb",
        "memory_limit_gib",
        "memory_limit_kb",
        "memory_exceeded",
        "numEntryTimeouts",
        "numPlannerErrors",
        "numScheduleErrors",
    ]

    with summary_csv.open("w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    md_lines = [
        "# Public Benchmark Summary",
        "",
        f"- Cases file: `{cases_file}`",
        f"- Output root: `{output_root}`",
        "",
        "| Case | Sim Time | Status | numTaskFinished | Planner Episodes | Planner Total (s) | Planner Mean (s) | Planner Max (s) | Fused/Fallback Chunks | Fused/Fallback Launches | Batch Hits | Batch Mean | Batch Max | Facade S/F | Facade Actionful | Facade Blocked FW | Facade Ep S/F | Facade Ep Planner Mean S/F (ms) | Facade Ep Planner P90 S/F (ms) | Facade Ep Planner Max S/F (ms) | Facade Ep Fallback Reason | GoalClose Fallbacks | Conflict Fallbacks | Other Fallbacks | Other Breakdown | Last Facade | Last Horizon | Last Profile | Last Reason | Wall (s) | Peak RSS GiB | Memory Limit GiB | Memory Exceeded | Timeout | Entry Timeouts | Planner Errors | Schedule Errors |",
        "|---|---:|---|---:|---:|---:|---:|---:|---|---|---:|---:|---:|---|---:|---:|---|---|---|---|---|---|---|---|---|---:|---:|---|---|---:|---:|---:|---|---|---:|---:|---:|",
    ]
    for row in rows:
        md_lines.append(
            "| {case_id} | {simulation_time} | {status} | {numTaskFinished} | {plannerEpisodes} | {planner_total} | {planner_mean} | {planner_max} | {fused_chunks}/{fallback_chunks} | {fused_launches}/{fallback_launches} | {batch_hits} | {batch_mean} | {batch_max} | {facade_success}/{facade_fallback} | {facade_actionful} | {facade_blocked} | {facade_ep_counts} | {facade_ep_mean} | {facade_ep_p90} | {facade_ep_max} | {facade_ep_reason} | {goal_close_bucket} | {conflict_bucket} | {other_bucket} | {other_breakdown} | {facade_last_used} | {facade_last_horizon} | {facade_last_profile} | {facade_last_reason} | {wall_sec} | {peak_rss_gib} | {memory_limit_gib} | {memory_exceeded} | {timed_out} | {numEntryTimeouts} | {numPlannerErrors} | {numScheduleErrors} |".format(
                case_id=row["case_id"],
                simulation_time=row["simulation_time"],
                status=row["status"],
                numTaskFinished=fmt_number(row["numTaskFinished"], 0),
                plannerEpisodes=fmt_number(row["plannerEpisodes"], 0),
                planner_total=fmt_number(row["plannerTimeTotalSec"]),
                planner_mean=fmt_number(row["plannerTimeMeanSec"]),
                planner_max=fmt_number(row["plannerTimeMaxSec"]),
                fused_chunks=fmt_number(row["guidedRelaxFusedChunks"], 0),
                fallback_chunks=fmt_number(row["guidedRelaxFallbackChunks"], 0),
                fused_launches=fmt_number(row["guidedRelaxFusedKernelLaunches"], 0),
                fallback_launches=fmt_number(
                    row["guidedRelaxFallbackKernelLaunches"], 0
                ),
                batch_hits=fmt_number(row["guidedRelaxFusedTargetBatchHits"], 0),
                batch_mean=fmt_number(row["guidedRelaxFusedTargetBatchMean"]),
                batch_max=fmt_number(row["guidedRelaxFusedTargetBatchMax"], 0),
                facade_success=fmt_number(row["externalFacadeSuccesses"], 0),
                facade_fallback=fmt_number(row["externalFacadeFallbacks"], 0),
                facade_actionful=fmt_number(row["externalFacadeActionfulRatio"]),
                facade_blocked=fmt_number(row["externalFacadeBlockedForwardRatio"]),
                facade_ep_counts="{}/{}".format(
                    fmt_number(row["externalFacadeEpisodeSuccessCount"], 0),
                    fmt_number(row["externalFacadeEpisodeFallbackCount"], 0),
                ),
                facade_ep_mean="{}/{}".format(
                    fmt_number(row["externalFacadeEpisodeSuccessPlannerMeanMs"]),
                    fmt_number(row["externalFacadeEpisodeFallbackPlannerMeanMs"]),
                ),
                facade_ep_p90="{}/{}".format(
                    fmt_number(row["externalFacadeEpisodeSuccessPlannerP90Ms"]),
                    fmt_number(row["externalFacadeEpisodeFallbackPlannerP90Ms"]),
                ),
                facade_ep_max="{}/{}".format(
                    fmt_number(row["externalFacadeEpisodeSuccessPlannerMaxMs"]),
                    fmt_number(row["externalFacadeEpisodeFallbackPlannerMaxMs"]),
                ),
                facade_ep_reason=row["externalFacadeEpisodeFallbackReasonMode"] or "n/a",
                goal_close_bucket="{count}@{planner}/h{horizon}/short{short}".format(
                    count=fmt_number(row["externalFacadeEpisodeGoalCloseFallbackCount"], 0),
                    planner=fmt_number(
                        row["externalFacadeEpisodeGoalCloseFallbackPlannerMeanMs"]
                    ),
                    horizon=fmt_number(
                        row["externalFacadeEpisodeGoalCloseFallbackHorizonMean"]
                    ),
                    short=fmt_number(
                        row["externalFacadeEpisodeGoalCloseFallbackShortHorizonShare"]
                    ),
                ),
                conflict_bucket="{count}@{planner}/h{horizon}/short{short}".format(
                    count=fmt_number(row["externalFacadeEpisodeConflictFallbackCount"], 0),
                    planner=fmt_number(
                        row["externalFacadeEpisodeConflictFallbackPlannerMeanMs"]
                    ),
                    horizon=fmt_number(
                        row["externalFacadeEpisodeConflictFallbackHorizonMean"]
                    ),
                    short=fmt_number(
                        row["externalFacadeEpisodeConflictFallbackShortHorizonShare"]
                    ),
                ),
                other_bucket="{count}@{planner}/h{horizon}".format(
                    count=fmt_number(row["externalFacadeEpisodeOtherFallbackCount"], 0),
                    planner=fmt_number(
                        row["externalFacadeEpisodeOtherFallbackPlannerMeanMs"]
                    ),
                    horizon=fmt_number(
                        row["externalFacadeEpisodeOtherFallbackHorizonMean"]
                    ),
                ),
                other_breakdown="mode={mode};raw={raw}/h{raw_h};blk={blk}/h{blk_h};s0={s0}/h{s0_h};la={la}/h{la_h};sla={sla}/h{sla_h}".format(
                    mode=row["externalFacadeEpisodeOtherExactReasonMode"] or "n/a",
                    raw=fmt_number(row["externalFacadeEpisodeRawBlockedFallbackCount"], 0),
                    raw_h=fmt_number(
                        row["externalFacadeEpisodeRawBlockedFallbackHorizonMean"]
                    ),
                    blk=fmt_number(row["externalFacadeEpisodeBlockedFallbackCount"], 0),
                    blk_h=fmt_number(
                        row["externalFacadeEpisodeBlockedFallbackHorizonMean"]
                    ),
                    s0=fmt_number(row["externalFacadeEpisodeSparseStep0FallbackCount"], 0),
                    s0_h=fmt_number(
                        row["externalFacadeEpisodeSparseStep0FallbackHorizonMean"]
                    ),
                    la=fmt_number(row["externalFacadeEpisodeLowActionfulFallbackCount"], 0),
                    la_h=fmt_number(
                        row["externalFacadeEpisodeLowActionfulFallbackHorizonMean"]
                    ),
                    sla=fmt_number(
                        row["externalFacadeEpisodeSparseLowActionfulFallbackCount"], 0
                    ),
                    sla_h=fmt_number(
                        row["externalFacadeEpisodeSparseLowActionfulFallbackHorizonMean"]
                    ),
                ),
                facade_last_used=fmt_number(row["externalFacadeLastUsed"], 0),
                facade_last_horizon=fmt_number(row["externalFacadeLastHorizon"], 0),
                facade_last_profile=row["externalFacadeLastProfile"] or "n/a",
                facade_last_reason=row["externalFacadeLastReason"] or "n/a",
                wall_sec=fmt_number(row["wall_sec"]),
                peak_rss_gib=fmt_number(
                    (float(row["peak_rss_kb"]) / 1024.0 / 1024.0)
                    if row["peak_rss_kb"] is not None
                    else None
                ),
                memory_limit_gib=fmt_number(row["memory_limit_gib"]),
                memory_exceeded=(
                    row["memory_exceeded"]
                    if row["memory_exceeded"] is not None
                    else "n/a"
                ),
                timed_out=row["timed_out"] if row["timed_out"] is not None else "n/a",
                numEntryTimeouts=fmt_number(row["numEntryTimeouts"], 0),
                numPlannerErrors=fmt_number(row["numPlannerErrors"], 0),
                numScheduleErrors=fmt_number(row["numScheduleErrors"], 0),
            )
        )

    if args.assert_clean_default:
        md_lines.extend(
            [
                "",
                "## Clean Default Check",
                "",
                "- Required: child process has no unexpected `LORR_*` env and no positive non-rand-400 `guidedRelax*`, numeric `externalFacade*`, non-default scheduler experiment, or non-iron `hugeBoundedPlanner*` activity.",
            ]
        )
        if clean_default_failures:
            md_lines.append("- Result: FAIL")
            md_lines.append("")
            for failure in clean_default_failures:
                md_lines.append(f"- {failure}")
        else:
            md_lines.append("- Result: PASS")

    summary_md.write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    print(summary_md)
    if clean_default_failures:
        print("clean-default assertion failed:", file=sys.stderr)
        for failure in clean_default_failures:
            print(f"  - {failure}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
