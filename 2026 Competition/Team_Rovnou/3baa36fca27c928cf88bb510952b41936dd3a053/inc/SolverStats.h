#pragma once
// Mechanism counters for solver-internal events ("did feature X actually
// fire, how often, and why was it rejected?"). Outcome metrics (tasks) say
// WHETHER a change helped; these say WHY — required to attribute
// interaction effects between features (e.g. the full-stack regression at
// high delay while I3-alone gains).
//
// Best-practice contract (same as TickDump):
//   - Compile-time gated by ENABLE_TICK_DUMP: the submission build carries
//     ZERO cost (no-op inline, calls optimized out; no branch, no atomics).
//   - Enabled builds pay one relaxed atomic add per event and one buffered
//     fwrite per tick on the TickDump stream.
//   - Stream record: {"_ss":1,"v":7,"t":<tick>,"c":[c0,c1,...]} with the
//     counter order pinned by kNames below. Counters are CUMULATIVE
//     (monotonic); consumers diff adjacent records. Bump "v" when kNames
//     changes.

#ifndef ENABLE_TICK_DUMP
#define ENABLE_TICK_DUMP 0
#endif

namespace SolverStats {

enum Counter {
    kBypassFired = 0,      // mcp TPG order swap executed
    kBypassRejected,       // bypass candidate rejected (occupied/mixed queue)
    kFrozenSimAgents,      // agents modeled frozen in process_new_plan window sim
    kPredictResync,        // predicted_states resynced from system_states
    kPlanTailTruncated,    // stale plan truncated at wall-walking FW
    kSchedFrozenSkips,     // scheduler skipped assignment to long-frozen agent
    kReassignSwaps,        // ATPP Hungarian swaps applied
    kFwPasses,             // frank_wolfe full passes completed
    kFwPathsChanged,       // FW replans that changed a trajectory
    kFwCapExits,           // FW loops ended by convergence cap
    kGuideInvalidations,   // guide paths invalidated by frozen intersection
    kAstarNoPath,          // graceful astar no-path failures
    kPibtFrozenHolds,      // PIBT non-pushable frozen short-circuits
    kPibtPushFails,        // causalPIBT returned false to a pusher
    kRestartsRun,          // restart-racing rollouts completed and scored
    kRestartsImproved,     // restart rollouts that beat the incumbent block
    kStallTicks,           // aggregate of congestion/freeze/overrun agent-ticks
    kCongestionStallTicks, // pending-FW agent stopped by executor while live
    kExogenousFreezeTicks, // framework delay forced an agent to wait this tick
    kExecutorOverrunWaitTicks, // all-wait agent-ticks from executor overtime
    kEmptyQueueStopTicks,  // !delayed agent with empty staged queue (idle/unassigned/awaiting plan): fleet-utilization / supply-starvation signal, NOT congestion
    kPlannedForwardTicks,  // planner/intended forward ticks, for straightness
    kPlannedTurnTicks,     // planner/intended CR+CCR ticks, for turn/F ratio
    kPlannedWaitTicks,     // planner/intended W/NA ticks
    kActualForwardTicks,   // executed FW ticks after delay/safety gating
    kActualTurnTicks,      // executed CR+CCR ticks after delay/safety gating
    kActualWaitTicks,      // executed W/NA ticks after delay/safety gating
    kSafetyBlockedTicks,   // live pending-FW agent stopped by executor safety
    kAdgBlockedTicks,      // pending-FW dependency/ADG/TPG block ticks
    kDelayBlockedTicks,    // exogenous delay agent-ticks
    kGuidePathsRequired,   // guide paths requested this cycle
    kGuidePathsProcessed,  // guide paths rebuilt before guide deadline
    kCandidateOpsGenerated, // EPIBT valid operation candidates generated
    kCandidateOpsAccepted,  // EPIBT operation candidates adopted
    kCandidateOpsRejected,  // EPIBT candidates skipped/rolled back/failed
    kCandidateScoreBefore,  // raw h before adopted EPIBT operation
    kCandidateScoreAfter,   // raw h after adopted EPIBT operation
    kCandidateScoreGain,    // positive raw-h reduction from adopted op
    kCandidateTurnPenalty,  // straight-op penalty mass on generated ops
    kCandidateFlowPenalty,  // flow-op penalty mass on generated ops
    kLnsCandidates,         // WinnerLns destroy-repair iterations attempted
    kLnsAccepted,           // WinnerLns iterations accepted
    kLnsRejected,           // WinnerLns iterations rejected/reverted
    kLnsCostGain,           // positive objective reduction on accepted moves
    kPibtCandidatesGenerated, // vanilla PIBT successor cells generated
    kPibtCandidatesTried,     // vanilla PIBT successor cells tested after rank
    kPibtCandidatesSelected,  // vanilla PIBT successors finally committed
    kPibtSelectedRankSum,     // 1-based selected rank sum after sorting
    kPibtSelectedHGap,        // selected h - best h, explains forced worse pick
    kCount
};

inline const char* const kNames[kCount] = {
    "bypass_fired", "bypass_rejected", "frozen_sim_agents", "predict_resync",
    "plan_tail_truncated", "sched_frozen_skips", "reassign_swaps",
    "fw_passes", "fw_paths_changed", "fw_cap_exits", "guide_invalidations",
    "astar_no_path", "pibt_frozen_holds", "pibt_push_fails",
    "restarts_run", "restarts_improved", "stall_ticks",
    "congestion_stall_ticks", "exogenous_freeze_ticks",
    "executor_overrun_wait_ticks", "empty_queue_stop_ticks",
    "planned_forward_ticks", "planned_turn_ticks", "planned_wait_ticks",
    "actual_forward_ticks", "actual_turn_ticks", "actual_wait_ticks",
    "safety_blocked_ticks", "adg_blocked_ticks", "delay_blocked_ticks",
    "guide_paths_required", "guide_paths_processed",
    "candidate_ops_generated", "candidate_ops_accepted",
    "candidate_ops_rejected", "candidate_score_before",
    "candidate_score_after", "candidate_score_gain",
    "candidate_turn_penalty", "candidate_flow_penalty",
    "lns_candidates", "lns_accepted", "lns_rejected", "lns_cost_gain",
    "pibt_candidates_generated", "pibt_candidates_tried",
    "pibt_candidates_selected", "pibt_selected_rank_sum",
    "pibt_selected_h_gap",
};

}  // namespace SolverStats

#if ENABLE_TICK_DUMP

#include <atomic>
#include <cstdio>
#include <string>

namespace SolverStats {

inline std::atomic<long long>& slot(int id) {
    static std::atomic<long long> counters[kCount] = {};
    return counters[id];
}

inline void inc(Counter id, long long n = 1) {
    slot(id).fetch_add(n, std::memory_order_relaxed);
}

// Emit one cumulative NDJSON record onto the given stream (the TickDump
// stream; called right after TickDump::emit each tick).
inline void emit(int tick, FILE* out) {
    static thread_local std::string buf;
    buf.clear();
    char tmp[64];
    int m = snprintf(tmp, sizeof tmp, "{\"_ss\":1,\"v\":7,\"t\":%d,\"c\":[", tick);
    buf.append(tmp, m);
    for (int i = 0; i < kCount; ++i) {
        if (i > 0) buf.push_back(',');
        m = snprintf(tmp, sizeof tmp, "%lld",
                     slot(static_cast<Counter>(i)).load(std::memory_order_relaxed));
        buf.append(tmp, m);
    }
    buf += "]}\n";
    fwrite(buf.data(), 1, buf.size(), out);
}

}  // namespace SolverStats

#else  // ENABLE_TICK_DUMP == 0: zero-cost no-ops, calls optimized out.

namespace SolverStats {
inline void inc(Counter, long long = 1) {}
inline void emit(int, void*) {}
}  // namespace SolverStats

#endif  // ENABLE_TICK_DUMP
