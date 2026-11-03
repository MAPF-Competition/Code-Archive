#pragma once
// ============================================================================
// src/dp_fork/sched_cold_probe.h -- DEFAULT-path scheduler cold-BFS probe.
//
// THE QUESTION. On fulfill the scheduler is a DELEGATION: TaskScheduler::plan
// hands the v3.1.0 half-budget (time_limit/2) to DefaultPlanner::schedule_plan
// and LORR_PROF measured avg 80.9ms / p95 490ms -- pegged at that cap. Two
// candidate eaters, with DIFFERENT fixes:
//   (a) cold get_h roots: every errand cell whose HeuristicTable has not been
//       built yet pays an incremental BFS inside the scan (heuristics.cpp:105
//       miss test). Fix = warm-up / prefetch
//       (project_fulfill_full_warmup_is_affordable: full build is 159s / 8.8%
//       of the preprocess budget; the skip was a MEMORY gate, never time).
//   (b) the O(free_agents x free_tasks x legs) scan itself. Fix = assignment
//       algorithm (GlobalAssign / mincost), not tables.
// LORR_WARMUP_MB can already A/B (a) end-to-end, but a COMPLETE warm-up also
// flips g_precomputed and with it the chain-tail currency, so its timing
// delta is CONFOUNDED with an assignment change. This probe is read-only and
// unconfounded: per window it logs the cold-root count NEXT TO the wall time,
// so the across-window correlation attributes p95 to (a) or (b) while the
// engine's decisions stay byte-identical.
//
// READ-ONLY GUARANTEES. The cold test must replicate get_h's own miss test
// using find() ONLY -- operator[] on global_heuristictable would
// default-construct a table and CHANGE the thing being measured. This header
// therefore never touches the table itself: the caller passes a predicate,
// and RootAccumulator promises to consult it exactly once per DISTINCT root
// (pinned by tests/sched_cold_probe_test.cpp t3).
//
// ENGAGEMENT. Gate is LORR_SCHED_COLD_LOG=on|1, default OFF (one static bool
// test per plan() call, no allocation, no output). A [Knobs]-style banner
// cannot witness this gate (feedback_assert_engagement_not_env); the
// [SCHED_COLD] lines themselves are the witness -- one line per scheduler
// window, printed even when the pools are empty, so a silent run is
// distinguishable from a disabled one.
//
// This node reports, it does not steer. Nothing here assigns, inserts, or
// erases.
// ============================================================================

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <unordered_set>
#include <vector>

namespace DefaultPlanner {
// Defined at namespace scope in default_planner/scheduler.cpp (external
// linkage, no header declares them). The DEFAULT path keeps its free pools
// THERE, not in TaskScheduler's members, so the probe must read these to see
// the pool schedule_plan will actually scan. Read-only use.
extern std::unordered_set<int> free_agents;
extern std::unordered_set<int> free_tasks;
}  // namespace DefaultPlanner

namespace DPFork {
namespace SchedColdProbe {

// Pure gate-value parser, split from enabled() so the exact-match convention
// is testable without setenv races.
inline bool enabled_value(const char* v) {
    return v != nullptr &&
           (std::strcmp(v, "on") == 0 || std::strcmp(v, "1") == 0);
}

// The ONE gate. Static-cached: the answer cannot change inside a run.
inline bool enabled() {
    static const bool e = enabled_value(std::getenv("LORR_SCHED_COLD_LOG"));
    return e;
}

struct RootStats {
    int roots_total = 0;
    int roots_cold = 0;
};

// Accumulates DISTINCT errand roots across tasks and classifies each root
// exactly once via the caller's predicate. The predicate is the probe's only
// window into the heuristic table; consulting it once per distinct root keeps
// the count honest (a shared pickup cell is one table, not N) and keeps the
// probe's footprint on the measured structure minimal.
class RootAccumulator {
 public:
    template <class ColdPred>
    void add(const std::vector<int>& errand_locs, ColdPred is_cold) {
        for (int root : errand_locs) {
            if (!seen_.insert(root).second) continue;
            ++stats_.roots_total;
            if (is_cold(root)) ++stats_.roots_cold;
        }
    }

    const RootStats& stats() const { return stats_; }

 private:
    std::unordered_set<int> seen_;
    RootStats stats_;
};

// One line per scheduler window. Fixed key order; wall in ms to 3 decimals.
// assigned is derived (pool_ag - left_ag) and clamps at zero: the probe does
// not see WHY a pool shrank, only that it did, and a negative count would be
// a lie with a minus sign.
inline std::string format_line(int tick, std::size_t pool_ag,
                               std::size_t pool_tk, std::size_t left_ag,
                               double wall_ms, const RootStats& stats) {
    const std::size_t assigned = pool_ag >= left_ag ? pool_ag - left_ag : 0;
    char buf[192];
    std::snprintf(buf, sizeof(buf),
                  "[SCHED_COLD] tick=%d wall_ms=%.3f pool_ag=%zu pool_tk=%zu "
                  "assigned=%zu left_ag=%zu roots=%d cold=%d",
                  tick, wall_ms, pool_ag, pool_tk, assigned, left_ag,
                  stats.roots_total, stats.roots_cold);
    return std::string(buf);
}

}  // namespace SchedColdProbe
}  // namespace DPFork
