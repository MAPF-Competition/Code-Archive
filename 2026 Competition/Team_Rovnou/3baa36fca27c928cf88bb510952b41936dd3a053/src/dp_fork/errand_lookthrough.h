#pragma once
// ============================================================================
// src/dp_fork/errand_lookthrough.h -- ERRAND LOOK-THROUGH steer
// (docs/ERRAND_LOOKTHROUGH_PLAN.md).
//
// THE TAX. env->goal_locations[i] holds the FULL remaining errand chain, but
// the planner steers on the front() waypoint only (planner.cpp: trajLNS.tasks[i]
// = goal_locations[i].front()). When an agent REACHES a waypoint mid-block, it
// keeps waiting (h==0 at the reached cell ranks W first) until the next episode
// discovers the next errand (~10t cadence) + rebuilds a guide path (~10t commit
// lag) -- ~21 dead ticks per reach, ~9-12% of all agent-ticks (memory:
// project_errand_turnaround_tax).
//
// THE LEVER. During the multi-step rollout, when an agent rolls onto its front
// target AND a next errand exists, latch a per-rollout override so the REMAINING
// rollout steps steer toward the next errand instead of parking. This is a
// per-rollout overlay: the shared trajLNS.tasks is NEVER mutated (dist_seal
// contract), so racing rollouts stay independent (each RolloutCtx owns its
// task_override) and the OFF path passes nullptr = byte-identical.
//
// v1 SCOPE: single-level (one hop past the reached waypoint -- the 95%-value
// leg). Deeper chains, guide chaining, and the EPIBT path are v2/out-of-scope.
// ============================================================================

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace DPFork::ErrandLookthrough {

struct TaskChainSnapshot {
    int remaining = 0;
    int next_cell = -1;
};

// Copy the only task-chain fields a rollout needs at the planning boundary.
// Candidate workers must never revisit SharedEnvironment::task_pool: the
// simulator can advance it concurrently while the asynchronous planner is
// still evaluating this window.
inline std::vector<TaskChainSnapshot> snapshot_task_chains(
        const std::vector<std::vector<int>>& chains) {
    std::vector<TaskChainSnapshot> snapshot(chains.size());
    for (std::size_t agent = 0; agent < chains.size(); ++agent) {
        const std::vector<int>& chain = chains[agent];
        snapshot[agent] = {
            static_cast<int>(chain.size()),
            chain.size() > 1 ? chain[1] : -1};
    }
    return snapshot;
}

// LORR_ERRAND_LOOKTHROUGH gate. Cached (route_eff / door_detour pattern): the
// per-rollout-step passthrough decision + the arrival scan consult it, so keep
// the getenv off the hot path. Default OFF -> planner passes nullptr
// task_override to causalPIBT and skips the arrival scan = byte-identical.
inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_ERRAND_LOOKTHROUGH");
        return p != nullptr && (std::strcmp(p, "on") == 0 ||
                                std::strcmp(p, "1") == 0);
    }();
    return v;
}

// PURE arrival decision (single-level look-through, v1). Given an agent that
// just rolled to `rolled_loc`, its CURRENT front target `current_task`, the
// override already latched this rollout (`existing_override`, -1 = none), the
// count of remaining errand waypoints `num_goals`, and the NEXT errand cell
// `next_errand_cell`, return the override cell to steer toward:
//   * an already-latched override sticks (fires ONCE per rollout -- the deeper
//     chain is v2),
//   * fire only when the agent actually reached the front target AND a next
//     errand exists (>= 2 waypoints remain),
//   * otherwise -1 (no override; steer stays on the front target).
inline int next_override_target(int rolled_loc, int current_task,
                                int existing_override, int num_goals,
                                int next_errand_cell) {
    if (existing_override >= 0) return existing_override;
    if (num_goals < 2) return -1;
    if (rolled_loc != current_task) return -1;
    return next_errand_cell;
}

// Diagnostic fire-counter (LORR_ERRAND_LOOKTHROUGH probe). Counts FRESH latches
// (existing < 0 -> new override) in the executor-bound/live rollout. Candidate
// workers keep the steering behavior but disable these process-global counters,
// avoiding both speculative overcount and cross-thread writes. Emitted through
// the Simulator 50-tick hook (the binary _exit(0)s, skipping destructors).
inline long long& fire_count() {
    static long long c = 0;
    return c;
}
inline long long& scan_count() {  // agent-steps scanned by the detector
    static long long c = 0;
    return c;
}
inline long long& at_goal_count() {  // rolled onto front goal (any errand count)
    static long long c = 0;
    return c;
}
inline long long& multi_at_goal_count() {  // ...and a next errand existed
    static long long c = 0;
    return c;
}

inline void emit_fires(std::FILE* out, int tick) {
    if (!enabled()) return;
    std::fprintf(out,
                 "[ERRAND_LT] tick=%d scans=%lld at_goal=%lld "
                 "at_goal_multi=%lld fresh_latches=%lld\n",
                 tick, scan_count(), at_goal_count(), multi_at_goal_count(),
                 fire_count());
}

}  // namespace DPFork::ErrandLookthrough
