#pragma once

// P1 dynamic priority cap (NMS-2024 port, orz lane), gated LORR_DYN_FLEET,
// default OFF => byte-identical planner/scheduler.
//
// The 2024 audit finding this ports: winners ALSO hard-cap the active fleet
// ("cap is a win-path": brc202d uncap 16,362 -> cap 19,451), but select the
// active set DYNAMICALLY every cycle by CLOSEST-TO-COMPLETING -- agents
// about to finish their task keep their slot so completions keep flowing,
// far-from-done agents yield their slot -- while parked agents take a
// weight-0 WAIT stance (yield readily, goal suppressed) and their unopened
// tasks remain stealable (our existing ATPP reassignment provides this).
//
// MECHANISM-LEVEL DISTINCTION from the refuted dyn_cap.h (-3.42% room,
// kept as a documented dead-end): dyn_cap's key was distance-to-nearest-
// FREE-task (assignment-travel minimization), which clustered the working
// set around clustered tasks and clogged the doors ("cost != throughput").
// This key is remaining-distance-to-CURRENT-goal: it optimizes completion
// flow, not assignment travel, and adds the parked-yield behavior dyn_cap
// never had. The tombstone binds the selection KEY, not the cap mechanism
// (docs/MAP_ANALYSIS/room.md, 00_INDEX.md port matrix).
//
// Budget: K = max(map pin, alpha * N), clamped to N. Public orz (N=1800,
// pin 1200, alpha 0.5 -> K=1200) keeps today's active COUNT; the hidden
// large-fleet regime (N~5000-6500 inferred) scales K to ~2500-3250.
//
// Pure seams below (unit-tested in isolation); the integration points are
// planner.cpp (episode-start mask refresh from get_gp_h remaining distance,
// parked goal suppression via the causalPIBT task_override, lowest
// priority band) and TaskScheduler.cpp (skip the static id-prune so
// assignments flow to the whole fleet; parking is the planner's job).

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <numeric>
#include <vector>

namespace DPFork {
namespace DynFleet {

inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_DYN_FLEET");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// LORR_DYN_FLEET_ALPHA: active-fleet fraction (default 0.5 per the 2024
// audit's alpha ~= 0.4-0.5). Parsed once; garbage/nonpositive -> default.
inline double alpha() {
    static const double v = [] {
        const char* p = std::getenv("LORR_DYN_FLEET_ALPHA");
        if (p == nullptr) return 0.5;
        const double a = std::atof(p);
        return (a > 0.0 && a <= 1.0) ? a : 0.5;
    }();
    return v;
}

// K = max(pin_cap, alpha*n), clamped to [0, n]. pin_cap <= 0 means no map
// pin (pure alpha budget).
inline int budget(int n, int pin_cap, double a) {
    if (n <= 0) return 0;
    const int by_alpha = static_cast<int>(a * n);
    const int k = std::max(pin_cap > 0 ? pin_cap : 0, by_alpha);
    return std::min(n, k);
}

// Closest-to-completing selection: agents with goals rank by remaining
// distance ascending; goal-less agents fill leftover slots AFTER all
// goal-holders (they must be able to start new tasks -- starving them would
// stall task starts at steady state). stable ties by id => deterministic.
// active[i] == 1 => agent i keeps its slot this cycle.
inline std::vector<char> select_active(int n, int k,
                                       const std::vector<long long>& remaining,
                                       const std::vector<char>& has_goal) {
    std::vector<char> active(static_cast<std::size_t>(n), 0);
    if (k >= n) {
        std::fill(active.begin(), active.end(), 1);
        return active;
    }
    if (k <= 0) return active;
    // Goal-holders key on remaining distance; goal-less key past any
    // plausible distance, ordered by id (iota order under stable_sort).
    constexpr long long kGoalless = (1LL << 60);
    std::vector<int> order(static_cast<std::size_t>(n));
    std::iota(order.begin(), order.end(), 0);
    auto key = [&](int i) -> long long {
        return has_goal[static_cast<std::size_t>(i)]
                   ? remaining[static_cast<std::size_t>(i)] : kGoalless;
    };
    std::stable_sort(order.begin(), order.end(),
                     [&](int a_, int b_) { return key(a_) < key(b_); });
    for (int r = 0; r < k; ++r) active[static_cast<std::size_t>(order[r])] = 1;
    return active;
}

// --- process-global active mask (planner refreshes, everyone reads) --------
// Refreshed once per planning episode from the planner (which owns the
// remaining-distance oracle); the scheduler and the wait-attribution ledger
// read it. Empty (never refreshed / cleared / gate off) parks NOBODY, so a
// disabled or pre-first-episode state is byte-identical.
namespace detail {
inline std::vector<char>& mask() {
    static std::vector<char> m;
    return m;
}
}  // namespace detail

inline void refresh_active_mask(const std::vector<char>& active) {
    detail::mask() = active;
}

inline void clear_active_mask() { detail::mask().clear(); }

inline bool parked(int agent_id) {
    const std::vector<char>& m = detail::mask();
    if (agent_id < 0 || agent_id >= static_cast<int>(m.size())) return false;
    return m[static_cast<std::size_t>(agent_id)] == 0;
}

}  // namespace DynFleet
}  // namespace DPFork
