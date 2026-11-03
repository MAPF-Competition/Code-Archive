#pragma once

// Routing policy for the hybrid task scheduler (src/TaskScheduler.cpp).
//
// Competition evidence (4 submissions, 2026-04): the default scheduler's
// full BFS-distance scan wins on corridor-heavy fulfillment maps — a
// Manhattan TOP-K pre-filter misses optimal tasks behind shelving walls,
// where many tasks tie at similar Manhattan distance and the true BFS
// distance diverges sharply. The custom batch scheduler wins on open maps
// and on tiny corridor mazes, where the candidate pool is small enough
// that the pre-filter is near-exhaustive.
//
// corridor_ratio = (walkable cells with exactly 2 walkable neighbors)
//                  / walkable cells, computed in TaskScheduler::initialize.
//
// Pure logic, no framework dependencies — unit tested standalone by
// tests/scheduler_policy_test.cpp.

#include <cstdlib>
#include <cstring>

namespace SchedulerPolicy {

// Observed ratios: open maps (random/city/game) fall below ~0.35; the local
// fulfillment map (warehouse_long_corridor_large) measures 0.710.
constexpr double kCorridorRatioForDefault = 0.5;

// Tiny corridor labyrinths (maze-32-32-2: ~700 walkable cells) stay on the
// custom scheduler; competition data favored it there and a full scan has
// no advantage when TOP-K already covers most of the pool.
constexpr int kMinWalkableForDefault = 10000;

inline bool use_default_scheduler(double corridor_ratio, int walkable) {
    return corridor_ratio >= kCorridorRatioForDefault &&
           walkable >= kMinWalkableForDefault;
}

// Cap-consistency seal (latent footgun). The per-map agent cap (room=100,
// orz=1200, iron=1600) is honored ONLY on the CUSTOM route — the default
// DefaultPlanner::schedule_plan never reads g_agent_cap. So a CAPPED map
// routed to the DEFAULT scheduler silently drops its cap (the measured room
// +46.75 / orz +7.97% would vanish). The scheduler ANDs this into the route
// decision so cap>0 => CUSTOM, regardless of corridor_ratio/walkable. Today
// every capped map already routes custom (room walkable<10000, orz/iron
// corridor_ratio<0.5), so this is a no-op — it seals the footgun against a
// future capped corridor map or a threshold/ratio drift. `effective_cap` is
// g_agent_cap AFTER the LORR_CAP override (0 = uncapped).
//
// 2026-07-02: takes num_agents so the seal fires only when the cap BITES
// (cap < teamSize). fulfill now ships cap=6000 as a density throttle for
// dense hidden instances (fulfill-B-like; measured +29% @proxy_7500 3000t
// UNDER the custom route this seal selects — LORR_CAP set both g_agent_cap
// and the planner cap in those runs, so the shipped path = the measured
// path). On low-teamSize instances (fulfill-A/C-like, teamSize <= cap) the
// cap parks nobody, and WITHOUT this condition the seal would still flip
// them off the DEFAULT scheduler route — silently undoing the banked
// fulfill DEFAULT-routing win for zero cap benefit. teamSize is
// runtime-visible (env->num_of_agents) = the first per-instance-adaptive
// dispatch.
inline bool cap_requires_custom(int effective_cap, int num_agents) {
    return effective_cap > 0 && effective_cap < num_agents;
}

// Warehouse/sortation A/B probe (LORR_WAREHOUSE_CUSTOM): force only maps that
// the base policy would delegate to DEFAULT back through the CUSTOM scheduler
// so existing global-assign/reassignment hooks can be measured there. Open maps
// and tiny mazes already use CUSTOM, so this probe must be inert for them.
inline bool warehouse_custom_probe_routes_custom(bool enabled,
                                                 double corridor_ratio,
                                                 int walkable) {
    return enabled && use_default_scheduler(corridor_ratio, walkable);
}

inline bool warehouse_custom_probe_enabled() {
    static const bool e = [] {
        const char* p = std::getenv("LORR_WAREHOUSE_CUSTOM");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return e;
}

// BFS warm-up is all-or-nothing. A HeuristicTable's htable is an
// unordered_map<int,int> (~48 bytes per entry with node + bucket overhead),
// so one full-component table costs walkable*48B and warming every root
// costs walkable^2*48B — ~71.7GB on the local fulfill map, which OOM-killed
// the 8g bench container. Partial scan-order warm-up is not a fallback:
// tasks query tables rooted at errand cells, so scan-order roots are mostly
// never used and their memory is wasted. When full coverage does not fit
// the budget we stay fully lazy, exactly how v3.1.0 ran when it won the
// fulfill maps.
constexpr long long kWarmupBytesPerEntryEstimate = 48;
constexpr long long kDefaultWarmupBudgetMb = 2048;

inline bool warmup_covers_all(long long walkable, long long budget_mb) {
    if (walkable <= 0 || budget_mb <= 0) return false;
    const long long full_cost = walkable * walkable * kWarmupBytesPerEntryEstimate;
    return full_cost <= budget_mb * 1024 * 1024;
}

}  // namespace SchedulerPolicy
