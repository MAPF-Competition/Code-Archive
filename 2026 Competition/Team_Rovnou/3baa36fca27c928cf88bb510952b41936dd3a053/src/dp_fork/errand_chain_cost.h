#pragma once
// ============================================================================
// src/dp_fork/errand_chain_cost.h -- ERRAND-CHAIN COST-TO-GO (the v2 that
// errand_lookthrough.h explicitly defers: "Deeper chains ... are v2").
//
// WHY. The guide/FW search and the rollout steer on goal_locations[i].front()
// only, so h==0 the moment an agent reaches its current errand waypoint and
// WAIT ranks first -- the ~9-12% agent-tick "errand turnaround tax". A cost-to-
// go that sums the WHOLE remaining errand chain (front -> next -> ...) is
// strictly positive AT the front target (== the tail cost), so errand+1 stays a
// valued direction instead of parking. It is time-denominated (a sum of
// travel-time legs), which is the correct throughput unit -- distance/congestion
// are means, task completions per unit time are the end.
//
// PURE + oracle-agnostic: the leg cost is a caller-supplied dist_fn(from, to)
// (congestion-aware in the live wiring, plain grid distance in tests), so this
// core has NO dependency on the search/flow/DistOracle machinery and unit-tests
// in isolation. max_hops caps the horizon: 0 == front-only == today's h, so the
// generalization is exact at the boundary.
// ============================================================================

#include <climits>
#include <vector>

namespace DPFork::ErrandChainCost {

// Cost-to-go from `start_cell` through the remaining errand `chain`
// (chain[0] == current front target, chain[1] == next errand, ...):
//   dist(start, g0) + dist(g0, g1) + ... + dist(g_{k-1}, g_k)
// summing at most `max_hops` legs BEYOND the front (max_hops == 0 => only the
// start->front leg). Empty chain => 0.
template <typename DistFn>
inline long long chain_cost_to_go(int start_cell, const std::vector<int>& chain,
                                  DistFn dist_fn, int max_hops = INT_MAX) {
    if (chain.empty()) return 0;
    long long total = dist_fn(start_cell, chain[0]);
    if (max_hops < 0) max_hops = 0;
    const std::size_t last =
        static_cast<std::size_t>(max_hops) < chain.size() - 1
            ? static_cast<std::size_t>(max_hops)
            : chain.size() - 1;
    for (std::size_t k = 0; k < last; ++k) {
        total += dist_fn(chain[k], chain[k + 1]);
    }
    return total;
}

// The horizon-extension term alone: dist(g0, g1) + ... (0 for a chain with < 2
// waypoints). This is the value-to-go that is added AT the front target, i.e.
// what the front-only h drops to zero.
template <typename DistFn>
inline long long chain_tail_cost(const std::vector<int>& chain, DistFn dist_fn,
                                 int max_hops = INT_MAX) {
    if (chain.size() < 2) return 0;
    if (max_hops < 0) max_hops = 0;
    const std::size_t last =
        static_cast<std::size_t>(max_hops) < chain.size() - 1
            ? static_cast<std::size_t>(max_hops)
            : chain.size() - 1;
    long long tail = 0;
    for (std::size_t k = 0; k < last; ++k) {
        tail += dist_fn(chain[k], chain[k + 1]);
    }
    return tail;
}

}  // namespace DPFork::ErrandChainCost
