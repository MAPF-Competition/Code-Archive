#pragma once
// LORR_DYN_CAP (opt-in, default OFF): DYNAMIC cap membership.
//
// The static cap parks agents by id (id >= cap never get a new task), so the
// SAME agents are idle all run, even when an idle one sits right next to a fresh
// task while an active one is 26 cells away (measured on room: median assigned
// agent->task 28.8 vs nearest idle->task 7.2). This selects the cap working-set
// by NEED instead of id: keep the `cap` agents nearest to a free task (agents
// already mid-task forced in), park the worst-positioned. The active COUNT stays
// `cap`, so the congestion ceiling is unchanged -- only WHICH agents are active.
//
// Pure + deterministic (stable order) so it is unit-testable in isolation; the
// TaskScheduler feeds per-agent distance-to-nearest-free-task and a working flag.
//
// ⚠️ MEASURED REFUTED 2026-06-27 (room A/B, 6 seeds, --local, build/lifelong):
// LORR_DYN_CAP=on = -3.42% tasks (mean 340.8 -> 329.2, B wins only 1/6 seeds).
// It ENGAGES (A != B every seed) but is net-negative -- the SAME congestion
// tradeoff that sank LORR_GLOBAL_ASSIGN (-12% room): minimizing assignment
// travel clusters the working-set near the (clustered) tasks and REDUCES the
// spatial spread that keeps the 1-wide doors flowing. The measured "78% travel
// slack / 82% of tasks have a closer idle agent" was a TRAP: a density artifact
// (50 scattered idle agents => one is always ~7 cells from any task) plus the
// cost != throughput law. Kept env-gated DEFAULT OFF as a documented dead-end so
// the dynamic-cap idea is not re-attempted; the scheduler is at its ceiling, the
// only lever is FLOW (per-map guidance/cap), never assignment efficiency.
#include <algorithm>
#include <cstdint>
#include <numeric>
#include <vector>

namespace DPFork {
namespace DynCap {

// capped[i] == 1  => PARK agent i (do not assign it a new task this round).
//   n                       number of agents
//   cap                     active budget (0 or >=n => uncapped, all active)
//   dist_to_nearest_task[i] BFS/Manhattan dist from agent i to its nearest free
//                           task pickup; a sentinel (e.g. INT64_MAX) if none.
//   is_working[i]           agent already has an opened/in-progress task (must
//                           stay active -- an opened task cannot be dropped).
inline std::vector<char> select_capped(int n, int cap,
                                       const std::vector<long long>& dist_to_nearest_task,
                                       const std::vector<char>& is_working) {
    std::vector<char> capped(n, 0);
    if (cap <= 0 || cap >= n) return capped;  // uncapped: nobody parked

    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    // Rank: working agents first (key -1), then by distance ascending. stable_sort
    // keeps ties in id order -> fully deterministic (matches the static-cap
    // determinism the evaluation relies on).
    auto key = [&](int i) -> long long {
        return is_working[i] ? -1LL : dist_to_nearest_task[i];
    };
    std::stable_sort(order.begin(), order.end(),
                     [&](int a, int b) { return key(a) < key(b); });
    for (int k = cap; k < n; ++k) capped[order[k]] = 1;  // park the worst-positioned
    return capped;
}

}  // namespace DynCap
}  // namespace DPFork
