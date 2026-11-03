#pragma once

// ATPP-style lag-triggered local reassignment (Kumagai & Okumura,
// arXiv:2605.07744), adapted to the lifelong setting: the paper's MAPF
// path-cost feedback is replaced by realized lag — how far an agent has
// fallen behind the makespan estimate recorded when its task was assigned.
// Each scheduling step the worst laggers and a small pool of nearby free
// tasks are re-matched with a local Hungarian solve; swaps are applied only
// when the total estimated cost strictly improves (hysteresis), because a
// goal change forces a guide-path rebuild in the planner.
//
// The framework permits reassignment until a task is opened
// (TaskManager.cpp: locked only once idx_next_loc > 0).
//
// Pure logic, no framework dependencies — unit tested standalone by
// tests/reassignment_test.cpp.

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace Reassignment {

// ---- EVERY-STEP STEALING (LORR_STEAL_ALL, opt-in default OFF — R3) ----
// 2024 Code-Archive audit (Team NMS): re-optimize ALL not-yet-started tasks
// every step, instead of only the worst lag>=kMinLag laggers our ATPP path
// considers. An agent whose task has idx_next_loc==0 has not reached its
// pickup, so the framework still permits reassignment (TaskManager.cpp). When
// the knob is on, EVERY such agent is a reassignment candidate each step and
// the global re-match runs over the full not-started set — the steal-all
// regime — rather than the lag-thresholded subset. The ATPP lag path stays
// the default (the knob is unset in evaluation). THE single gate (R2/R5: env
// on/1 -> true, off/0 / unset -> false; read once per process).
inline bool steal_all_enabled() {
    static const bool e = [] {
        const char* p = std::getenv("LORR_STEAL_ALL");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return e;
}

// At most this many lagging agents enter one local re-match.
constexpr int kMaxLaggers = 10;
// Steal-all widens the re-match window: ALL not-started agents are candidates,
// so the per-round cap that bounds the Hungarian must grow too (kMaxLaggers=10
// would silently drop most of the not-started set and defeat the mechanism).
// The Hungarian is O(rows^3); 64 rows keeps a worst-case solve well inside the
// scheduler budget while covering the steady-state not-started population.
constexpr int kMaxStealAll = 64;
// Minimum realized lag (in timesteps) before an agent is reconsidered.
constexpr long long kMinLag = 8;
// Free-task candidates added per lagger (Manhattan pre-rank).
constexpr int kCandidatesPerLagger = 5;
// Agents this close to pickup are about to open the task — never swap them
// (a swap proposal racing the open is silently nulled by the validator).
constexpr long long kMinPickupDistForSwap = 6;
// Total estimated-cost improvement required before applying swaps.
constexpr long long kMinTotalGain = 8;

struct LagEntry {
    int agent;
    long long lag;
};

inline long long compute_lag(int now, int t_assign, long long h0,
                             long long remaining) {
    return static_cast<long long>(now - t_assign) + remaining - h0;
}

inline std::vector<LagEntry> select_laggers(std::vector<LagEntry> entries,
                                            int max_count, long long min_lag) {
    std::vector<LagEntry> out;
    out.reserve(entries.size());
    for (const auto& e : entries) {
        if (e.lag >= min_lag) out.push_back(e);
    }
    std::sort(out.begin(), out.end(), [](const LagEntry& a, const LagEntry& b) {
        if (a.lag != b.lag) return a.lag > b.lag;
        return a.agent < b.agent;
    });
    if (static_cast<int>(out.size()) > max_count) out.resize(max_count);
    return out;
}

// EVERY-STEP STEALING selection (LORR_STEAL_ALL): take EVERY candidate
// regardless of lag (no min_lag floor — every not-started agent is eligible),
// ranked by lag descending so the most-behind agents win the matrix slots when
// the population exceeds max_count, ties broken by agent id for determinism
// (R5). Compare select_laggers, which keeps only lag>=min_lag. The caller
// passes the not-started set as entries (its `lag` is still the realized lag,
// used purely to rank which agents enter the bounded re-match).
inline std::vector<LagEntry> select_steal_all(std::vector<LagEntry> entries,
                                              int max_count) {
    std::sort(entries.begin(), entries.end(),
              [](const LagEntry& a, const LagEntry& b) {
                  if (a.lag != b.lag) return a.lag > b.lag;
                  return a.agent < b.agent;
              });
    if (static_cast<int>(entries.size()) > max_count) entries.resize(max_count);
    return entries;
}

// Hungarian algorithm with row/column potentials, minimization.
// Requires rows <= cols and non-negative costs. Returns row -> col.
inline std::vector<int> hungarian(
    const std::vector<std::vector<long long>>& cost) {
    const int n = static_cast<int>(cost.size());
    if (n == 0) return {};
    const int m = static_cast<int>(cost[0].size());
    const long long kInf = (1LL << 60);

    std::vector<long long> u(n + 1, 0), v(m + 1, 0);
    std::vector<int> p(m + 1, 0), way(m + 1, 0);
    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<long long> minv(m + 1, kInf);
        std::vector<char> used(m + 1, 0);
        do {
            used[j0] = 1;
            const int i0 = p[j0];
            int j1 = -1;
            long long delta = kInf;
            for (int j = 1; j <= m; ++j) {
                if (used[j]) continue;
                const long long cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                if (cur < minv[j]) {
                    minv[j] = cur;
                    way[j] = j0;
                }
                if (minv[j] < delta) {
                    delta = minv[j];
                    j1 = j;
                }
            }
            for (int j = 0; j <= m; ++j) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        } while (p[j0] != 0);
        do {
            const int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0);
    }

    std::vector<int> row_to_col(n, -1);
    for (int j = 1; j <= m; ++j) {
        if (p[j] > 0) row_to_col[p[j] - 1] = j - 1;
    }
    return row_to_col;
}

}  // namespace Reassignment
