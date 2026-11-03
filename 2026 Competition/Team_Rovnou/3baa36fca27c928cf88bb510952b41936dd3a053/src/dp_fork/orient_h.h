#pragma once

// OrientH: orientation-aware exact heuristic — the LoRR24 winner's
// HeuristicMatrix (Team No Man's Sky, Solution/Objects/Environment/
// heuristic_matrix.cpp:33-57) adapted to our solver.
//
// Why (measured): rotation waste 0.42 vs the winner's 0.25 rot/cell and
// the p=8 soft-penalty regime flip showed that lane/rotation costs must
// live INSIDE the h the rankers consult — not as edge nudges on guide
// paths. Cell-BFS h (DistOracle) is blind to both.
//
// Design:
//  - Per-goal table over (pos, dir) nodes (4x walkable states), built
//    lazily by a backward multi-source Dijkstra seeded at {(goal, d)}
//    over REVERSED edges: forward edges are
//      (c, d) --move--> (c + moves[d], d)   cost = lane weight of (c, d)
//      (c, d) --rot--->  (c, d +/- 1 mod 4)  cost 1 (CR / CCR)
//    so h(loc, dir, goal) = exact cost-to-go including rotations.
//  - Move cost is 1, or LaneField::weight(from, dir) when lane_field.h
//    is present and its LORR_LANES gate is on (one-way lane weights the
//    way the winner's GraphGuidance feeds its HeuristicMatrix). Tests
//    inject a mock via set_lane_weight().
//  - Tables are uint16 over 4x walkable (orz 0.77MB/goal, warehouse
//    0.28MB, iron 13.8MB/goal), LRU-bounded by LORR_ORIENT_MB (default
//    1024MB). h(loc, dir, goal) is O(1) after the table build.
//  - Build gating mirrors DistOracle::goal_table: above
//    kBuildWalkableLimit walkable cells a build costs ~8x a cell BFS
//    (4x nodes + heap) and never amortizes at iron scale (~1.7M
//    walkable), so we never build on demand there; cached tables are
//    still served. Whenever a table is unavailable (gate off, over the
//    limit, wall/unreachable endpoints) h() falls back to the existing
//    chain: DistOracle::dist -> ALT -> Manhattan.
//  - Walkable-index remap is shared from DistOracle::st() when its
//    state matches this map; otherwise built locally.
//
// Gate: LORR_ORIENT=on/1 (opt-in, default OFF per house rule R3). The gate
// owns whole-route oriented guide search. Direct PIBT/EPIBT ranking is retired:
// it changed local successor order independently of the supplied guide and made
// the mechanism impossible to evaluate in isolation.
// Knob registration (R2): bench.sh -e passthrough, verify_knobs.py
// KNOB_MAP, and the [Knobs] banner in src/TaskScheduler.cpp call
// enabled() — THE single real gate — directly.
// Determinism (R5): fixed neighbor relaxation order, heap ties broken
// by node id, no RNG. Single-threaded use only (worker thread), the
// executor never calls this (R4).
//
// Init contract: consumers call init(env) once from their initialize
// path when enabled() (same lazy pattern as DistOracle::init in
// src/dp_fork/planner.cpp); h() degrades to the fallback chain until
// then. Solver-owned file: legal in combined track via dp_fork.

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <list>
#include <queue>
#include <unordered_map>
#include <utility>
#include <vector>

#include "SharedEnv.h"
#include "dist_oracle.h"

#if defined(__has_include)
#if __has_include("lane_field.h")
#include "lane_field.h"
#define LORR_ORIENT_HAS_LANE_FIELD 1
#endif
#endif

namespace DPFork {
namespace OrientH {

constexpr uint16_t kUnreach = 0xFFFF;

// Mirrors DistOracle::kExactTableWalkableLimit rationale: above this a
// per-goal build (Dijkstra over 4x walkable nodes, ~8x a cell BFS) costs
// more than the searches it serves, and iron-scale goals (~1.7M walkable,
// 13.8MB/goal) never amortize. orz (96.6k) and warehouse stay inside.
constexpr int kBuildWalkableLimit = 300000;

// Full guide-path state expansion is deliberately narrower than table use.
// The four small-map classes are <=20k walkable cells; bos/fulfill/orz/iron
// stay on the legacy cell search even when LORR_ORIENT is enabled for PIBT h.
constexpr int kGuideSearchWalkableLimit = 20000;

// Test-injectable lane weight: cost of one forward step FROM cell `from`
// heading in direction `dir` (0=E +1, 1=S +cols, 2=W -1, 3=N -cols —
// ActionModel.h moves[] order). Production resolves LaneField instead.
using LaneWeightFn = int (*)(int from, int dir);

struct State {
    int rows = 0, cols = 0, cells = 0, walkable = 0;
    // Remap shared from DistOracle when possible (pointers stay valid:
    // both States are program-lifetime singletons), else own_* below.
    const std::vector<int32_t>* widx = nullptr;   // cell -> walkable idx
    const std::vector<int32_t>* wcell = nullptr;  // walkable idx -> cell
    std::vector<int32_t> own_widx, own_wcell;
    // goal cell -> flat uint16 table indexed [widx*4 + dir].
    std::unordered_map<int, std::vector<uint16_t>> tables;
    std::list<int> lru;                   // goal cells, most-recent front
    std::unordered_map<int, std::list<int>::iterator> lru_pos;
    size_t budget_tables = 0;             // max cached goal tables
    bool ready = false;
    LaneWeightFn lane_override = nullptr;  // tests only
};

inline State& st() { static State s; return s; }

// THE single gate (opt-in, default OFF). The [Knobs] banner calls this
// directly so the log can never lie about the effective configuration.
inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_ORIENT");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Local successor ranking is deliberately unavailable. LORR_ORIENT now has a
// single consumer family: whole-route guide construction in search.cpp. Keep
// this named seam so legacy rankers fail closed without duplicating gate logic.
inline bool local_ranking_enabled() { return false; }

inline bool guide_search_enabled() {
    const State& s = st();
    return enabled() && s.ready && s.walkable > 0 &&
           s.walkable <= kGuideSearchWalkableLimit;
}

// Cost of one forward step from `from` in direction `dir`. Order of
// resolution: test override > LaneField (when present AND its
// LORR_LANES gate is on) > 1. Floored at 1 (a free move would break
// Dijkstra's nonnegativity assumption only at <0, but 0-cost moves
// would also make h blind to distance).
inline int move_cost(int from, int dir) {
    const State& s = st();
    if (s.lane_override != nullptr) {
        return std::max(1, s.lane_override(from, dir));
    }
#ifdef LORR_ORIENT_HAS_LANE_FIELD
    if (LaneField::enabled()) {
        return std::max(1, LaneField::instance().weight(from, dir));
    }
#endif
    return 1;
}

// Inject a mock lane field (tests) or clear it (nullptr). Cached tables
// were built under the previous weights and are invalidated.
inline void set_lane_weight(LaneWeightFn fn) {
    State& s = st();
    s.lane_override = fn;
    s.tables.clear();
    s.lru.clear();
    s.lru_pos.clear();
}

// Build remap + LRU budget. Cheap (one O(cells) pass at most); call once
// from the consumer's initialize path; safe to call again (rebuilds and
// drops cached tables).
inline void init(const SharedEnvironment* env,
                 long long budget_mb_default = 1024) {
    State& s = st();
    s.rows = env->rows;
    s.cols = env->cols;
    s.cells = env->rows * env->cols;
    s.tables.clear();
    s.lru.clear();
    s.lru_pos.clear();

    // Share DistOracle's walkable remap when it was built for this map.
    DistOracle::State& os = DistOracle::st();
    if (os.ready && os.rows == s.rows && os.cols == s.cols &&
        static_cast<int>(os.widx.size()) == s.cells) {
        s.widx = &os.widx;
        s.wcell = &os.wcell;
        s.walkable = os.walkable;
        s.own_widx.clear();
        s.own_wcell.clear();
    } else {
        s.own_widx.assign(s.cells, -1);
        s.own_wcell.clear();
        for (int c = 0; c < s.cells; ++c) {
            if (env->map[c] == 0) {
                s.own_widx[c] = static_cast<int32_t>(s.own_wcell.size());
                s.own_wcell.push_back(c);
            }
        }
        s.widx = &s.own_widx;
        s.wcell = &s.own_wcell;
        s.walkable = static_cast<int>(s.own_wcell.size());
    }

    long long budget_mb = budget_mb_default;
    if (const char* p = std::getenv("LORR_ORIENT_MB")) budget_mb = std::atoll(p);
    // 4 directions x uint16 per walkable cell.
    const long long per_table = std::max<long long>(1, 8LL * s.walkable);
    s.budget_tables = static_cast<size_t>(
        std::max<long long>(1, (budget_mb * 1024 * 1024) / per_table));
    s.ready = true;
}

// Backward multi-source Dijkstra from {(goal, d)} over reversed edges
// into a flat uint16 table indexed [widx*4 + dir]. Deterministic: the
// heap breaks dist ties by ascending node id; relaxation order is fixed
// (backward-move, CR, CCR). Costs that no longer fit uint16 are left
// kUnreach (h() then falls back — never a clamped overestimate).
inline void build_into(const SharedEnvironment* env, int goal,
                       std::vector<uint16_t>& out) {
    State& s = st();
    const std::vector<int32_t>& widx = *s.widx;
    const std::vector<int32_t>& wcell = *s.wcell;
    out.assign(static_cast<size_t>(s.walkable) * 4, kUnreach);
    if (goal < 0 || goal >= s.cells || widx[goal] < 0) return;
    (void)env;

    using QE = std::pair<uint32_t, uint32_t>;  // (dist, node)
    std::priority_queue<QE, std::vector<QE>, std::greater<QE>> heap;
    const uint32_t goal_base = static_cast<uint32_t>(widx[goal]) * 4;
    for (uint32_t d = 0; d < 4; ++d) {
        out[goal_base + d] = 0;
        heap.push({0, goal_base + d});
    }

    const int cols = s.cols;
    while (!heap.empty()) {
        const uint32_t dist = heap.top().first;
        const uint32_t node = heap.top().second;
        heap.pop();
        if (dist > out[node]) continue;  // stale entry
        const int cell = wcell[node >> 2];
        const int dir = static_cast<int>(node & 3);

        auto relax = [&](uint32_t v, uint32_t cost) {
            const uint32_t nd = dist + cost;
            if (nd >= kUnreach) return;  // would not fit uint16
            if (nd < out[v]) {
                out[v] = static_cast<uint16_t>(nd);
                heap.push({nd, v});
            }
        };

        // 1) Reverse of the forward move (prev, dir) -> (cell, dir):
        //    prev = cell - moves[dir], guarding row wrap for E/W.
        int prev = -1;
        const int col = cell % cols;
        if (dir == 0) {                       // E: prev is west neighbor
            if (col > 0) prev = cell - 1;
        } else if (dir == 1) {                // S: prev is north neighbor
            if (cell - cols >= 0) prev = cell - cols;
        } else if (dir == 2) {                // W: prev is east neighbor
            if (col < cols - 1) prev = cell + 1;
        } else {                              // N: prev is south neighbor
            if (cell + cols < s.cells) prev = cell + cols;
        }
        if (prev >= 0 && widx[prev] >= 0) {
            relax(static_cast<uint32_t>(widx[prev]) * 4 + dir,
                  static_cast<uint32_t>(move_cost(prev, dir)));
        }

        // 2) Rotations are symmetric: CR then CCR, cost 1.
        relax((node & ~3u) + ((dir + 1) & 3), 1);
        relax((node & ~3u) + ((dir + 3) & 3), 1);
    }
}

// Lazy per-goal table with LRU (mirrors DistOracle::goal_table). Returns
// nullptr when unavailable: not ready, wall goal, or above the build
// limit and not already cached — callers fall back to the h chain.
inline const std::vector<uint16_t>* goal_table(const SharedEnvironment* env,
                                               int goal) {
    State& s = st();
    if (!s.ready || goal < 0 || goal >= s.cells || (*s.widx)[goal] < 0)
        return nullptr;
    auto it = s.tables.find(goal);
    if (it != s.tables.end()) {
        s.lru.splice(s.lru.begin(), s.lru, s.lru_pos[goal]);
        return &it->second;
    }
    // Iron-scale: never build on demand (see kBuildWalkableLimit).
    if (s.walkable > kBuildWalkableLimit) return nullptr;
    while (s.tables.size() >= s.budget_tables && !s.lru.empty()) {
        const int victim = s.lru.back();
        s.lru.pop_back();
        s.lru_pos.erase(victim);
        s.tables.erase(victim);
    }
    std::vector<uint16_t>& t = s.tables[goal];
    build_into(env, goal, t);
    s.lru.push_front(goal);
    s.lru_pos[goal] = s.lru.begin();
    return &t;
}

// Direct indexed lookup into a goal table fetched once per search
// (avoids per-expansion hash+LRU costs). Returns -1 when unavailable.
inline int table_lookup(const std::vector<uint16_t>* t, int loc, int dir) {
    State& s = st();
    if (t == nullptr || !s.ready || loc < 0 || loc >= s.cells || dir < 0 ||
        dir > 3)
        return -1;
    const int32_t wi = (*s.widx)[loc];
    if (wi < 0) return -1;
    const uint16_t d = (*t)[static_cast<size_t>(wi) * 4 + dir];
    return d == kUnreach ? -1 : static_cast<int>(d);
}

// h(loc, dir, goal): exact orientation-aware cost-to-go, O(1) after the
// per-goal table build. Any unavailability falls back to the existing
// chain (DistOracle::dist -> ALT -> Manhattan) so callers can use this
// unconditionally in place of their current h.
inline int h(const SharedEnvironment* env, int loc, int dir, int goal) {
    State& s = st();
    if (!enabled() || !s.ready || dir < 0 || dir > 3 || loc < 0 ||
        goal < 0 || loc >= s.cells || goal >= s.cells ||
        (*s.widx)[loc] < 0 || (*s.widx)[goal] < 0) {
        return DistOracle::dist(env, loc, goal);
    }
    const int v = table_lookup(goal_table(env, goal), loc, dir);
    if (v < 0) return DistOracle::dist(env, loc, goal);
    return v;
}

}  // namespace OrientH
}  // namespace DPFork
