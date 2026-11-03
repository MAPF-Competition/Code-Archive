// gpu_dist_oracle_test: the iron-scale GPU/CPU-twin distance-FIELD tier in
// src/dp_fork/dist_oracle.h (build_field_batch / warm_goals / goal_table at
// iron scale). This is the CONSUMER the gpu_dist.h header said would arrive in
// a "LATER change set"; it wires GpuDist::build_distance_fields into the oracle
// so that above kExactTableWalkableLimit (iron: 2.2M walkable) exact distance
// fields replace the Manhattan fallback — but ONLY when LORR_GPU_DIST is on.
//
// WHAT THIS TEST PROVES (no GPU on the build/dev machine — CPU twin runs):
//   1. With LORR_GPU_DIST=on, on a map forced into the iron tier (via the
//      exact_table_limit() test hook), goal_table()/dist() return EXACT
//      distances byte-identical to a plain independent BFS — i.e. the CPU-twin
//      field builder produces correct fields and the projection to the
//      walkable-indexed layout is lossless.
//   2. With LORR_GPU_DIST UNSET, the same iron-tier map is DORMANT:
//      goal_table() returns nullptr and dist() degrades to Manhattan/ALT —
//      proving default behaviour is exactly as today (no regression).
//   3. Determinism: a rebuilt field is bit-identical.
//   4. warm_goals() batching: a queued goal is built (and cached) alongside the
//      must_have goal in a single on-demand build.
//   5. Graceful clock-gating: with the build budget forced to 0ms the
//      must_have goal is STILL built (never skipped), so dist() stays exact and
//      never blows the episode budget — the contract for no-GPU iron.
//   6. The orz/small-map tier (below the limit) is UNCHANGED: lazy per-goal
//      BFS tables are still built on demand regardless of the GPU knob.
//
// ARMS (env set by the Makefile invocation; GpuDist::enabled() caches its env
// read once per process so each arm is a fresh binary run):
//   default arm (LORR_GPU_DIST unset)        -> tier dormant
//   on arm      (LORR_GPU_DIST=on, argv[1]="on") -> tier active (CPU twin)
//
// Compiles with plain g++ (no nvcc): the CPU twin in gpu_dist.h is exercised.

#include <cassert>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <iostream>
#include <string>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/dist_oracle.h"

namespace {

using DPFork::DistOracle::kUnreach;

// Independent reference: plain single-source BFS over the env map into a flat
// uint16 field indexed by WALKABLE index (matching the oracle's table layout).
// Shares no code with the tier under test, so an agreement assert is a real
// cross-check. cell = r*cols + c, row-major; walls => kUnreach.
std::vector<uint16_t> ref_bfs_walkable(const SharedEnvironment* env, int src) {
    auto& s = DPFork::DistOracle::st();
    const int cells = env->rows * env->cols;
    const int cols = env->cols;
    std::vector<uint16_t> out(s.walkable, kUnreach);
    if (src < 0 || src >= cells || s.widx[src] < 0) return out;
    std::vector<uint16_t> grid(cells, kUnreach);
    std::deque<int> q;
    grid[src] = 0;
    out[s.widx[src]] = 0;
    q.push_back(src);
    const int moves[4] = {1, -1, cols, -cols};
    while (!q.empty()) {
        const int cur = q.front();
        q.pop_front();
        const uint16_t dc = grid[cur];
        const int col = cur % cols;
        for (int m = 0; m < 4; ++m) {
            if (m == 0 && col == cols - 1) continue;
            if (m == 1 && col == 0) continue;
            const int nxt = cur + moves[m];
            if (nxt < 0 || nxt >= cells || env->map[nxt] != 0) continue;
            if (grid[nxt] != kUnreach) continue;
            grid[nxt] = static_cast<uint16_t>(dc + 1);
            out[s.widx[nxt]] = grid[nxt];
            q.push_back(nxt);
        }
    }
    return out;
}

// Build the 7x7 detour map (vertical wall, single gap at row 6): around-the-wall
// shortest path is 14 vs Manhattan 2, so exact != Manhattan is observable.
//   . . . # . . .
//   . . . # . . .   (rows 0..5 have a wall at col 3)
//   ...
//   . . . . . . .   <- gap row (row 6)
SharedEnvironment make_env() {
    SharedEnvironment env;
    env.rows = 7;
    env.cols = 7;
    env.map.assign(49, 0);
    for (int r = 0; r < 6; ++r) env.map[r * 7 + 3] = 1;  // wall column, gap@row6
    return env;
}

// Distance from `from` to `to` straight off a freshly built goal table, so the
// assertion targets the tier's field, not dist()'s ap/ALT fallbacks.
int table_dist(const std::vector<uint16_t>* t, const SharedEnvironment* env,
               int from) {
    return DPFork::DistOracle::table_lookup(t, from);
}

}  // namespace

int main(int argc, char** argv) {
    const bool on_arm = (argc > 1 && std::strcmp(argv[1], "on") == 0);
    // Cross-check: the arm flag must match the actual cached knob state so a
    // mis-wired Makefile invocation fails loudly instead of silently testing
    // the wrong branch.
    assert(on_arm == DPFork::GpuDist::enabled() &&
           "argv arm must match LORR_GPU_DIST env");

    SharedEnvironment env = make_env();

    // Force the iron tier on this tiny map: lower the exact-table limit below
    // this map's walkable count so walkable > limit (the iron-scale branch).
    // Production never touches this hook (stays at 300000).
    DPFork::DistOracle::init(&env, /*landmarks=*/4, /*budget_mb=*/64);
    const int walkable = DPFork::DistOracle::st().walkable;  // 43 for this map
    assert(walkable == 43);
    DPFork::DistOracle::exact_table_limit() = walkable - 1;  // 42 => 43 > 42
    assert(!DPFork::DistOracle::alt_queries_enabled());  // above the limit now

    // gpu_field_tier_active() == (above limit) && GpuDist::enabled().
    assert(DPFork::DistOracle::gpu_field_tier_active() == on_arm);

    if (on_arm) {
        // ---- ON arm: exact distance fields via the CPU twin -----------------
        // goal_table at iron scale must now BUILD an exact field (not nullptr).
        const std::vector<uint16_t>* t4 =
            DPFork::DistOracle::goal_table(&env, /*goal=*/4);
        assert(t4 != nullptr && "iron tier must build a field when knob on");

        // Byte-for-byte == independent plain BFS rooted at goal 4.
        const std::vector<uint16_t> ref4 = ref_bfs_walkable(&env, 4);
        assert(*t4 == ref4 && "CPU-twin field must equal plain BFS, byte-exact");

        // The around-the-wall exact distance is 14 (Manhattan is 2): the field
        // captures the detour the Manhattan fallback could not.
        assert(table_dist(t4, &env, 2) == 14);
        assert(DPFork::DistOracle::manhattan(&env, 2, 4) == 2);  // sanity

        // dist() served from the field (not ALT/Manhattan) is exact both ways.
        assert(DPFork::DistOracle::dist(&env, 2, 4) == 14);
        assert(DPFork::DistOracle::dist(&env, 4, 2) == 14);
        assert(DPFork::DistOracle::dist(&env, 0, 2) == 2);   // straight line
        assert(DPFork::DistOracle::dist(&env, 10, 10) == 0); // same cell

        // ---- Determinism: rebuild after eviction, bit-identical field -------
        {
            // Tiny budget so the cache holds ~1 table; force an evict + rebuild.
            DPFork::DistOracle::init(&env, 4, /*budget_mb=*/0);
            DPFork::DistOracle::exact_table_limit() = walkable - 1;
            const std::vector<uint16_t>* a =
                DPFork::DistOracle::goal_table(&env, 4);
            const std::vector<uint16_t> snap = *a;          // copy before evict
            (void)DPFork::DistOracle::goal_table(&env, 45); // may evict 4
            const std::vector<uint16_t>* c =
                DPFork::DistOracle::goal_table(&env, 4);    // rebuilt
            assert(*c == snap && "rebuilt field must be bit-identical");
            assert(*c == ref_bfs_walkable(&env, 4));
        }

        // ---- warm_goals batching: a queued goal is built with must_have -----
        {
            DPFork::DistOracle::init(&env, 4, /*budget_mb=*/64);
            DPFork::DistOracle::exact_table_limit() = walkable - 1;
            DPFork::DistOracle::st().gpu_batch = 8;
            // Queue goal 2 as an upcoming need, then demand goal 4. The single
            // on-demand build should produce BOTH (must_have 4 + drained 2).
            DPFork::DistOracle::warm_goals({2});
            const std::vector<uint16_t>* g4 =
                DPFork::DistOracle::goal_table(&env, 4);
            assert(g4 != nullptr);
            // Goal 2 must now be cached (built in the same batch, served O(1)).
            auto& st = DPFork::DistOracle::st();
            assert(st.goal_tables.count(2) == 1 &&
                   "warm_goals queued goal must be built in the batch");
            const std::vector<uint16_t>* g2 =
                DPFork::DistOracle::goal_table(&env, 2);
            assert(*g2 == ref_bfs_walkable(&env, 2));  // and exact
        }

        // ---- Graceful clock-gating: must_have always built, even at 0ms -----
        // (The header guarantees must_have, b==0, is built before the deadline
        // check; later batch members are what get skipped when out of time.)
        {
            setenv("LORR_GPU_DIST_BUILD_MS", "0", 1);
            DPFork::DistOracle::init(&env, 4, /*budget_mb=*/64);
            DPFork::DistOracle::exact_table_limit() = walkable - 1;
            DPFork::DistOracle::warm_goals({2, 0, 45});  // batch extras
            const std::vector<uint16_t>* must =
                DPFork::DistOracle::goal_table(&env, 4);
            assert(must != nullptr &&
                   "must_have field is built even with a 0ms budget");
            assert(*must == ref_bfs_walkable(&env, 4));  // and exact
            assert(DPFork::DistOracle::dist(&env, 2, 4) == 14);  // never blind
            unsetenv("LORR_GPU_DIST_BUILD_MS");
        }

        std::cout << "gpu_dist_oracle_test [on]: iron tier exact + batch + "
                     "gated-build OK"
                  << std::endl;
    } else {
        // ---- DEFAULT arm: tier DORMANT, behaviour == today ------------------
        // At iron scale with the knob OFF, goal_table must NOT build a field;
        // it returns nullptr so the search stays on Manhattan (as today).
        const std::vector<uint16_t>* t4 =
            DPFork::DistOracle::goal_table(&env, /*goal=*/4);
        assert(t4 == nullptr && "iron tier must stay dormant when knob off");
        assert(DPFork::DistOracle::st().goal_tables.empty() &&
               "no fields cached while dormant");

        // dist() falls back to max(ALT, Manhattan) — exactly today's chain. No
        // GPU/CPU-twin field is consulted (the dormancy property is the nullptr
        // goal_table + empty cache above). dist stays admissible: it never
        // crashes and stays within [Manhattan, exact]. (On THIS tiny map the
        // init-time landmark tables happen to make ALT exact = 14; on real iron
        // they don't, but in either case no FIELD was built — that is the
        // "behaviour == today" invariant this arm guards.)
        const int d = DPFork::DistOracle::dist(&env, 2, 4);
        const int man = DPFork::DistOracle::manhattan(&env, 2, 4);
        assert(d >= man && d <= 14 && "dormant dist stays admissible");

        // warm_goals is a no-op while dormant (queue stays empty).
        DPFork::DistOracle::warm_goals({2, 4, 45});
        assert(DPFork::DistOracle::st().pending.empty());

        // The small-map (orz-scale) tier is UNCHANGED: restore the real limit
        // so walkable < limit, and the lazy per-goal BFS still builds on demand
        // even with the GPU knob off.
        DPFork::DistOracle::exact_table_limit() =
            DPFork::DistOracle::kExactTableWalkableLimit;
        assert(DPFork::DistOracle::alt_queries_enabled());
        const std::vector<uint16_t>* small =
            DPFork::DistOracle::goal_table(&env, 4);
        assert(small != nullptr && "small-map lazy tier unchanged");
        assert(*small == ref_bfs_walkable(&env, 4));
        assert(DPFork::DistOracle::dist(&env, 2, 4) == 14);  // exact below limit

        std::cout << "gpu_dist_oracle_test [default]: dormant + small-map "
                     "unchanged OK"
                  << std::endl;
    }

    return 0;
}
