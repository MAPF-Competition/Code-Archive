// Unit test for src/dp_fork/orient_h.h — orientation-aware exact h
// (per-goal lazy Dijkstra over (pos, dir) nodes with rotation-cost
// edges, lane-weighted moves, LRU budget, fallback to the h chain).
//
// Compiled by `make test-standalone` with -I inc -I default_planner and
// boost includes (SharedEnvironment dependency). Run twice:
//   LORR_ORIENT=   ./oh_test       -> gate-off fallback branch
//   LORR_ORIENT=on ./oh_test on    -> full battery
#include <cassert>
#include <climits>
#include <cstring>
#include <iostream>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/orient_h.h"

namespace {

using WeightFn = int (*)(int from, int dir);

int unit_weight(int, int) { return 1; }

// Mock lane field: eastward moves out of row 0 cost 10, all else 1.
// (Row computed with the test map's cols=7.)
int mock_lane(int from, int dir) {
    return (dir == 0 && from / 7 == 0) ? 10 : 1;
}

// Independent reference: forward Dijkstra over ALL (cell, dir) nodes
// (O(N^2) selection, no heap — deliberately different construction from
// the implementation). Forward edges: move (c,d)->(c+moves[d],d) cost
// wf(c,d); rotations (c,d)->(c,d+/-1) cost 1. Result: min over arrival
// orientations at goal; -1 if unreachable.
int ref_h(const SharedEnvironment& env, int loc, int dir, int goal,
          WeightFn wf) {
    const int cols = env.cols;
    const int cells = env.rows * env.cols;
    const int N = cells * 4;
    const int moves[4] = {1, cols, -1, -cols};
    std::vector<long long> dist(N, LLONG_MAX);
    std::vector<char> done(N, 0);
    dist[loc * 4 + dir] = 0;
    for (;;) {
        int u = -1;
        long long best = LLONG_MAX;
        for (int i = 0; i < N; ++i) {
            if (!done[i] && dist[i] < best) { best = dist[i]; u = i; }
        }
        if (u < 0) break;
        done[u] = 1;
        const int cell = u / 4, d = u % 4;
        const int col = cell % cols;
        const bool wrap = (d == 0 && col == cols - 1) || (d == 2 && col == 0);
        const int nxt = cell + moves[d];
        if (!wrap && nxt >= 0 && nxt < cells && env.map[nxt] == 0) {
            const long long nd = best + wf(cell, d);
            if (nd < dist[nxt * 4 + d]) dist[nxt * 4 + d] = nd;
        }
        const int rots[2] = {(d + 1) % 4, (d + 3) % 4};
        for (int r : rots) {
            if (best + 1 < dist[cell * 4 + r]) dist[cell * 4 + r] = best + 1;
        }
    }
    long long ans = LLONG_MAX;
    for (int d = 0; d < 4; ++d) {
        if (dist[goal * 4 + d] < ans) ans = dist[goal * 4 + d];
    }
    return ans == LLONG_MAX ? -1 : static_cast<int>(ans);
}

// Exhaustive h-vs-reference sweep over every walkable (loc, dir) for the
// given goals under the given weights.
void sweep(const SharedEnvironment& env, const std::vector<int>& goals,
           WeightFn wf) {
    const int cells = env.rows * env.cols;
    for (int goal : goals) {
        for (int loc = 0; loc < cells; ++loc) {
            if (env.map[loc] != 0) continue;
            for (int dir = 0; dir < 4; ++dir) {
                const int expect = ref_h(env, loc, dir, goal, wf);
                assert(expect >= 0);  // base maps are connected
                const int got = DPFork::OrientH::h(&env, loc, dir, goal);
                assert(got == expect);
            }
        }
    }
}

}  // namespace

int main(int argc, char** argv) {
    const bool gate_on = argc > 1 && std::strcmp(argv[1], "on") == 0;

    // 7x7 map, wall column 3 on rows 0-5, gap at row 6 (same shape as
    // dist_oracle_test): cell distance 2 -> 4 is 14 around the wall.
    //   . . . # . . .
    //   . . . # . . .      (5 more wall rows)
    //   . . . . . . .      <- gap row 6
    SharedEnvironment env;
    env.rows = 7; env.cols = 7;
    env.map.assign(49, 0);
    for (int r = 0; r < 6; ++r) env.map[r * 7 + 3] = 1;

    namespace OH = DPFork::OrientH;
    namespace DO = DPFork::DistOracle;

    if (!gate_on) {
        // ---- Fallback path: gate OFF => h IS the existing chain and
        // builds nothing.
        assert(!OH::enabled());
        assert(!OH::local_ranking_enabled());
        DO::init(&env, /*landmarks=*/4, /*budget_mb=*/64);
        OH::init(&env, /*budget_mb_default=*/64);
        assert(OH::h(&env, 2, 0, 4) == DO::dist(&env, 2, 4));
        assert(OH::h(&env, 2, 0, 4) == 14);  // no rotation terms when off
        assert(OH::st().tables.empty());     // gate-off never builds
        std::cout << "orient_h test passed (gate off)" << std::endl;
        return 0;
    }

    assert(OH::enabled());
    assert(!OH::local_ranking_enabled());

    // ---- Own walkable remap (DistOracle not initialized yet).
    OH::init(&env, 64);
    assert(OH::st().widx == &OH::st().own_widx);

    // ---- Rotation costs, hand-computed (dirs: 0=E 1=S 2=W 3=N).
    // Straight east 0 -> 2: 2 moves; entry orientation adds rotations.
    assert(OH::h(&env, 0, 0, 2) == 2);   // facing E: no rotation
    assert(OH::h(&env, 0, 1, 2) == 3);   // facing S: 1 CCR + 2
    assert(OH::h(&env, 0, 2, 2) == 4);   // facing W: 2 rot + 2
    assert(OH::h(&env, 0, 3, 2) == 3);   // facing N: 1 CR + 2
    // Around the wall 2 -> 4: 14 moves + turn S, turn E, turn N.
    assert(OH::h(&env, 2, 1, 4) == 16);  // already facing S: 2 turns
    assert(OH::h(&env, 2, 0, 4) == 17);  // facing E: extra E->S turn
    // At the goal, any orientation is 0 (multi-source seed).
    for (int d = 0; d < 4; ++d) assert(OH::h(&env, 4, d, 4) == 0);

    // ---- Exhaustive vs independent (pos, dir) reference, unit weights.
    sweep(env, {2, 4, 23, 45}, unit_weight);

    // ---- Shared remap from DistOracle once it is ready.
    DO::init(&env, 4, 64);
    OH::init(&env, 64);
    assert(OH::st().widx == &DO::st().widx);
    assert(OH::h(&env, 2, 0, 4) == 17);  // identical results either way

    // ---- Lane weights shift route choice (mock lane field). Eastward
    // moves out of row 0 cost 10: the direct 0 -> 2 east run (cost 20)
    // loses to detouring through row 1 (turn S, down, turn E, 2 east,
    // turn N, up = 4 moves + 3 rotations = 7). The weights live INSIDE h.
    OH::set_lane_weight(&mock_lane);
    assert(OH::h(&env, 0, 0, 2) == 7);
    sweep(env, {2, 45}, mock_lane);
    OH::set_lane_weight(nullptr);        // clears the table cache too
    assert(OH::h(&env, 0, 0, 2) == 2);

    // ---- Determinism: rebuilding the same goal yields identical bytes.
    {
        std::vector<uint16_t> a, b;
        OH::build_into(&env, 4, a);
        OH::build_into(&env, 4, b);
        assert(a == b);
    }

    // ---- table_lookup row API (per-search fetch).
    {
        const std::vector<uint16_t>* t = OH::goal_table(&env, 4);
        assert(t != nullptr);
        assert(OH::table_lookup(t, 2, 0) == 17);
        assert(OH::table_lookup(t, 3, 0) == -1);   // wall cell
        assert(OH::table_lookup(t, 2, 9) == -1);   // bad dir
        assert(OH::goal_table(&env, 3) == nullptr);  // wall goal
    }

    // ---- LRU eviction: budget_mb=0 floors at one cached table.
    OH::init(&env, /*budget_mb_default=*/0);
    assert(OH::st().budget_tables == 1);
    assert(OH::h(&env, 2, 0, 4) == 17);
    assert(OH::st().tables.size() == 1);
    assert(OH::h(&env, 0, 0, 2) == 2);             // evicts goal 4
    assert(OH::st().tables.size() == 1);
    assert(OH::st().tables.count(4) == 0);
    assert(OH::h(&env, 2, 0, 4) == 17);            // rebuilt after evict
    assert(OH::st().tables.count(2) == 0);

    // ---- Fallback equality with the existing chain (gate ON).
    OH::init(&env, 64);
    assert(OH::h(&env, 2, 0, 3) == DO::dist(&env, 2, 3));   // wall goal
    assert(OH::h(&env, 3, 0, 2) == DO::dist(&env, 3, 2));   // wall loc
    assert(OH::h(&env, 2, 7, 4) == DO::dist(&env, 2, 4));   // bad dir
    assert(OH::h(&env, 2, 7, 4) == 14);

    // ---- Unreachable component falls back, both directions.
    {
        SharedEnvironment env2;
        env2.rows = 7; env2.cols = 7;
        env2.map.assign(49, 0);
        for (int r = 0; r < 6; ++r) env2.map[r * 7 + 3] = 1;
        env2.map[47] = 1;  // (6,5)
        env2.map[41] = 1;  // (5,6) -> cell 48 (6,6) is sealed off
        DO::init(&env2, 4, 64);
        OH::init(&env2, 64);
        assert(OH::h(&env2, 48, 0, 0) == DO::dist(&env2, 48, 0));
        assert(OH::h(&env2, 0, 0, 48) == DO::dist(&env2, 0, 48));
        assert(OH::h(&env2, 48, 0, 0) >= 1);  // chain floors at Manhattan
        // Reachable pairs in env2 are still exact.
        assert(OH::h(&env2, 0, 0, 2) == 2);
    }

    std::cout << "orient_h test passed (gate on)" << std::endl;
    return 0;
}
