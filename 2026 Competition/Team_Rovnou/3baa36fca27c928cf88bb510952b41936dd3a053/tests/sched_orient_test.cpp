// Unit test for src/dp_fork/sched_orient.h — rotation-aware PICKUP-leg
// cost for the custom task scheduler. The wrapper turns the agent's
// CURRENT (loc, orientation) and a task's pickup cell into an exact
// move+rotation cost via OrientH's per-goal table, decoupled from the
// planner's LORR_ORIENT gate (its own LORR_SCHED_ORIENT gate + a direct
// goal_table/table_lookup call that needs only OrientH::init, not
// OrientH::enabled()).
//
// Compiled by `make test-standalone` with -I inc -I default_planner and
// boost includes (SharedEnvironment dependency). Run twice:
//   LORR_SCHED_ORIENT=    ./so_test        -> gate-off branch
//   LORR_SCHED_ORIENT=on  ./so_test on     -> full battery
#include <cassert>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/sched_orient.h"

namespace {

namespace SO = DPFork::SchedOrient;

// Independent reference: forward Dijkstra over ALL (cell, dir) nodes
// (O(N^2) selection, no heap — deliberately different construction from
// OrientH's backward heap-Dijkstra). Unit move weights (LORR_LANES off).
// Result: min over arrival orientations at goal; -1 if unreachable.
int ref_h(const SharedEnvironment& env, int loc, int dir, int goal) {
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
            const long long nd = best + 1;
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

int manhattan(int a, int b, int cols) {
    return std::abs(a / cols - b / cols) + std::abs(a % cols - b % cols);
}

}  // namespace

int main(int argc, char** argv) {
    const bool gate_on = argc > 1 && std::strcmp(argv[1], "on") == 0;

    // 7x7 open grid (clean rotation reasoning; one wall added later to
    // exercise the fallback path).
    SharedEnvironment env;
    env.rows = 7; env.cols = 7;
    env.map.assign(49, 0);

    if (!gate_on) {
        // ---- Gate OFF: env unset + map_default false => disabled, and
        // pickup_cost returns -1 (no table built) so callers keep using
        // their distance estimate.
        assert(!SO::enabled());
        assert(SO::pickup_cost(&env, 0, /*dir=*/0, /*pickup=*/2) == -1);
        std::cout << "sched_orient test passed (gate off)" << std::endl;
        return 0;
    }

    // ---- Gate ON (LORR_SCHED_ORIENT=on).
    assert(SO::enabled());
    SO::init(&env);

    // Oriented pickup cost == independent (pos, dir) reference for every
    // walkable start orientation toward several pickup cells (rotations
    // are counted, not just grid distance).
    for (int goal : {2, 24, 45}) {
        for (int loc = 0; loc < 49; ++loc) {
            if (env.map[loc] != 0) continue;
            for (int dir = 0; dir < 4; ++dir) {
                assert(SO::pickup_cost(&env, loc, dir, goal) ==
                       ref_h(env, loc, dir, goal));
            }
        }
    }

    // ---- DISCRIMINATION (the whole point): agent at cell 24 (row 3,
    // col 3) facing EAST (dir 0). The east pickup 25 needs no turn; the
    // west pickup 23 needs a U-turn. They are equidistant by Manhattan,
    // so the old distance-only cost ties them — oriented cost separates
    // them and prefers the no-turn task.
    assert(manhattan(24, 25, 7) == manhattan(24, 23, 7));   // 1 == 1
    assert(SO::pickup_cost(&env, 24, 0, 25) == 1);          // step east
    assert(SO::pickup_cost(&env, 24, 0, 23) == 3);          // U-turn + step
    assert(SO::pickup_cost(&env, 24, 0, 25) <
           SO::pickup_cost(&env, 24, 0, 23));

    // ---- FALLBACK: wall goal / bad dir => -1 (caller falls back to its
    // distance estimate; oriented cost is never a wrong guess).
    env.map[10] = 1;          // make cell 10 a wall
    SO::init(&env);           // rebuild remap
    assert(SO::pickup_cost(&env, 0, 0, /*wall goal=*/10) == -1);
    assert(SO::pickup_cost(&env, 0, /*bad dir=*/9, 2) == -1);
    env.map[10] = 0;
    SO::init(&env);

    // ---- TRISTATE gate (the global_assign precedent): explicit env
    // on/off wins; unset follows the per-map default. pickup_cost itself
    // is gate-independent (callers gate once per plan()).
    SO::map_default() = true;
    unsetenv("LORR_SCHED_ORIENT");
    assert(SO::enabled());                       // unset -> map_default
    setenv("LORR_SCHED_ORIENT", "off", 1);
    assert(!SO::enabled());                       // off overrides default
    setenv("LORR_SCHED_ORIENT", "0", 1);
    assert(!SO::enabled());
    setenv("LORR_SCHED_ORIENT", "on", 1);
    assert(SO::enabled());
    SO::map_default() = false;
    unsetenv("LORR_SCHED_ORIENT");
    assert(!SO::enabled());                       // unset -> false default

    std::cout << "sched_orient test passed (gate on)" << std::endl;
    return 0;
}
