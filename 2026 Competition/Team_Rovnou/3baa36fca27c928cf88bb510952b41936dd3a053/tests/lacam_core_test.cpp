// Unit test for the LaCAM(loc,ori) configuration-space search foundation:
//   src/dp_fork/lacam_state.h  — (loc,ori) State / Config / packing
//   src/dp_fork/lacam_grid.h   — 4-orientation successor model + rotation-aware
//                                cost-to-go heuristic (backward BFS over (loc,ori))
//
// Framework-independent (no SharedEnvironment): compiled by `make test-standalone`
// with plain `g++ -std=c++17 -O2`. This is the bedrock the systematic config-space
// search (the primitive PIBT/EPIBT structurally lack) is built on; it must be
// correct before the search loop is layered on top.
//
// Orientation convention matches the framework / orient_h.h: 0=E,1=S,2=W,3=N,
// move offsets {+1,+cols,-1,-cols}; CR=ori+1 (clockwise E->S->W->N), CCR=ori-1.
#include <cassert>
#include <iostream>
#include <vector>

#include "../src/dp_fork/lacam_grid.h"

using namespace DPFork::Lacam;

namespace {

// Independent reference for the cost-to-go heuristic, deliberately built with a
// DIFFERENT construction than the implementation (which runs a single backward
// BFS from the goal over reversed edges). Here: Bellman-Ford-style fixpoint
// relaxation over the FORWARD successor graph (uses g.successors(), not the
// reversed-edge geometry), so a shared off-by-one/orientation bug cannot pass
// both. Returns min #actions for an agent at (loc,dir) to ARRIVE at goal_loc
// (any final orientation), or -1 if unreachable.
int ref_cost_to_go(const Grid& g, int loc, int dir, int goal_loc) {
    const int cells = g.rows * g.cols;
    const int N = cells * 4;
    const int INF = 1 << 29;
    std::vector<int> dist(N, INF);
    for (int o = 0; o < 4; ++o) dist[goal_loc * 4 + o] = 0;  // arrived = 0
    std::vector<Succ> succ;
    bool changed = true;
    while (changed) {
        changed = false;
        for (int u = 0; u < N; ++u) {
            const int uloc = u / 4, uori = u % 4;
            if (!g.is_free(uloc)) continue;
            // cost-to-go(u) = min over actions a of 1 + cost-to-go(succ(u,a))
            succ.clear();
            g.successors(State{uloc, uori}, succ);
            int best = dist[u];
            for (const auto& sc : succ) {
                const int v = sc.to.loc * 4 + sc.to.ori;
                if (dist[v] + 1 < best) best = dist[v] + 1;
            }
            if (best < dist[u]) {
                dist[u] = best;
                changed = true;
            }
        }
    }
    const int d = dist[loc * 4 + dir];
    return d >= INF ? -1 : d;
}

void test_state_packing() {
    State s{4, 2};
    assert(state_key(s) == 4 * 4 + 2);
    assert((State{4, 2} == State{4, 2}));
    assert(!(State{4, 2} == State{4, 3}));
    // round-trip a config key
    Config c = {{0, 0}, {8, 3}};
    assert(c[1].loc == 8 && c[1].ori == 3);
    std::cout << "  state packing: OK\n";
}

void test_grid_successors() {
    // 3x3 fully-open grid, cols=3. center cell loc=4 (row1,col1).
    Grid g = Grid::open(3, 3);
    std::vector<Succ> out;

    // facing East (0) at center -> FW to loc5, plus CR/CCR/W.
    g.successors(State{4, 0}, out);
    bool saw_fw = false, saw_cr = false, saw_ccr = false, saw_w = false;
    for (const auto& sc : out) {
        if (sc.act == FW) { saw_fw = true; assert((sc.to == State{5, 0})); }
        if (sc.act == CR) { saw_cr = true; assert((sc.to == State{4, 1})); }
        if (sc.act == CCR) { saw_ccr = true; assert((sc.to == State{4, 3})); }
        if (sc.act == W) { saw_w = true; assert((sc.to == State{4, 0})); }
    }
    assert(saw_fw && saw_cr && saw_ccr && saw_w);

    // facing East (0) at the east edge col2 (loc5,row1) -> FW blocked (off grid),
    // so no FW successor; rotations + wait still present.
    out.clear();
    g.successors(State{5, 0}, out);
    for (const auto& sc : out) assert(sc.act != FW);
    std::cout << "  grid successors (open + edge-blocked FW): OK\n";
}

void test_grid_successors_walls() {
    // 1x3 corridor with the middle cell a WALL: cells 0(free) 1(wall) 2(free).
    Grid g = Grid::open(1, 3);
    g.set_wall(1);
    std::vector<Succ> out;
    // at loc0 facing East -> FW into wall(loc1) blocked.
    g.successors(State{0, 0}, out);
    for (const auto& sc : out) assert(sc.act != FW);
    std::cout << "  grid successors (wall-blocked FW): OK\n";
}

void test_heuristic_matches_reference() {
    // A 5x5 grid with a couple of walls, exhaustively cross-check the
    // rotation-aware cost-to-go against the independent BFS reference for
    // every (loc,ori,goal).
    Grid g = Grid::open(5, 5);
    g.set_wall(12);  // center
    g.set_wall(7);
    const int cells = g.rows * g.cols;

    for (int goal = 0; goal < cells; ++goal) {
        if (!g.is_free(goal)) continue;
        const auto& dist = g.goal_dist(goal);  // size cells*4
        for (int loc = 0; loc < cells; ++loc) {
            if (!g.is_free(loc)) continue;
            for (int ori = 0; ori < 4; ++ori) {
                const int got = dist[loc * 4 + ori];
                const int ref = ref_cost_to_go(g, loc, ori, goal);
                assert(got == ref);
            }
        }
    }

    // spot-check known values on the open 3x3:
    Grid o = Grid::open(3, 3);
    const auto& d = o.goal_dist(2);          // goal = row0,col2
    assert(d[0 * 4 + 0] == 2);               // (loc0, East): 2 forward moves
    assert(d[0 * 4 + 3] == 3);               // (loc0, North): 1 CR + 2 forward
    assert(d[2 * 4 + 1] == 0);               // already at goal cell
    std::cout << "  rotation-aware heuristic == reference (exhaustive 5x5): OK\n";
}

}  // namespace

int main() {
    test_state_packing();
    test_grid_successors();
    test_grid_successors_walls();
    test_heuristic_matches_reference();
    std::cout << "lacam_core (state+grid+heuristic): OK\n";
    return 0;
}
