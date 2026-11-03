// M1 unit test -- oriented topology (A0 section 6 "M1"; PLANNER_FOUNDATION
// section 4; OFFLINE_RUNTIME P0). Framework-FREE: compiles with -I<atlas> only.
// No ../inc, no boost, no ../src.
//
// It pins the 4*free_cells (cell, orientation) transition graph:
//   * forward successors in each of the four orientations on an open grid;
//   * east-from-last-column and west-from-first-column have NO forward edge
//     (row-wrap rejected) even though cell+delta stays inside the vector;
//   * a forward edge into a wall cell is absent;
//   * CR/CCR turn edges are present from EVERY orientation and land on
//     turn_cw / turn_ccw;
//   * a disconnected pocket has a different component id (unreachable detectable);
//   * an EXHAUSTIVE enumeration of all small grids/states matches a from-scratch
//     reference computed directly from orientation.h, and reports the positive
//     forward-edge COUNT so an all-empty false pass is impossible;
//   * reverse predecessors are the exact inverse of forward successors;
//   * rows*cols != map.size() is rejected.
//
// The reference transition set is recomputed here straight from orientation.h
// (turn_cw / turn_ccw / forward_delta / forward_legal) so the topology is checked
// against an independent oracle, not against itself.
#include <algorithm>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include "core/orientation.h"
#include "geom/box_motion.h"       // GridView -- the one rows/cols/map struct
#include "map/map_view.h"
#include "map/oriented_topology.h"

namespace {

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "oriented_topology: FAIL: %s\n", what);
    }
}

using atlas::OrientedTopology;
constexpr int kInv = OrientedTopology::kInvalidState;

// Build a topology from raw dims + a row-major map. The map outlives the build()
// call (topology copies out its own arrays), so the returned value is
// self-contained.
OrientedTopology build_topo(int rows, int cols, const std::vector<int>& map) {
    return OrientedTopology::build(atlas::MapView::validated(rows, cols, map));
}

// ---- forward successor in each of the four orientations on an open grid ------

void forward_four_directions() {
    // 3x3 fully open grid. Centre cell is loc 4 = (row 1, col 1).
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);

    const int centre = 4;
    // east -> loc 5, south -> loc 7, west -> loc 3, north -> loc 1.
    const int expect[4] = {5, 7, 3, 1};
    for (int o = 0; o < atlas::kOrientationCount; ++o) {
        const int s = t.state_of_cell(centre, o);
        const int fs = t.forward_successor(s);
        check(fs != kInv, "open-grid forward edge exists");
        check(t.state_cell(fs) == expect[o], "forward lands on the adjacent cell");
        check(t.state_orientation(fs) == o, "forward preserves orientation");
    }
}

// ---- row-wrap rejection: cell+delta stays in range but jumps a row -----------

void row_wrap_rejected() {
    // 2x2 open grid, layout [0 1 / 2 3].
    const std::vector<int> map(4, 0);
    const OrientedTopology t = build_topo(2, 2, map);

    // East from loc 1 (col 1 = last column): 1 + (+1) = 2, a valid index, but
    // loc 2 is row 1 -- a row wrap. No forward edge.
    check(t.forward_successor(t.state_of_cell(1, atlas::kEast)) == kInv,
          "east from last column has no forward edge (index 2 in range, row wrap)");
    // West from loc 2 (col 0 = first column): 2 + (-1) = 1, a valid index, but
    // loc 1 is row 0 -- a row wrap. No forward edge.
    check(t.forward_successor(t.state_of_cell(2, atlas::kWest)) == kInv,
          "west from first column has no forward edge (index 1 in range, row wrap)");
    // Sanity: east from loc 0 (col 0) DOES have an edge, so the topology is not
    // rejecting every forward move.
    check(t.forward_successor(t.state_of_cell(0, atlas::kEast)) != kInv,
          "east from a non-boundary column still has a forward edge");
}

// ---- forward edge into a wall cell is absent ---------------------------------

void forward_into_wall_absent() {
    // 1x3 grid: free, wall, free  (value 1 == wall).
    const std::vector<int> map = {0, 1, 0};
    const OrientedTopology t = build_topo(1, 3, map);

    // loc 0 east: forward_legal is true (col 0 -> 1 < 3) but loc 1 is a wall.
    check(t.forward_successor(t.state_of_cell(0, atlas::kEast)) == kInv,
          "forward into a wall cell is absent (east from loc 0)");
    // loc 2 west: forward_legal is true (col 2 -> 1 >= 0) but loc 1 is a wall.
    check(t.forward_successor(t.state_of_cell(2, atlas::kWest)) == kInv,
          "forward into a wall cell is absent (west from loc 2)");
    // The wall cell has no free index at all.
    check(t.free_index_of(1) == OrientedTopology::kInvalidIndex,
          "a wall cell has no dense free index");
    check(!t.is_free(1), "a wall cell is not free");
}

// ---- CR/CCR turn edges present from every orientation ------------------------

void turn_edges_present() {
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);

    for (int cell = 0; cell < 9; ++cell) {
        for (int o = 0; o < atlas::kOrientationCount; ++o) {
            const int s = t.state_of_cell(cell, o);
            const int cr = t.cr_successor(s);
            const int ccr = t.ccr_successor(s);
            check(cr != kInv, "CR turn edge is always present");
            check(ccr != kInv, "CCR turn edge is always present");
            // Turns rotate in place: same cell, rotated orientation.
            check(t.state_cell(cr) == cell, "CR keeps the cell");
            check(t.state_cell(ccr) == cell, "CCR keeps the cell");
            check(t.state_orientation(cr) == atlas::turn_cw(o),
                  "CR lands on turn_cw(o)");
            check(t.state_orientation(ccr) == atlas::turn_ccw(o),
                  "CCR lands on turn_ccw(o)");
        }
    }
}

// ---- a disconnected pocket has a different component id -----------------------

void disconnected_components() {
    // 1x5 grid: [free free wall free free]. Two free regions split by a wall.
    const std::vector<int> map = {0, 0, 1, 0, 0};
    const OrientedTopology t = build_topo(1, 5, map);

    check(t.component_count() == 2, "two free regions -> two components");
    check(t.component_of_cell(0) == t.component_of_cell(1),
          "adjacent free cells share a component");
    check(t.component_of_cell(3) == t.component_of_cell(4),
          "adjacent free cells share a component (right region)");
    check(t.component_of_cell(0) != t.component_of_cell(3),
          "cells on opposite sides of a wall are in different components");
    check(t.component_of_cell(2) == OrientedTopology::kInvalidIndex,
          "a wall cell has no component");
}

// ---- reverse predecessors: exact inverse of forward successors (dedicated) ---

void reverse_predecessors_dedicated() {
    // 3x3 open grid. Verify the exact predecessor set of one interior state by
    // hand, then check the whole-graph inverse property.
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);
    const int sc = t.state_count();

    // Interior target: cell 4 (centre), facing east. Its predecessors are:
    //   * cell 4 facing turn_ccw^-1... expressed directly: the two turn preds are
    //     the same cell whose CR/CCR lands on (4, east);
    //   * the forward pred: cell 3 (west neighbour) facing east forwards into 4.
    const int target = t.state_of_cell(4, atlas::kEast);
    std::vector<int> exp;
    for (int s = 0; s < sc; ++s) {
        if (t.cr_successor(s) == target) exp.push_back(s);
        if (t.ccr_successor(s) == target) exp.push_back(s);
        if (t.forward_successor(s) == target) exp.push_back(s);
    }
    std::sort(exp.begin(), exp.end());
    const auto pr = t.predecessors(target);
    std::vector<int> got(pr.begin, pr.end);
    std::sort(got.begin(), got.end());
    check(got == exp, "predecessors(target) equals the set of states with an edge to target");
    // The centre-east target has exactly 3 predecessors (CR-pred, CCR-pred,
    // forward-from-west); a non-empty, concrete count.
    check(got.size() == 3, "centre-east state has three predecessors on an open grid");
}

// ---- rows*cols != map.size() is rejected -------------------------------------

void dimension_mismatch_rejected() {
    bool threw = false;
    try {
        const std::vector<int> bad(3, 0);          // size 3
        atlas::MapView::validated(2, 2, bad);      // 2*2 == 4 != 3
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    check(threw, "MapView rejects rows*cols != map.size()");

    bool threw_neg = false;
    try {
        const std::vector<int> m(0);
        atlas::MapView::validated(-1, 2, m);
    } catch (const std::invalid_argument&) {
        threw_neg = true;
    }
    check(threw_neg, "MapView rejects a negative dimension");

    // A matching size is accepted.
    bool ok = true;
    try {
        const std::vector<int> good(6, 0);
        atlas::MapView::validated(2, 3, good);
    } catch (...) {
        ok = false;
    }
    check(ok, "MapView accepts rows*cols == map.size()");
}

// ---- state packing round-trip ------------------------------------------------

void state_packing_roundtrip() {
    const std::vector<int> map(9, 0);
    const OrientedTopology t = build_topo(3, 3, map);
    check(t.free_cell_count() == 9, "3x3 open grid has 9 free cells");
    check(t.state_count() == 36, "3x3 open grid has 36 oriented states");
    for (int fi = 0; fi < t.free_cell_count(); ++fi) {
        for (int o = 0; o < atlas::kOrientationCount; ++o) {
            const int s = t.state_id(fi, o);
            check(t.state_free_index(s) == fi, "state_free_index inverts state_id");
            check(t.state_orientation(s) == o, "state_orientation inverts state_id");
            check(t.cell_of_free(fi) == t.state_cell(s), "state_cell matches cell_of_free");
        }
    }
}

// ---- EXHAUSTIVE tiny maps: match an independent orientation.h reference -------

void exhaustive_tiny_maps() {
    const int dims[][2] = {{1, 1}, {1, 2}, {2, 1}, {1, 3}, {3, 1},
                           {2, 2}, {2, 3}, {3, 2}, {3, 3}};
    long long total_forward_edges = 0;
    long long total_states = 0;
    int transition_mismatch = 0;
    int reverse_mismatch = 0;
    int index_mismatch = 0;
    int comp_mismatch = 0;
    int compcount_mismatch = 0;
    int edgecount_mismatch = 0;

    for (const auto& d : dims) {
        const int rows = d[0];
        const int cols = d[1];
        const int cells = rows * cols;
        for (int pat = 0; pat < (1 << cells); ++pat) {
            std::vector<int> map(cells, 0);
            for (int c = 0; c < cells; ++c) map[c] = ((pat >> c) & 1) ? 1 : 0;

            // Reference dense free mapping (ascending cell order), mirroring the
            // topology's own construction so ids are directly comparable.
            std::vector<int> foc(cells, -1);
            std::vector<int> cof;
            for (int c = 0; c < cells; ++c)
                if (map[c] != 1) { foc[c] = static_cast<int>(cof.size()); cof.push_back(c); }
            const int free = static_cast<int>(cof.size());
            const int sc = free * atlas::kOrientationCount;
            total_states += sc;

            const OrientedTopology t = build_topo(rows, cols, map);
            if (t.free_cell_count() != free) ++index_mismatch;

            for (int c = 0; c < cells; ++c) {
                if (t.free_index_of(c) != foc[c]) ++index_mismatch;
                if (t.is_free(c) != (map[c] != 1)) ++index_mismatch;
            }
            for (int fi = 0; fi < free; ++fi)
                if (t.cell_of_free(fi) != cof[fi]) ++index_mismatch;

            long long this_edges = 0;
            std::vector<std::vector<int>> exp_pred(sc);
            for (int s = 0; s < sc; ++s) {
                const int fi = s >> 2;
                const int o = s & 3;
                if (t.state_free_index(s) != fi) ++index_mismatch;
                if (t.state_orientation(s) != o) ++index_mismatch;
                if (t.state_cell(s) != cof[fi]) ++index_mismatch;
                if (t.state_id(fi, o) != s) ++index_mismatch;

                const int cr_ref = (fi << 2) | atlas::turn_cw(o);
                const int ccr_ref = (fi << 2) | atlas::turn_ccw(o);
                if (t.cr_successor(s) != cr_ref) ++transition_mismatch;
                if (t.ccr_successor(s) != ccr_ref) ++transition_mismatch;

                int fw_ref = kInv;
                const int loc = cof[fi];
                if (atlas::forward_legal(loc, o, rows, cols)) {
                    const int nb = loc + atlas::forward_delta(o, cols);
                    if (foc[nb] != -1) fw_ref = (foc[nb] << 2) | o;
                }
                if (t.forward_successor(s) != fw_ref) ++transition_mismatch;
                if (fw_ref != kInv) { ++this_edges; ++total_forward_edges; }

                exp_pred[cr_ref].push_back(s);
                exp_pred[ccr_ref].push_back(s);
                if (fw_ref != kInv) exp_pred[fw_ref].push_back(s);
            }
            if (t.forward_edge_count() != static_cast<int>(this_edges)) ++edgecount_mismatch;

            for (int ts = 0; ts < sc; ++ts) {
                const auto pr = t.predecessors(ts);
                std::vector<int> got(pr.begin, pr.end);
                std::sort(got.begin(), got.end());
                std::vector<int> exp = exp_pred[ts];
                std::sort(exp.begin(), exp.end());
                if (got != exp) ++reverse_mismatch;
            }

            // Reference components via union-find over symmetric free adjacency.
            std::vector<int> uf(free);
            for (int i = 0; i < free; ++i) uf[i] = i;
            auto find = [&uf](int x) {
                while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; }
                return x;
            };
            auto uni = [&](int a, int b) { uf[find(a)] = find(b); };
            for (int fi = 0; fi < free; ++fi) {
                const int loc = cof[fi];
                for (int o = 0; o < atlas::kOrientationCount; ++o) {
                    if (!atlas::forward_legal(loc, o, rows, cols)) continue;
                    const int nb = loc + atlas::forward_delta(o, cols);
                    if (foc[nb] != -1) uni(fi, foc[nb]);
                }
            }
            int refcomp = 0;
            std::vector<int> rootid(free, -1);
            for (int fi = 0; fi < free; ++fi) {
                const int r = find(fi);
                if (rootid[r] == -1) rootid[r] = refcomp++;
            }
            if (t.component_count() != refcomp) ++compcount_mismatch;
            for (int a = 0; a < free; ++a)
                for (int b = a + 1; b < free; ++b) {
                    const bool same_ref = (find(a) == find(b));
                    const bool same_topo =
                        (t.component_of_free(a) == t.component_of_free(b));
                    if (same_ref != same_topo) ++comp_mismatch;
                }
        }
    }

    std::printf(
        "oriented_topology: exhaustive: enumerated_states=%lld forward_edges=%lld\n",
        total_states, total_forward_edges);
    check(transition_mismatch == 0, "exhaustive: CR/CCR/FW transition set matches orientation.h reference");
    check(reverse_mismatch == 0, "exhaustive: reverse predecessors are the exact inverse of successors");
    check(index_mismatch == 0, "exhaustive: free-index/state-packing round-trips");
    check(comp_mismatch == 0, "exhaustive: component partition matches reference");
    check(compcount_mismatch == 0, "exhaustive: component count matches reference");
    check(edgecount_mismatch == 0, "exhaustive: forward_edge_count matches the counted edges");
    check(total_forward_edges > 0, "exhaustive: positive forward edges exist (no all-empty false pass)");
}

}  // namespace

int main() {
    forward_four_directions();
    row_wrap_rejected();
    forward_into_wall_absent();
    turn_edges_present();
    disconnected_components();
    reverse_predecessors_dedicated();
    dimension_mismatch_rejected();
    state_packing_roundtrip();
    exhaustive_tiny_maps();

    if (g_fail != 0) {
        std::fprintf(stderr, "oriented_topology: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("oriented_topology: OK (%d checks)\n", g_checks);
    return 0;
}
