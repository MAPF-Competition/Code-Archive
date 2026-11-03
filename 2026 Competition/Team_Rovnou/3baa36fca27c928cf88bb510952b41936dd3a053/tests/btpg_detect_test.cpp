// Pins the geometric-BTPG detection core (src/dp_fork/btpg_detect.h): the
// agent-level dependency graph + acyclicity guard (incl. chaining), the
// geometric both-orders-clear certificate, and their combination into
// is_switchable. These are the per-episode-detector invariants that keep the
// lever safe: a pair is marked switchable ONLY when reversing is collision-free
// AND deadlock-free; everything else falls back to base TPG (no-worse).
// Std-only + geom_collision.h; compiled by `make test-standalone`.
#include <cassert>
#include <cstdio>
#include <vector>

#include "../src/dp_fork/btpg_detect.h"

namespace B = DPFork::BTPG;
namespace G = DPFork::Geom;

namespace {

constexpr float kSize = 1.0f;
B::CrossingRole role(G::BoxMotion mv, G::BoxMotion hd) { return {mv, hd}; }
G::BoxMotion held(float c, float r) { return {c, r, c, r, kSize}; }
G::BoxMotion step(float c, float r, float c2, float r2) {
    return {c, r, c2, r2, kSize};
}

// ---- DepGraph reachability ------------------------------------------------
void test_reaches() {
    B::DepGraph g;
    g.add_edge(1, 2);
    g.add_edge(2, 3);
    assert(g.reaches(1, 1));          // self
    assert(g.reaches(1, 2));
    assert(g.reaches(1, 3));          // transitive
    assert(!g.reaches(3, 1));         // directed: no back edge
    assert(!g.reaches(2, 1));
    assert(!g.reaches(1, 9));         // absent node
    std::printf("(1) DepGraph.reaches directed + transitive: OK\n");
}

// ---- acyclicity guard -----------------------------------------------------
void test_reversal_keeps_acyclic() {
    // No path from the jumped head Y(=2) to the promoted X(=5) => reversing
    // (promote 5 past 2) cannot close a cycle => allowed.
    B::DepGraph g;
    assert(B::reversal_keeps_acyclic(g, /*promoted=*/5, /*jumped=*/{2}));
    // Now Y can reach X (2->...->5): promoting 5 past 2 adds 5->2, closing
    // 5->2->...->5 => must REFUSE.
    g.add_edge(2, 7);
    g.add_edge(7, 5);
    assert(!B::reversal_keeps_acyclic(g, 5, {2}));
    // Multiple jumped agents: refuse if ANY can reach the promoted.
    assert(!B::reversal_keeps_acyclic(g, 5, {9, 2}));  // 2 reaches 5
    assert(B::reversal_keeps_acyclic(g, 5, {9, 8}));   // neither reaches 5
    std::printf("(2) reversal_keeps_acyclic refuses cycle-closing reversals: OK\n");
}

void test_chaining_via_switch_edges() {
    // Two candidates. Edges M2(20)->X1(11) and M1(12)->X2(22) exist; X2's switch
    // jumps M2. Initially M2 cannot reach X2 => candidate 2 allowed. The FIRST
    // switch (promote X1 past M1) folds a new edge X1->M1 into the graph; now
    // M2 ->X1 ->M1 ->X2 reaches X2, so candidate 2 must flip to REFUSED.
    B::DepGraph g;
    g.add_edge(20, 11);  // M2 -> X1
    g.add_edge(12, 22);  // M1 -> X2
    assert(B::reversal_keeps_acyclic(g, /*promoted X2=*/22, /*jumped M2=*/{20}));
    g.add_edge(11, 12);  // switch_edge from granting candidate 1 (X1 past M1)
    assert(!B::reversal_keeps_acyclic(g, 22, {20}));  // now chained-reachable
    std::printf("(3) chaining: folded switch_edge flips a later switch to refused: OK\n");
}

// ---- geometric both-orders-clear ------------------------------------------
void test_both_orders_clear_clean_crossing() {
    // Crossing v=(1,1). A from west held at (0,1), moves E into v. B from north
    // held at (1,0), moves S into v. Each move clears the OTHER's held cell
    // (boxes only touch), so either passing order is safe => switchable geom.
    B::CrossingRole a = role(step(0, 1, 1, 1), held(0, 1));
    B::CrossingRole b = role(step(1, 0, 1, 1), held(1, 0));
    assert(B::both_orders_clear(a, b));
    std::printf("(4) both-orders-clear clean crossing: OK\n");
}

void test_both_orders_blocked_when_occupant_on_crossing() {
    // B sits ON the crossing cell (1,1) while A tries to move E into it: A's
    // sweep overlaps B's box => "A-first, B-held" collides => NOT switchable.
    B::CrossingRole a = role(step(0, 1, 1, 1), held(0, 1));
    B::CrossingRole b = role(step(1, 1, 2, 1), held(1, 1));
    assert(!B::both_orders_clear(a, b));
    std::printf("(4) occupant-on-crossing blocks switch: OK\n");
}

// ---- combination ----------------------------------------------------------
void test_is_switchable_combines_geometry_and_acyclicity() {
    B::CrossingRole a = role(step(0, 1, 1, 1), held(0, 1));
    B::CrossingRole b = role(step(1, 0, 1, 1), held(1, 0));
    // geom-clear AND acyclic => switchable.
    B::DepGraph g;
    assert(B::is_switchable(a, b, g, /*promoted=*/1, /*jumped=*/{2}));
    // geom-clear but reversal would deadlock => NOT switchable.
    g.add_edge(2, 1);  // jumped head 2 reaches promoted 1
    assert(!B::is_switchable(a, b, g, 1, {2}));
    // acyclic but geom-blocked => NOT switchable.
    B::CrossingRole b_block = role(step(1, 1, 2, 1), held(1, 1));
    B::DepGraph g2;
    assert(!B::is_switchable(a, b_block, g2, 1, {2}));
    std::printf("(5) is_switchable = geometry AND acyclicity: OK\n");
}

}  // namespace

int main() {
    test_reaches();
    test_reversal_keeps_acyclic();
    test_chaining_via_switch_edges();
    test_both_orders_clear_clean_crossing();
    test_both_orders_blocked_when_occupant_on_crossing();
    test_is_switchable_combines_geometry_and_acyclicity();
    std::printf("btpg_detect test passed\n");
    return 0;
}
