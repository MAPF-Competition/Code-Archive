// Unit test for space-time junction reservation scheduling
// (src/dp_fork/junction_reservation.h). NOVEL_ARCHITECTURE_PROPOSALS.md 5.2.
//
// Contract: the degree>=3 cells are junctions; two agents entering the SAME
// junction this tick are ordered by priority (the lower one is HELD, i.e. WAITs
// -- never reordered, so the executor's acyclic invariant is preserved); a
// head-on swap across a junction edge is denied; agents entering DIFFERENT
// junctions or plain corridor cells flow freely. A held agent only WAITs, which
// is always collision-safe.
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "junction_reservation.h"

namespace J = DPFork::JuncReserve;

// The centre of a plus/cross is a degree-4 junction; the arms are not.
static void test_junction_detection() {
    std::vector<std::uint8_t> walk = {0, 1, 0, 1, 1, 1, 0, 1, 0};
    std::vector<std::uint8_t> j = J::junction_cells(3, 3, walk);
    assert(j[4] == 1);                                   // centre, degree 4
    assert(j[1] == 0 && j[3] == 0 && j[5] == 0 && j[7] == 0);  // arms, degree 1
    std::printf("  junction_detection: OK\n");
}

// The reservation Board primitive: a (cell,t) tile is exclusive; the same agent
// may re-book it; a different t is a different tile; edges are undirected.
static void test_board_primitive() {
    J::Board b;
    assert(b.book_vertex(0, 42, 1));       // free -> granted
    assert(!b.book_vertex(1, 42, 1));      // taken by 0 -> denied
    assert(b.book_vertex(0, 42, 1));       // same agent -> granted
    assert(b.book_vertex(1, 42, 2));       // different time -> granted
    assert(b.book_edge(0, 10, 11, 1));     // free edge -> granted
    assert(!b.book_edge(1, 11, 10, 1));    // opposite crossing, same t -> denied
    assert(b.book_edge(2, 10, 11, 2));     // different time -> granted
    assert(b.book_edge(3, 5, 5, 1));       // a wait crosses no edge -> granted
    std::printf("  board_primitive: OK\n");
}

// Two agents want the same junction next tick: the higher-priority one proceeds,
// the lower-priority one is held -- and it flips when the order flips.
static void test_same_junction_priority() {
    std::vector<std::uint8_t> is_j(100, 0);
    is_j[50] = 1;  // cell 50 is a junction
    std::vector<std::vector<int>> paths = {{10, 50}, {90, 50}};  // both -> 50
    J::Decision d0 = J::schedule(is_j, paths, {0, 1}, 8);
    assert(d0.hold[0] == 0 && d0.hold[1] == 1 && d0.held == 1);
    assert(d0.junction_entries == 2);
    J::Decision d1 = J::schedule(is_j, paths, {1, 0}, 8);
    assert(d1.hold[1] == 0 && d1.hold[0] == 1 && d1.held == 1);
    std::printf("  same_junction_priority: OK\n");
}

// A head-on swap across a junction edge (both cells junctions) is denied to the
// lower-priority agent by the edge reservation.
static void test_swap_edge() {
    std::vector<std::uint8_t> is_j(100, 0);
    is_j[50] = 1;
    is_j[51] = 1;  // adjacent junctions
    std::vector<std::vector<int>> paths = {{50, 51}, {51, 50}};  // swap
    J::Decision d = J::schedule(is_j, paths, {0, 1}, 8);
    assert(d.hold[0] == 0 && d.hold[1] == 1);  // agent 1 loses the swap edge
    std::printf("  swap_edge: OK\n");
}

// Two agents entering DIFFERENT junctions do not contend -- both proceed.
static void test_independent_junctions() {
    std::vector<std::uint8_t> is_j(100, 0);
    is_j[50] = 1;
    is_j[60] = 1;
    std::vector<std::vector<int>> paths = {{10, 50}, {20, 60}};
    J::Decision d = J::schedule(is_j, paths, {0, 1}, 8);
    assert(d.hold[0] == 0 && d.hold[1] == 0 && d.held == 0);
    std::printf("  independent_junctions: OK\n");
}

// Moves into NON-junction cells are never held -- the junction scheduler leaves
// ordinary corridor flow to the executor. (Even two agents into one plain cell:
// the executor, not this layer, resolves that.)
static void test_non_junction_free_flow() {
    std::vector<std::uint8_t> is_j(100, 0);  // no junctions at all
    std::vector<std::vector<int>> paths = {{10, 50}, {90, 50}};  // same plain cell
    J::Decision d = J::schedule(is_j, paths, {0, 1}, 8);
    assert(d.hold[0] == 0 && d.hold[1] == 0 && d.held == 0);
    assert(d.junction_entries == 0);
    std::printf("  non_junction_free_flow: OK\n");
}

static void test_determinism() {
    std::vector<std::uint8_t> is_j(100, 0);
    is_j[50] = 1;
    std::vector<std::vector<int>> paths = {{10, 50}, {90, 50}, {30, 50}};
    J::Decision a = J::schedule(is_j, paths, {0, 1, 2}, 8);
    J::Decision b = J::schedule(is_j, paths, {0, 1, 2}, 8);
    assert(a.hold == b.hold && a.held == b.held);
    // With three agents onto one junction, exactly one (the highest priority)
    // proceeds; the other two are held.
    assert(a.hold[0] == 0 && a.hold[1] == 1 && a.hold[2] == 1);
    std::printf("  determinism: OK\n");
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "gates_off") == 0) {
        assert(!J::enabled());
        std::printf("  gates_off: OK\n");
        return 0;
    }
    if (argc > 1 && std::strcmp(argv[1], "gates_on") == 0) {
        assert(J::enabled());
        assert(J::horizon() >= 1);
        std::printf("  gates_on: OK\n");
        return 0;
    }
    test_junction_detection();
    test_board_primitive();
    test_same_junction_priority();
    test_swap_edge();
    test_independent_junctions();
    test_non_junction_free_flow();
    test_determinism();
    std::printf("junction_reservation: ALL OK\n");
    return 0;
}
