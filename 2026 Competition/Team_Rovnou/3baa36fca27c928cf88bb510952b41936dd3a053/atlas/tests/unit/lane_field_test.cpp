// P4a RED -- A LANE THAT STRANDS A ROBOT IS A WALL WITH BETTER MANNERS.
// Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS PINS (measured, fulfill-2500). One-way aisles are the right answer to
// CONTENDED -- 18.8% of every actionable agent-tick on fulfill is a robot that could not move
// because another wanted the same cell, and in a one-wide aisle carrying traffic BOTH WAYS
// that is a head-on, which PIBT structurally cannot fix. It can push a blocker forward; it
// cannot push a robot coming AT it.
//
// The first version assigned directions by ROW PARITY, and it took fulfill from 470 tasks to
// 71 and made contention WORSE. Looking at the map shows why in one glance: every horizontal
// aisle in that warehouse sits on an ODD row -- the even rows are the wall/shelf bands. So
// `row % 2 == 0 ? east : west` gave EVERY aisle the same direction, and a robot that needed
// to travel east had no legal way to do it ANYWHERE ON THE MAP. The parity of a row is not a
// property of the corridor system; it is a coincidence of where the walls happen to be.
//
// No task count was needed to catch that. The map itself says it, and so does this test.
//
// Properties pinned here:
//   1. THE ONE THAT MATTERS. Aisles alternate by their ORDER, not by their row -- so a map
//      whose aisles all sit on odd rows does NOT come out uniformly one-way.
//   2. STRONG CONNECTIVITY IS PROVED, NOT ASSUMED. Following lanes ONLY, every free cell can
//      still reach every other. A robot never has to go the wrong way to get anywhere.
//   3. AND IF IT CANNOT BE PROVED, THE LANES ARE DROPPED. A lane system that strands anyone
//      is worse than none, so it is thrown away rather than shipped as a trap.
//   4. JUNCTIONS AND DEAD ENDS CARRY NO LANE. Forbidding a turn at a junction cuts the graph
//      in half; a dead end must be enterable and leavable.
//   5. THE PENALTY IS A BIAS, NOT A BAN -- a robot whose only route is against the flow can
//      still take it, at a price.
#include <cstdio>
#include <vector>

#include "geom/box_motion.h"
#include "route/lane_field.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

// THE WAREHOUSE'S REAL SHAPE, IN MINIATURE -- and getting this fixture right is itself one of
// the findings.
//
// The first version put a ONE-WIDE cross-aisle at each end of the shelf rows. That map cannot
// be laned at all, and the reason is worth stating: an eastbound aisle arrives at the right
// wall, and the only way onward is the right-hand column -- which the alternation has pointed
// NORTH. The robot is in a corner with no legal exit, so strong connectivity fails, and the
// builder (correctly) refuses. The test only ever passed because the builder used to fall back
// to Robbins' DFS orientation, which IS connected and which was measured at fulfill 470 -> 186.
// The fixture was silently testing the arm we know loses.
//
// A real warehouse has WIDE cross-aisles (two cells or more) at the ends. Those are junctions,
// not one-wide runs, so they carry NO lane and stay free in both directions -- and THAT is what
// lets the one-way aisles between them form a strongly connected system. So:
//
//   col:  0 1 2 3 4 5 6 7 8
//   r0    . . . . . . . . .    <- aisle (c2..c6 is the one-wide run)
//   r1    . . @ @ @ @ @ . .       shelf block
//   r2    . . . . . . . . .    <- aisle
//   r3    . . @ @ @ @ @ . .
//   r4    . . . . . . . . .    <- aisle
//   r5    . . @ @ @ @ @ . .
//   r6    . . . . . . . . .    <- aisle
//         ^^^^                 ^^^^  two-wide cross-aisles: junctions, never laned
//
// Every aisle sits on an EVEN row, which is what makes this the fixture that catches a
// parity-of-row scheme: it would point all four of them the same way, and no robot could ever
// cross the map in the other direction.
struct Warehouse {
    static constexpr int kRows = 7;
    static constexpr int kCols = 9;
    std::vector<int> map;
    Warehouse() : map(kRows * kCols, 0) {
        for (int r : {1, 3, 5}) {
            for (int c = 2; c <= 6; ++c) map[r * kCols + c] = 1;   // the shelf blocks
        }
    }
    atlas::GridView view() const { return atlas::GridView{kRows, kCols, &map}; }
};

// 1 + 2: aisles alternate by ORDER, and the result is PROVED traversable.
void test_aisles_alternate_by_order_not_by_row() {
    const Warehouse w;
    atlas::LaneField lanes;
    lanes.build(w.view());

    check(lanes.corridor_cells() > 0, "the aisles ARE detected as one-wide runs");
    check(lanes.connected(),
          "STRONG CONNECTIVITY: following lanes ONLY, every free cell reaches every other");
    check(lanes.alternating(),
          "and it is the ALTERNATING orientation that proved -- not the DFS fallback, which no "
          "longer exists, and which was measured at fulfill 470 -> 186");

    // THE ASSERTION THE FIRST VERSION FAILED. All four aisles sit on EVEN rows, so a
    // parity-of-row scheme gives every one of them the SAME direction and the fleet can never
    // travel the other way across the map. Sample the middle of each aisle (col 4), which is a
    // genuine one-wide run cell.
    bool east = false;
    bool west = false;
    for (int r : {0, 2, 4, 6}) {
        const int d = lanes.lane_of(r * Warehouse::kCols + 4);
        if (d == 0) east = true;
        if (d == 2) west = true;
    }
    check(east && west,
          "the aisles carry BOTH directions -- a parity-of-row scheme would make every one of "
          "them the same, because they all sit on even rows, and no robot could ever come back");
}

// 4: junctions carry no lane. The two-wide cross-aisles at the ends are the whole reason this
// warehouse CAN be laned, and one-waying them would undo it.
void test_junctions_and_dead_ends_carry_no_lane() {
    const Warehouse w;
    atlas::LaneField lanes;
    lanes.build(w.view());
    for (int r = 0; r < Warehouse::kRows; ++r) {
        for (int c : {0, 1, 7, 8}) {
            check(lanes.lane_of(r * Warehouse::kCols + c) == atlas::LaneField::kNone,
                  "the two-wide cross-aisle carries NO lane -- it is what the one-way aisles "
                  "turn around in, and one-waying it would strand them");
        }
    }
}

// 3: a lane system that cannot be proved traversable is DROPPED, not shipped.
void test_unprovable_lanes_are_dropped() {
    // A single dead-end corridor hanging off a room. Any one-way rule on it strands whatever
    // goes in -- so the builder must refuse to lane it, or refuse to lane at all.
    //
    //   r0  . . . @
    //   r1  . . . @
    //   r2  @ . @ @     <- a one-wide stub
    //   r3  @ . @ @
    constexpr int R = 4;
    constexpr int C = 4;
    std::vector<int> m(R * C, 1);
    for (int c = 0; c < 3; ++c) {
        m[0 * C + c] = 0;
        m[1 * C + c] = 0;
    }
    m[2 * C + 1] = 0;
    m[3 * C + 1] = 0;
    const atlas::GridView g{R, C, &m};
    atlas::LaneField lanes;
    lanes.build(g);

    // Either it laned nothing, or what it laned is provably traversable. What it may NEVER
    // do is hand back lanes that strand a robot in the stub.
    check(lanes.empty() || lanes.connected(),
          "lanes that cannot be PROVED traversable are dropped -- a lane that strands a robot "
          "is a wall with better manners");
    if (!lanes.empty()) {
        check(lanes.lane_of(3 * C + 1) == atlas::LaneField::kNone,
              "a dead end carries no lane: it has to be enterable AND leavable");
    }
}

// 3b: AND THERE IS NO DEGRADED MODE. If the alternating orientation cannot be PROVED
// strongly connected, the lanes are DROPPED -- the builder must never quietly fall back to
// Robbins' DFS orientation.
//
// This is not fastidiousness. The DFS orientation IS strongly connected (that is Robbins'
// theorem, and it is why it looked like a safe fallback), and it was measured on fulfill at
// 470 -> 186 tasks: a 60% LOSS, because every return trip became a tour of the whole DFS
// cycle instead of one aisle. So "strongly connected" is NOT the property that makes a lane
// system safe to ship, and a fallback to it would hand a HIDDEN map -- one whose alternation
// happens not to prove -- the exact arm we already know loses. A mechanism with no proof is
// OFF, not degraded.
//
// The invariant, stated so it cannot be satisfied by accident: every lane cell that survives
// build() belongs to a system that was proved BOTH strongly connected AND alternating.
void test_unproved_alternation_is_dropped_not_degraded() {
    // Every map the builder is given must satisfy the invariant, whatever its shape. Rather
    // than hand-craft one map whose alternation fails (which pins one case and proves the
    // rule for none), sweep a family and assert the invariant on all of them.
    const int shapes[][2] = {{7, 9}, {5, 5}, {9, 7}, {4, 11}, {11, 4}, {6, 6}};
    for (const auto& sh : shapes) {
        const int R = sh[0];
        const int C = sh[1];
        // A pseudo-random obstacle field: deterministic, and varied enough that some of these
        // maps will have corridor systems whose alternation does NOT prove.
        std::vector<int> m(static_cast<std::size_t>(R * C), 0);
        unsigned int x = 2463534242u ^ static_cast<unsigned int>(R * 31 + C);
        for (int i = 0; i < R * C; ++i) {
            x ^= x << 13; x ^= x >> 17; x ^= x << 5;
            m[static_cast<std::size_t>(i)] = (x % 100u) < 30u ? 1 : 0;
        }
        const atlas::GridView g{R, C, &m};
        atlas::LaneField lanes;
        lanes.build(g);

        // THE INVARIANT. Lanes exist ONLY when the alternating orientation was proved.
        check(lanes.empty() || (lanes.alternating() && lanes.connected()),
              "a lane cell exists ONLY inside a system proved strongly connected AND "
              "alternating -- there is no fallback to the -60% DFS orientation");
        // And when the proof fails, the map is left EXACTLY as it was: no lane, anywhere.
        if (!lanes.alternating()) {
            check(lanes.corridor_cells() == 0,
                  "an unproved alternation leaves ZERO lane cells: OFF, not degraded");
        }
    }
}

// 3c: A WALLED-OFF POCKET MUST NOT VETO THE WHOLE MAP.
//
// The proof used to seed ONE forward/backward sweep from the FIRST free cell and demand that it
// reach EVERY free cell on the grid. That is not strong connectivity of the lane system -- it is
// strong connectivity of the lane system AND connectivity of the map, conflated. A map with a
// single walled-off pocket -- a cell no robot can ever occupy or reach -- can therefore NEVER
// satisfy it, and every lane is silently thrown away no matter how good it is.
//
// This is not hypothetical. iron-mini has 47 connected components: 2,109,360 cells in the main
// one and 108,399 stranded in pockets. Its lanes were being dropped for a reason that has
// nothing to do with lanes. And the danger is entirely in the maps we HAVE NOT SEEN: today's
// warehouse happens to be one clean component, so the bug is invisible -- but a hidden warehouse
// with one bricked-up corner would forfeit the whole +63.6%, and the log would say lane_ok=0 and
// nothing else.
//
// The right question is per COMPONENT: within each region a robot could actually be in, can it
// still get everywhere following lanes?
void test_a_walled_off_pocket_does_not_veto_the_lanes() {
    // A perfectly good laneable warehouse... plus one sealed cell in the corner that no robot
    // can ever reach. The lanes in the warehouse are unaffected by it and must survive.
    Warehouse w;
    atlas::LaneField before;
    before.build(w.view());
    check(!before.empty() && before.alternating(),
          "the warehouse lanes exist and prove, before the pocket is added");
    const long long cells_before = before.corridor_cells();

    // Seal (0,0) off: wall its two neighbours. It is now a component of exactly one cell, which
    // no robot can enter and none can leave.
    w.map[0 * Warehouse::kCols + 1] = 1;
    w.map[1 * Warehouse::kCols + 0] = 1;

    atlas::LaneField after;
    after.build(w.view());
    check(after.corridor_cells() > 0,
          "A WALLED-OFF POCKET MUST NOT VETO THE MAP: one unreachable cell in a corner cannot "
          "be a reason to throw away every lane in the warehouse");
    check(after.alternating() && after.connected(),
          "and the proof still holds -- it is asked per COMPONENT, of the regions a robot can "
          "actually be in");
    check(after.corridor_cells() >= cells_before - Warehouse::kCols,
          "and essentially all of the lanes survive");
}

// 5: the penalty is a bias, never a ban.
void test_penalty_is_a_bias() {
    const Warehouse w;
    atlas::LaneField lanes;
    lanes.build(w.view());
    int laned = -1;
    for (int c = 0; c < Warehouse::kRows * Warehouse::kCols; ++c) {
        if (lanes.lane_of(c) != atlas::LaneField::kNone) {
            laned = c;
            break;
        }
    }
    check(laned >= 0, "the fixture has a lane to test");
    if (laned < 0) return;
    const int lane = lanes.lane_of(laned);
    const int against = (lane + 2) % 4;
    check(lanes.cost(laned, lane, 10) == 0, "with the flow is free");
    check(lanes.cost(laned, against, 10) == 10, "against the flow costs the penalty");
    check(lanes.cost(laned, against, 0) == 0, "a penalty of zero disables the lane entirely");
    // and it is FINITE: a robot whose only route is the wrong way can still take it.
    check(lanes.cost(laned, against, 10) < (1LL << 40),
          "the penalty is a BIAS, never a ban -- a ban is a wall");
}

}  // namespace

int main() {
    test_aisles_alternate_by_order_not_by_row();
    test_junctions_and_dead_ends_carry_no_lane();
    test_unprovable_lanes_are_dropped();
    test_unproved_alternation_is_dropped_not_degraded();
    test_a_walled_off_pocket_does_not_veto_the_lanes();
    test_penalty_is_a_bias();

    if (failures != 0) {
        std::printf("lane_field_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("lane_field_test: OK\n");
    return 0;
}
