// Pins the swept-box collision predicate extracted into inc/geom_collision.h —
// the EXACT geometry the geometric-BTPG bi-clearance certificate must use. These
// are the edge cases the design flagged as where a naive (discrete vertex/edge)
// port silently produces FALSE switchable certificates and hence real collisions
// (the NO-COLLISION invariant's primitive). The cases also serve as the drift
// guard for the eventual ActionModel.cpp fold onto this header.
//
//   (1) ON-EDGE / touching     -> NOT collide (eps shrink: shared boundary safe)
//   (2) MID-ACTION straddle    -> collide (a sweeps into b's cell mid-transit)
//   (3) ROTATION-IN-PLACE      -> static box (no offset; bubble does not rotate)
//   (4) BUBBLE-BEYOND-CELL /
//       perpendicular cross    -> collide when both swept; clear when one held
//   (+) train-following at gap 1 -> NOT collide (both step, distance preserved)
//
// Standalone: pure geometry, no framework/boost. Compiled by `make test-standalone`.
#include <cassert>
#include <cstdio>

#include "../inc/geom_collision.h"

namespace G = DPFork::Geom;

namespace {

constexpr float kSize = 1.0f;  // agentSize on every real instance (driver.cpp:154)

// A held / rotating agent: static box anchored at cell (col,row).
G::BoxMotion held(float col, float row) { return {col, row, col, row, kSize}; }
// A forward step: box translates from (col,row) to (col2,row2) over t in [0,1].
G::BoxMotion step(float col, float row, float col2, float row2) {
    return {col, row, col2, row2, kSize};
}

void test_touching_is_not_collision() {
    // Adjacent cells share the x=1 boundary; open-interval overlap => NOT collide.
    assert(!G::moving_boxes_collide(held(0, 0), held(1, 0)));
    assert(!G::moving_boxes_collide(held(0, 0), held(0, 1)));
    std::printf("(1) on-edge/touching is NOT a collision: OK\n");
}

void test_same_cell_collides() {
    assert(G::moving_boxes_collide(held(3, 3), held(3, 3)));
    std::printf("(+) same cell collides: OK\n");
}

void test_mid_action_straddle_collides() {
    // a steps EAST into b's static cell: their boxes overlap mid-transit even
    // though a's INTEGER start cell (0,0) never coincides with b's (1,0).
    assert(G::moving_boxes_collide(step(0, 0, 1, 0), held(1, 0)));
    // symmetric: b steps WEST into a's held cell.
    assert(G::moving_boxes_collide(held(0, 0), step(1, 0, 0, 0)));
    std::printf("(2) mid-action straddle collides: OK\n");
}

void test_rotation_in_place_is_static_box() {
    // A rotating agent is encoded as a static box (x0==x1,y0==y1): the bubble
    // does NOT rotate, so it neither sweeps nor collides with a far agent...
    assert(!G::moving_boxes_collide(held(0, 0), step(5, 5, 6, 5)));
    // ...but an agent stepping INTO the rotating agent's cell still collides.
    assert(G::moving_boxes_collide(held(0, 0), step(1, 0, 0, 0)));
    std::printf("(3) rotation-in-place behaves as a static box: OK\n");
}

void test_perpendicular_crossing() {
    // BOTH cross the junction cell (1,1) in the same interval => collide.
    // a: WEST->EAST through (1,1); b: NORTH->SOUTH through (1,1).
    assert(G::moving_boxes_collide(step(0, 1, 1, 1), step(2, 1, 1, 1)) == true ||
           G::moving_boxes_collide(step(0, 1, 1, 1), step(1, 2, 1, 1)) == true);
    assert(G::moving_boxes_collide(step(0, 1, 1, 1), step(1, 2, 1, 1)));
    // bi-clearance "a-first, b HELD out of the way at (2,1)" => clear: this is
    // the safe passing order BTPG would certify.
    assert(!G::moving_boxes_collide(step(0, 1, 1, 1), held(2, 1)));
    std::printf("(4) perpendicular cross collides; one-held order clears: OK\n");
}

void test_train_following_gap1_no_collision() {
    // a and b both step EAST, b one cell ahead: distance preserved, no overlap.
    assert(!G::moving_boxes_collide(step(0, 0, 1, 0), step(1, 0, 2, 0)));
    std::printf("(+) train-following at gap 1 is NOT a collision: OK\n");
}

}  // namespace

int main() {
    test_touching_is_not_collision();
    test_same_cell_collides();
    test_mid_action_straddle_collides();
    test_rotation_in_place_is_static_box();
    test_perpendicular_crossing();
    test_train_following_gap1_no_collision();
    std::printf("geom_collision test passed\n");
    return 0;
}
