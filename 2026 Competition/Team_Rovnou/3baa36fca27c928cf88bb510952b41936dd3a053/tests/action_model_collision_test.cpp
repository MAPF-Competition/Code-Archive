// Unit test for the competition's continuous collision model
// (src/ActionModel.cpp moving_boxes_collide, swept-box CD, agentSize=1.0).
//
// WHAT IT SETTLES (2026-06-27): is the executor's ~51% congestion-HOLD
// "geometrically mandatory" (my earlier claim) or an executor static-snapshot
// artifact (the deep-dive claim)? The geometry decides it:
//
//   - A SAME-DIRECTION COLUMN where the leader is itself MOVING (vacating the
//     cell same-direction) advances collision-FREE in one tick, even at
//     agentSize=1.0 (relative velocity 0, the boxes stay edge-adjacent). So a
//     column-chain GO is collision-safe -> the hold is NOT geometry, it is the
//     executor reading a static tick-start TPG snapshot and popping the leader
//     only next tick.
//   - A follower into a FROZEN/stationary leader (delayed/parked, not vacating)
//     COLLIDES -> that hold IS mandatory.
//   - HEAD-ON swaps and PERPENDICULAR crosses COLLIDE -> a chain must gate to
//     same-direction columns only (the reason the naive single-site chain
//     experiment produced cycle/swap reverts).
//
// moving_boxes_collide lives in an anonymous namespace; #include the .cpp so the
// real function (not a reimplementation) is under test. BoxMotion{x0,y0,x1,y1,size};
// a box at (x,y) occupies [x,x+size] x [y,y+size]; agentSize=1.0 for every
// shipped instance (driver.cpp default 1.0; all example_problems jsons).
#include <cassert>

#include "../src/ActionModel.cpp"

// ActionModel.cpp::step() (compiled in via the #include) references Logger; we
// only exercise moving_boxes_collide. No-op stubs satisfy the linker without
// dragging in boost::log (Logger.cpp).
void Logger::log_warning(std::string) {}
void Logger::log_warning(std::string, int) {}

int main() {
    const float S = 1.0f;  // agentSize for every shipped instance
    auto box = [&](float x0, float y0, float x1, float y1) {
        return BoxMotion{x0, y0, x1, y1, S};
    };

    // ---- RECOVERABLE: same-direction column, leader MOVING (vacating) ----
    // follower (0,0)->(1,0) east, leader (1,0)->(2,0) east: 1-cell spacing kept.
    assert(!moving_boxes_collide(box(0, 0, 1, 0), box(1, 0, 2, 0)));
    // south column
    assert(!moving_boxes_collide(box(0, 0, 0, 1), box(0, 1, 0, 2)));
    // west / north columns
    assert(!moving_boxes_collide(box(2, 0, 1, 0), box(1, 0, 0, 0)));
    assert(!moving_boxes_collide(box(0, 2, 0, 1), box(0, 1, 0, 0)));
    // non-adjacent same-direction (2 cells apart) also safe
    assert(!moving_boxes_collide(box(0, 0, 1, 0), box(2, 0, 3, 0)));

    // ---- MANDATORY: follower into a FROZEN / stationary leader ----
    // leader stays put (delayed/parked) -> follower cannot enter -> collide.
    assert(moving_boxes_collide(box(0, 0, 1, 0), box(1, 0, 1, 0)));
    assert(moving_boxes_collide(box(0, 0, 0, 1), box(0, 1, 0, 1)));

    // ---- FORBIDDEN: head-on SWAP (the chain experiment's cycle source) ----
    assert(moving_boxes_collide(box(0, 0, 1, 0), box(1, 0, 0, 0)));   // E vs W
    assert(moving_boxes_collide(box(0, 0, 0, 1), box(0, 1, 0, 0)));   // S vs N

    // ---- FORBIDDEN: perpendicular CROSS into the same cell ----
    assert(moving_boxes_collide(box(0, 1, 1, 1), box(1, 0, 1, 1)));   // E + N -> (1,1)
    assert(moving_boxes_collide(box(0, 0, 1, 0), box(1, 1, 1, 0)));   // E + (down) -> (1,0)

    // ---- EDGE: two stationary boxes 1 cell apart never collide ----
    assert(!moving_boxes_collide(box(0, 0, 0, 0), box(1, 0, 1, 0)));
    // ---- EDGE: same cell, both stationary -> overlap -> collide ----
    assert(moving_boxes_collide(box(0, 0, 0, 0), box(0, 0, 0, 0)));

    return 0;
}
