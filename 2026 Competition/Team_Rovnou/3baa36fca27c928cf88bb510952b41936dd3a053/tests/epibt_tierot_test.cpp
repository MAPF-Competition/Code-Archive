// Unit test for the OP2 tie-level rotation-aware objective
// (src/dp_fork/epibt_tierot.h). docs/OP_TRACK_PLAN.md OP2.
//
// The OP1 discriminator proved EPIBT's distance-only op acceptance leaves a
// modest, openness-monotone rotation headroom (rand 6.7% / warehouse 0.6%):
// among ops that TIE on distance it can pick a rotation-heavier one. OP2 breaks
// distance ties by rotation -- and ONLY ties, so it can never pick a worse-
// distance endpoint (the "iron failure mode" the shipped straight_op guard
// avoids by pricing rotation only under flow pressure). tierot_key keeps the
// distance key dominant and folds rotation into a sub-unit tie-break.
//
// Framework-free: `g++ -std=c++17 -O2 tests/epibt_tierot_test.cpp`.
#include <cassert>
#include <iostream>

#include "../src/dp_fork/epibt_tierot.h"

using namespace DPFork;

namespace {
int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; \
    std::cerr << "FAIL " << __LINE__ << ": " #c "\n"; } } while (0)

void t_distance_dominates() {
    // A closer endpoint (score 100) must always beat a farther one (score 101),
    // regardless of rotation -- rotation is ONLY a tie-break, never overrides
    // distance (the iron-failure-mode guard).
    CHECK(EpibtTierot::tierot_key(100, 3) < EpibtTierot::tierot_key(101, 0));
    CHECK(EpibtTierot::tierot_key(100, 0) < EpibtTierot::tierot_key(101, 0));
}

void t_rotation_breaks_ties() {
    // Equal distance -> fewer rotations sorts first.
    CHECK(EpibtTierot::tierot_key(100, 0) < EpibtTierot::tierot_key(100, 1));
    CHECK(EpibtTierot::tierot_key(100, 1) < EpibtTierot::tierot_key(100, 2));
    CHECK(EpibtTierot::tierot_key(100, 0) < EpibtTierot::tierot_key(100, 3));
}

void t_rotation_clamped() {
    // Rotation is clamped to [0,3] so it always fits the sub-unit and can never
    // spill into the distance decade.
    CHECK(EpibtTierot::tierot_key(100, 5) == EpibtTierot::tierot_key(100, 3));
    CHECK(EpibtTierot::tierot_key(100, -1) == EpibtTierot::tierot_key(100, 0));
}

void t_monotone_in_distance() {
    // Strictly increasing in score_key for any fixed rotation.
    CHECK(EpibtTierot::tierot_key(0, 3) < EpibtTierot::tierot_key(1, 0));
    CHECK(EpibtTierot::tierot_key(999, 0) < EpibtTierot::tierot_key(1000, 0));
}

void t_gate_default_off() {
    // Unset -> OFF (the whole hook is skipped, ranking byte-identical).
    CHECK(EpibtTierot::enabled() == false);
}
}  // namespace

int main() {
    t_distance_dominates();
    t_rotation_breaks_ties();
    t_rotation_clamped();
    t_monotone_in_distance();
    t_gate_default_off();
    if (fails) { std::cerr << "epibt_tierot_test: " << fails << " FAILED\n"; return 1; }
    std::cout << "epibt_tierot_test: all checks passed\n";
    return 0;
}
