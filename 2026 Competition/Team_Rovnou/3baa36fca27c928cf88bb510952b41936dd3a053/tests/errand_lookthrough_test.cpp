// RED-first unit test for ERRAND LOOK-THROUGH steer
// (docs/ERRAND_LOOKTHROUGH_PLAN.md §5). Framework-independent, mirrors the
// self-contained door_detour_test / route_eff_test convention: it pins the
// PURE decision logic (next_override_target) + the [TURNAROUND] instrument
// (route_eff turnaround). The causalPIBT integration (target swap + fallback-h)
// and OFF byte-identity are guarded structurally in
// tests/runtime_tuning_guard_test.sh (grep seam) + the full-binary build.
//
// Build: g++ -std=c++17 -I src/dp_fork tests/errand_lookthrough_test.cpp
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <vector>

#include "../src/dp_fork/errand_lookthrough.h"
#include "../src/dp_fork/route_eff.h"

using DPFork::ErrandLookthrough::enabled;
using DPFork::ErrandLookthrough::next_override_target;
using DPFork::ErrandLookthrough::snapshot_task_chains;

// ---------------------------------------------------------------------------
// t7 (gate): the env knob flips enabled() (default OFF is pinned by
// verify_knobs.py KNOB_MAP False + the guard grep, not re-tested here because
// enabled() caches on first call -- same as door_detour/route_eff).
static void test_gate_enabled_when_on() {
    // main() sets LORR_ERRAND_LOOKTHROUGH=on before any call.
    assert(enabled());
    std::cout << "[ok] gate_enabled_when_on\n";
}

// ---------------------------------------------------------------------------
// t3: the override latches exactly when the agent reaches its front target and
// a next errand exists.
static void test_fires_on_arrival() {
    // rolled == current front target (5), 2 waypoints remain, next errand = 9.
    assert(next_override_target(/*rolled=*/5, /*current_task=*/5,
                                /*existing=*/-1, /*num_goals=*/2,
                                /*next_cell=*/9) == 9);
    std::cout << "[ok] fires_on_arrival\n";
}

static void test_no_fire_before_arrival() {
    // Not yet at the front target -> no override.
    assert(next_override_target(4, 5, -1, 2, 9) == -1);
    std::cout << "[ok] no_fire_before_arrival\n";
}

// ---------------------------------------------------------------------------
// t4: no fire on the LAST errand (only 1 waypoint remains) or with no task.
static void test_no_fire_final_errand() {
    assert(next_override_target(5, 5, -1, /*num_goals=*/1, 9) == -1);
    std::cout << "[ok] no_fire_final_errand\n";
}

static void test_no_fire_empty_goals() {
    assert(next_override_target(5, 5, -1, /*num_goals=*/0, -1) == -1);
    std::cout << "[ok] no_fire_empty_goals\n";
}

// ---------------------------------------------------------------------------
// t3 (single-level, v1): once latched the override sticks for the rollout --
// deeper 2-hop chains are v2. A latched value is returned unchanged even when a
// fresh arrival to a different cell would otherwise fire.
static void test_sticky_once() {
    // existing override 9 held; agent no longer at its front target.
    assert(next_override_target(7, 5, /*existing=*/9, 2, 3) == 9);
    std::cout << "[ok] sticky_once\n";
}

static void test_sticky_ignores_new_arrival() {
    // Latched 9 wins over a same-tick fresh arrival (single-level cap).
    assert(next_override_target(5, 5, /*existing=*/9, 2, 3) == 9);
    std::cout << "[ok] sticky_ignores_new_arrival\n";
}

// ---------------------------------------------------------------------------
// t5 (racing separation): two concurrent rollouts own INDEPENDENT override
// arrays (per-ctx, not process-global). An arrival latched in rollout A must
// not bleed into rollout B.
static void test_racing_arrays_independent() {
    std::vector<int> ovrA(3, -1), ovrB(3, -1);
    // Agent 1 reaches its front target in A only; in B it is still en route.
    ovrA[1] = next_override_target(5, 5, ovrA[1], 2, 9);
    ovrB[1] = next_override_target(4, 5, ovrB[1], 2, 9);
    assert(ovrA[1] == 9);
    assert(ovrB[1] == -1);
    // No cross-contamination onto other agents.
    assert(ovrA[0] == -1 && ovrB[0] == -1);
    assert(ovrA[2] == -1 && ovrB[2] == -1);
    std::cout << "[ok] racing_arrays_independent\n";
}

// ---------------------------------------------------------------------------
// Parallel rollouts must consume one immutable planning-boundary view of the
// remaining errand chains. The live TaskManager may advance idx_next_loc while
// planner workers are still running; mutating the source after the snapshot
// must therefore have no effect on any worker's remaining/next values.
static void test_task_chain_snapshot_is_value_owned() {
    std::vector<std::vector<int>> chains{{5, 9, 12}, {7}, {}};
    const auto snapshot = snapshot_task_chains(chains);

    chains[0][1] = 99;
    chains[1].clear();

    assert(snapshot.size() == 3);
    assert(snapshot[0].remaining == 3);
    assert(snapshot[0].next_cell == 9);
    assert(snapshot[1].remaining == 1);
    assert(snapshot[1].next_cell == -1);
    assert(snapshot[2].remaining == 0);
    assert(snapshot[2].next_cell == -1);
    std::cout << "[ok] task_chain_snapshot_is_value_owned\n";
}

// ---------------------------------------------------------------------------
// t8 (v0 instrument): [TURNAROUND] measures leg-start -> first-move tick gap.
static void test_turnaround_measures_first_move_delay() {
    using namespace DPFork::RouteEff;
    reset_for_test();
    configure_map(1, 10, std::vector<int>(10, 0));
    set_tick(100);
    // New leg starts at tick 100 (start_tick = 100).
    assign(0, 10, {5, 9}, 0, 0);
    // Agent sits still for ticks 101, 102 (turnaround tax), moves at 103.
    set_tick(101);
    observe_position(0, 0);
    set_tick(102);
    observe_position(0, 0);
    set_tick(103);
    add_move(0, 0, 1);  // first move on this leg -> turnaround = 103 - 100 = 3
    const Summary& s = current_summary();
    assert(s.turnaround.n() == 1);
    assert(s.turnaround.samples[0] == 3);
    std::cout << "[ok] turnaround_measures_first_move_delay\n";
}

static void test_turnaround_zero_when_immediate_move() {
    using namespace DPFork::RouteEff;
    reset_for_test();
    configure_map(1, 10, std::vector<int>(10, 0));
    set_tick(50);
    assign(0, 10, {5, 9}, 0, 0);
    add_move(0, 0, 1);  // moves on the arrival tick -> turnaround 0
    const Summary& s = current_summary();
    assert(s.turnaround.n() == 1);
    assert(s.turnaround.samples[0] == 0);
    std::cout << "[ok] turnaround_zero_when_immediate_move\n";
}

static void test_turnaround_records_once_per_leg() {
    using namespace DPFork::RouteEff;
    reset_for_test();
    configure_map(1, 10, std::vector<int>(10, 0));
    set_tick(10);
    assign(0, 10, {5, 9}, 0, 0);
    set_tick(12);
    add_move(0, 0, 1);  // first move -> sample 2
    set_tick(13);
    add_move(0, 1, 2);  // subsequent moves must NOT add a second sample
    const Summary& s = current_summary();
    assert(s.turnaround.n() == 1);
    assert(s.turnaround.samples[0] == 2);
    std::cout << "[ok] turnaround_records_once_per_leg\n";
}

int main() {
    setenv("LORR_ERRAND_LOOKTHROUGH", "on", 1);
    setenv("LORR_ROUTE_EFF", "on", 1);

    test_gate_enabled_when_on();
    test_fires_on_arrival();
    test_no_fire_before_arrival();
    test_no_fire_final_errand();
    test_no_fire_empty_goals();
    test_sticky_once();
    test_sticky_ignores_new_arrival();
    test_racing_arrays_independent();
    test_task_chain_snapshot_is_value_owned();
    test_turnaround_measures_first_move_delay();
    test_turnaround_zero_when_immediate_move();
    test_turnaround_records_once_per_leg();

    std::cout << "ALL errand_lookthrough tests passed\n";
    return 0;
}
