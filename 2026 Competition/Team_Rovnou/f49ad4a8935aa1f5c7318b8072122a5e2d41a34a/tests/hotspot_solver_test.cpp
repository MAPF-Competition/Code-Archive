// Phase 2: Hotspot Corridor Solver Tests
//
// Covers: claim lifecycle, evacuation override, rollback, idle safety.
// Minimal scope: top-K=2, corridor-local forkedPIBT mouth gating,
// evacuation_override + min priority for contra-body agents.
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/hotspot_solver_test.cpp \
//        -o /tmp/hotspot_solver_test
// Run:   /tmp/hotspot_solver_test

#include <cassert>
#include <iostream>
#include <vector>
#include <array>
#include <cmath>
#include <unordered_set>

#include "corridor_metrics.h"
#include "hotspot_solver.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// ================================================================
// Test helpers
// ================================================================

CorridorMetricsTracker build_2corridor_tracker() {
    CorridorMetricsTracker t;
    std::vector<MetricCorridorInfo> corridors = {
        {0, 1, 4, {2, 3}, 0, 1},    // corridor 0: body={2,3}
        {1, 11, 14, {12, 13}, 2, 3}, // corridor 1: body={12,13}
    };
    t.init(corridors, 20);
    t.add_entry_edge(1, 2, 0, 0);
    t.add_entry_edge(4, 3, 0, 1);
    t.add_entry_edge(11, 12, 1, 0);
    t.add_entry_edge(14, 13, 1, 1);
    t.init_agents(10);
    return t;
}

// ================================================================
// Tests
// ================================================================

// HS1: No hotspots above threshold → no claims
void test_hs1() {
    TEST("HS1: no hotspots → no claims");
    auto tracker = build_2corridor_tracker();
    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};

    int n = solver.select_and_activate(tracker, lengths);
    assert(n == 0);
    assert(solver.active_count() == 0);
    PASS();
}

// HS2: Corridor above threshold → claim created with correct majority_dir
void test_hs2() {
    TEST("HS2: above threshold → claim");
    auto tracker = build_2corridor_tracker();
    // Pump corridor 0 score above threshold
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    int n = solver.select_and_activate(tracker, lengths);

    assert(n == 1);
    assert(solver.active_count() == 1);
    assert(solver.is_claimed(0));
    assert(solver.get_majority_dir(0) == 0);  // dir 0 has more intent
    PASS();
}

// HS3: MAX_CONCURRENT=2 respected
void test_hs3() {
    TEST("HS3: max concurrent respected");
    auto tracker = build_2corridor_tracker();
    // Both corridors above threshold
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.accum[1].queue_ticks = {300, 100};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.snapshot[1].entry_intent = {6, 3};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};

    // First call: claims 2 (max)
    solver.select_and_activate(tracker, lengths);
    assert(solver.active_count() == 2);

    // Add a 3rd corridor would-be candidate (but max=2 reached)
    // We only have 2 corridors, so this naturally tests the cap
    assert(solver.active_count() <= HotspotSolver::MAX_CONCURRENT);
    PASS();
}

// HS4: Evacuation override injected and persists
void test_hs4() {
    TEST("HS4: evacuation override injected");
    auto tracker = build_2corridor_tracker();
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    solver.select_and_activate(tracker, lengths);

    // Agent 3 is on body going against majority
    std::vector<bool> evac_override(10, false);
    std::vector<int> evac_target(10, -1);
    std::vector<bool> req_gp(10, false);

    int injected = solver.inject_evacuations(0, {3}, {1}, evac_override, evac_target, req_gp);

    assert(injected == 1);
    assert(evac_override[3] == true);
    assert(evac_target[3] == 1);  // hub_a
    assert(req_gp[3] == true);
    PASS();
}

// HS5: Evacuation override cleared on release
void test_hs5() {
    TEST("HS5: override cleared on release");
    auto tracker = build_2corridor_tracker();
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    solver.select_and_activate(tracker, lengths);

    std::vector<bool> evac_override(10, false);
    std::vector<int> evac_target(10, -1);
    std::vector<bool> req_gp(10, false);
    solver.inject_evacuations(0, {3, 5}, {1, 4}, evac_override, evac_target, req_gp);

    assert(evac_override[3] == true);
    assert(evac_override[5] == true);

    // Tick until release (duration = max(40, 2*10+20) = 40)
    solver.tick_and_release(50, evac_override, evac_target, req_gp);

    assert(evac_override[3] == false);
    assert(evac_override[5] == false);
    assert(evac_target[3] == -1);
    assert(evac_target[5] == -1);
    assert(req_gp[3] == true);  // guide path recompute triggered
    assert(req_gp[5] == true);
    assert(solver.active_count() == 0);
    assert(solver.total_releases == 1);
    PASS();
}

// HS6: Rollback when no contra-body agents to evacuate
void test_hs6() {
    TEST("HS6: rollback on empty evacuation");
    auto tracker = build_2corridor_tracker();
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    solver.select_and_activate(tracker, lengths);
    assert(solver.active_count() == 1);

    // No agents to evacuate → rollback
    std::vector<bool> evac_override(10, false);
    std::vector<int> evac_target(10, -1);
    std::vector<bool> req_gp(10, false);
    int injected = solver.inject_evacuations(0, {}, {}, evac_override, evac_target, req_gp);

    assert(injected == 0);
    assert(solver.active_count() == 0);  // rolled back
    assert(solver.total_rollbacks == 1);
    PASS();
}

// HS7: require_guide_path set on inject AND release
void test_hs7() {
    TEST("HS7: require_guide_path set on inject and release");
    auto tracker = build_2corridor_tracker();
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    solver.select_and_activate(tracker, lengths);

    std::vector<bool> evac_override(10, false);
    std::vector<int> evac_target(10, -1);
    std::vector<bool> req_gp(10, false);
    solver.inject_evacuations(0, {7}, {4}, evac_override, evac_target, req_gp);

    // On inject: require_guide_path set
    assert(req_gp[7] == true);

    // Clear and release
    req_gp[7] = false;
    solver.tick_and_release(50, evac_override, evac_target, req_gp);

    // On release: require_guide_path set again
    assert(req_gp[7] == true);
    PASS();
}

// HS8: Re-claim after release (corridor still jammed)
void test_hs8() {
    TEST("HS8: re-claim after release");
    auto tracker = build_2corridor_tracker();
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    solver.select_and_activate(tracker, lengths);

    std::vector<bool> evac_override(10, false);
    std::vector<int> evac_target(10, -1);
    std::vector<bool> req_gp(10, false);
    solver.inject_evacuations(0, {3}, {1}, evac_override, evac_target, req_gp);

    // Release
    solver.tick_and_release(50, evac_override, evac_target, req_gp);
    assert(solver.active_count() == 0);

    // Re-claim (scores still high)
    int n = solver.select_and_activate(tracker, lengths);
    assert(n == 1);
    assert(solver.is_claimed(0));
    assert(solver.total_claims == 2);
    PASS();
}

// HS9: No idle explosion — evacuating agent has priority -1000
void test_hs9() {
    TEST("HS9: evacuating agent priority = -1000");
    auto tracker = build_2corridor_tracker();
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    solver.select_and_activate(tracker, lengths);

    std::vector<bool> evac_override(10, false);
    std::vector<int> evac_target(10, -1);
    std::vector<bool> req_gp(10, false);
    solver.inject_evacuations(0, {3}, {1}, evac_override, evac_target, req_gp);

    // Simulate priority assignment: evacuating agents should get -1000
    std::vector<double> priorities(10, 100.0);
    for (int i = 0; i < 10; i++) {
        if (evac_override[i]) {
            priorities[i] = -1000.0;
        }
    }
    assert(priorities[3] == -1000.0);
    assert(priorities[0] == 100.0);  // non-evacuating unchanged
    PASS();
}

// HS10: Multiple claims on different corridors
void test_hs10() {
    TEST("HS10: multiple claims");
    auto tracker = build_2corridor_tracker();
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.accum[1].queue_ticks = {300, 100};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.snapshot[1].entry_intent = {6, 3};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    solver.select_and_activate(tracker, lengths);

    assert(solver.active_count() == 2);
    assert(solver.is_claimed(0));
    assert(solver.is_claimed(1));

    std::vector<bool> evac_override(10, false);
    std::vector<int> evac_target(10, -1);
    std::vector<bool> req_gp(10, false);

    solver.inject_evacuations(0, {3}, {1}, evac_override, evac_target, req_gp);
    solver.inject_evacuations(1, {7}, {11}, evac_override, evac_target, req_gp);

    assert(evac_override[3] == true);
    assert(evac_override[7] == true);
    assert(solver.total_evacuations == 2);
    PASS();
}

// HS11: Claim does not re-claim already active corridor
void test_hs11() {
    TEST("HS11: no double-claim");
    auto tracker = build_2corridor_tracker();
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    solver.select_and_activate(tracker, lengths);
    assert(solver.active_count() == 1);

    // Second call should NOT add duplicate
    solver.select_and_activate(tracker, lengths);
    assert(solver.active_count() == 1);
    assert(solver.total_claims == 1);
    PASS();
}

// HS12: Stats tracking
void test_hs12() {
    TEST("HS12: stats tracking");
    auto tracker = build_2corridor_tracker();
    tracker.accum[0].queue_ticks = {200, 50};
    tracker.snapshot[0].entry_intent = {5, 2};
    tracker.compute_hotspot_scores();

    HotspotSolver solver;
    std::vector<int> lengths = {2, 2};
    solver.select_and_activate(tracker, lengths);

    std::vector<bool> eo(10, false);
    std::vector<int> et(10, -1);
    std::vector<bool> rg(10, false);
    solver.inject_evacuations(0, {3, 5}, {1, 4}, eo, et, rg);
    solver.tick_and_release(50, eo, et, rg);

    assert(solver.total_claims == 1);
    assert(solver.total_evacuations == 2);
    assert(solver.total_releases == 1);
    assert(solver.total_rollbacks == 0);
    PASS();
}

int main() {
    std::cout << "=== Hotspot Solver Tests ===" << std::endl;
    test_hs1();
    test_hs2();
    test_hs3();
    test_hs4();
    test_hs5();
    test_hs6();
    test_hs7();
    test_hs8();
    test_hs9();
    test_hs10();
    test_hs11();
    test_hs12();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
