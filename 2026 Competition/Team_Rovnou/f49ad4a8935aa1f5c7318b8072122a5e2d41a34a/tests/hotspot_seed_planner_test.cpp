// Pre-PIBT Hotspot Seed Planner Tests
//
// Solver outputs seeded decisions that are injected BEFORE PIBT runs.
// Seeded agents are skipped by PIBT (already decided).
// Remaining agents run normal PIBT with seeded cells reserved.
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/hotspot_seed_planner_test.cpp \
//        -o /tmp/hotspot_seed_planner_test
// Run:   /tmp/hotspot_seed_planner_test

#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_set>
#include <chrono>

#include "seed_planner.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// ================================================================
// Tests
// ================================================================

static const int COLS = 10;
bool valid_cell(int loc) { return loc >= 0 && loc < 100; }

// SP1: No agents → no seeds
void test_sp1() {
    TEST("SP1: no agents → no seeds");
    std::vector<SeedDecision> seeds;
    auto r = generate_seeds({}, {}, {}, COLS, valid_cell, seeds);
    assert(r.agents_seeded == 0);
    assert(seeds.empty());
    PASS();
}

// SP2: Single agent, solver says FW → seed generated
void test_sp2() {
    TEST("SP2: single FW seed");
    NSExecState ag{42, 15, 0, 0, 19};  // agent 42 at cell 15 facing E
    std::vector<SeedDecision> seeds;
    auto r = generate_seeds({ag}, {NSAct::FW}, {NSAct::W}, COLS, valid_cell, seeds);
    assert(r.agents_seeded == 1);
    assert(seeds[0].agent_id == 42);
    assert(seeds[0].next_location == 16);  // FW east from 15
    assert(r.crossing_progress > 0);
    PASS();
}

// SP3: Mid-action agent → skipped (not seeded)
void test_sp3() {
    TEST("SP3: mid-action skipped");
    NSExecState ag{10, 15, 0, 5, 19};  // counter=5, mid-action
    std::vector<SeedDecision> seeds;
    auto r = generate_seeds({ag}, {NSAct::FW}, {NSAct::FW}, COLS, valid_cell, seeds);
    assert(r.agents_seeded == 0);
    assert(r.agents_skipped == 1);
    PASS();
}

// SP4: Two agents wanting same cell → second skipped (no double-claim)
void test_sp4() {
    TEST("SP4: no double-claim");
    NSExecState a1{1, 15, 0, 0, 16};  // FW → 16
    NSExecState a2{2, 25, 3, 0, 16};  // FW → 16 (facing N, FW=cell 15... wait)
    // a2 facing N(3): FW = 25 + moves[3] = 25 - 10 = 15. Not 16.
    // Let me use a2 facing E at cell 6: FW → 7? No, need both targeting same cell.
    // a1 at 15 facing E: FW → 16
    // a2 at 17 facing W: FW → 16
    NSExecState a2b{2, 17, 2, 0, 16};  // facing W, FW → 16
    std::vector<SeedDecision> seeds;
    auto r = generate_seeds({a1, a2b}, {NSAct::FW, NSAct::FW}, {NSAct::W, NSAct::W},
                            COLS, valid_cell, seeds);
    assert(r.agents_seeded == 1);   // first agent gets the cell
    assert(r.agents_skipped == 1);  // second is rejected
    assert(seeds[0].next_location == 16);
    PASS();
}

// SP5: Rotation seed → target is current location
void test_sp5() {
    TEST("SP5: rotation seed stays in place");
    NSExecState ag{7, 15, 2, 0, 19};  // facing W, solver says CR
    std::vector<SeedDecision> seeds;
    auto r = generate_seeds({ag}, {NSAct::CR}, {NSAct::W}, COLS, valid_cell, seeds);
    assert(r.agents_seeded == 1);
    assert(seeds[0].next_location == 15);  // stays at current cell
    PASS();
}

// SP6: Apply seeds sets decision and next_states
void test_sp6() {
    TEST("SP6: apply_seeds sets state");
    std::vector<int> next_locs(100, -1);
    std::vector<int> decision(100, -1);
    std::vector<bool> occupied(100, false);

    std::vector<SeedDecision> seeds = {{42, 16}, {7, 15}};
    auto seeded = apply_seeds(seeds, next_locs, decision, occupied);

    assert(next_locs[42] == 16);
    assert(next_locs[7] == 15);
    assert(decision[16] == 42);
    assert(decision[15] == 7);
    assert(seeded.count(42));
    assert(seeded.count(7));
    assert(!seeded.count(0));  // not seeded
    PASS();
}

// SP7: Seeded agents excluded from PIBT loop
void test_sp7() {
    TEST("SP7: seeded excluded from PIBT");
    std::vector<int> next_locs(50, -1);
    std::vector<int> decision(100, -1);
    std::vector<bool> occupied(100, false);

    std::vector<SeedDecision> seeds = {{3, 20}, {10, 30}};
    auto seeded = apply_seeds(seeds, next_locs, decision, occupied);

    // Simulate PIBT loop: skip seeded agents
    std::vector<int> pibt_processed;
    for (int i = 0; i < 50; i++) {
        if (seeded.count(i)) continue;  // skip seeded
        if (next_locs[i] != -1) continue;  // already decided
        pibt_processed.push_back(i);
    }

    assert(!seeded.count(0));  // agent 0 not seeded → processed by PIBT
    assert(seeded.count(3));   // agent 3 seeded → NOT in pibt_processed
    assert(seeded.count(10));  // agent 10 seeded → NOT in pibt_processed
    for (int id : pibt_processed) {
        assert(!seeded.count(id));
    }
    PASS();
}

// SP8: Invalid FW target → skipped
void test_sp8() {
    TEST("SP8: invalid FW target skipped");
    NSExecState ag{1, 9, 0, 0, 19};  // at col 9 (rightmost), facing E
    // FW → 10, but if grid is 10 cols, cell 10 is next row. Valid in 10x10.
    // Let's use a validity check that rejects cell 10:
    auto reject_10 = [](int loc) { return loc != 10 && loc >= 0 && loc < 100; };
    std::vector<SeedDecision> seeds;
    auto r = generate_seeds({ag}, {NSAct::FW}, {NSAct::W}, COLS, reject_10, seeds);
    assert(r.agents_seeded == 0);
    assert(r.agents_skipped == 1);
    PASS();
}

// SP9: Solver with full pipeline: ns_solve → generate_seeds → apply_seeds
void test_sp9() {
    TEST("SP9: full pipeline");
    // 4 agents near a corridor-like area
    std::vector<NSExecState> agents = {
        {0, 15, 0, 0, 19},  // stationary, facing E, goal east
        {1, 25, 3, 0, 15},  // stationary, facing N, goal is 15 (FW→15)
        {2, 14, 0, 0, 19},  // stationary, facing E, goal east
        {3, 16, 2, 5, 10},  // mid-action at 16
    };
    std::vector<NSAct> pibt = {NSAct::W, NSAct::W, NSAct::W, NSAct::FW};
    std::vector<double> prios = {100, 80, 60, 40};

    // Run solver
    std::vector<NSAct> solver_out;
    auto sr = ns_solve(agents, pibt, prios, COLS, valid_cell, solver_out);

    // Generate seeds
    std::vector<SeedDecision> seeds;
    auto gr = generate_seeds(agents, solver_out, pibt, COLS, valid_cell, seeds);

    // Apply seeds
    std::vector<int> next_locs(50, -1);
    std::vector<int> decision(100, -1);
    std::vector<bool> occupied(100, false);
    auto seeded = apply_seeds(seeds, next_locs, decision, occupied);

    // Verify: no crashes, seeds are valid
    for (const auto& s : seeds) {
        assert(s.next_location >= 0 && s.next_location < 100);
        assert(decision[s.next_location] == s.agent_id);
    }

    // Mid-action agent (3) should not be seeded
    assert(!seeded.count(3));

    std::cout << "PASS (seeded=" << gr.agents_seeded
              << " skipped=" << gr.agents_skipped
              << " progress=" << gr.crossing_progress << ")" << std::endl;
    pass_count++;
}

// SP10: 10 agents, <1ms
void test_sp10() {
    TEST("SP10: 10 agents performance");
    std::vector<NSExecState> agents;
    std::vector<NSAct> pibt;
    std::vector<double> prios;
    for (int i = 0; i < 10; i++) {
        agents.push_back({i, 30 + (i % 5) + (i / 5) * COLS, i % 4, (i < 2) ? 3 : 0, 55});
        pibt.push_back(NSAct::W);
        prios.push_back(100.0 - i);
    }

    auto t0 = std::chrono::steady_clock::now();
    std::vector<NSAct> solver_out;
    ns_solve(agents, pibt, prios, COLS, valid_cell, solver_out);
    std::vector<SeedDecision> seeds;
    generate_seeds(agents, solver_out, pibt, COLS, valid_cell, seeds);
    auto t1 = std::chrono::steady_clock::now();
    auto us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();

    assert(us < 1000);  // <1ms
    std::cout << "PASS (" << us << "us, seeds=" << seeds.size() << ")" << std::endl;
    pass_count++;
}

int main() {
    std::cout << "=== Hotspot Seed Planner Tests ===" << std::endl;
    test_sp1(); test_sp2(); test_sp3(); test_sp4(); test_sp5();
    test_sp6(); test_sp7(); test_sp8(); test_sp9(); test_sp10();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
