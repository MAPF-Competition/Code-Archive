// Hotspot Neighborhood Solver Tests (NS1-NS12)
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/neighborhood_solver_test.cpp \
//        -o /tmp/neighborhood_solver_test
// Run:   /tmp/neighborhood_solver_test

#include <cassert>
#include <iostream>
#include <vector>
#include <chrono>

#include "neighborhood_solver.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

static const int COLS = 10;
bool valid_cell(int loc) { return loc >= 0 && loc < 100; }

// NS1: No agents → empty result
void test_ns1() {
    TEST("NS1: no agents");
    std::vector<NSAct> out;
    auto r = ns_solve({}, {}, {}, COLS, valid_cell, out);
    assert(r.agents_considered == 0);
    assert(r.actions_overridden == 0);
    PASS();
}

// NS2: Single stationary agent facing goal → FW chosen
void test_ns2() {
    TEST("NS2: single agent facing goal → FW");
    NSExecState ag{0, 15, 0, 0, 19};
    std::vector<NSAct> out;
    auto r = ns_solve({ag}, {NSAct::W}, {100.0}, COLS, valid_cell, out);
    assert(out[0] == NSAct::FW);
    assert(r.actions_overridden == 1);
    PASS();
}

// NS3: Mid-action agent → NOT modified
void test_ns3() {
    TEST("NS3: mid-action agent not modified");
    NSExecState ag{0, 15, 0, 5, 19};
    std::vector<NSAct> out;
    auto r = ns_solve({ag}, {NSAct::FW}, {100.0}, COLS, valid_cell, out);
    assert(out[0] == NSAct::FW);
    assert(r.actions_overridden == 0);
    PASS();
}

// NS4: Two agents wanting same cell → higher priority wins
void test_ns4() {
    TEST("NS4: priority resolves conflict");
    NSExecState a1{0, 15, 0, 0, 16};
    NSExecState a2{1, 25, 3, 0, 16};
    std::vector<NSAct> out;
    auto r = ns_solve({a1, a2}, {NSAct::FW, NSAct::FW}, {200.0, 100.0}, COLS, valid_cell, out);
    assert(out[0] == NSAct::FW);  // a1 keeps FW
    PASS();
}

// NS5: Interval conflict with mid-action agent → deadlock detected, fallback to PIBT
void test_ns5() {
    TEST("NS5: deadlock → fallback to PIBT action");
    NSExecState a1{0, 16, 2, 5, 10};  // FIXED at 16 facing W, ends at 15
    NSExecState a2{1, 15, 0, 0, 20};  // stationary at 15 facing E
    // a1 ends at 15. a2 is at 15. a1 holds 16. All of a2's options conflict.
    std::vector<NSAct> out;
    auto r = ns_solve({a1, a2}, {NSAct::FW, NSAct::FW}, {100.0, 200.0}, COLS, valid_cell, out);
    assert(out[0] == NSAct::FW);  // a1 FIXED
    // a2 is in all-conflict deadlock → fallback to PIBT's original action (FW)
    assert(out[1] == NSAct::FW);  // PIBT fallback
    assert(r.unresolved_conflicts == 1);  // deadlock detected and recorded
    PASS();
}

// NS6: Facing wrong way → not FW
void test_ns6() {
    TEST("NS6: facing wrong way → not FW");
    NSExecState ag{0, 15, 2, 0, 19};  // facing W, goal E
    std::vector<NSAct> out;
    auto r = ns_solve({ag}, {NSAct::W}, {100.0}, COLS, valid_cell, out);
    assert(out[0] != NSAct::FW);
    PASS();
}

// NS7: crossing_progress metric
void test_ns7() {
    TEST("NS7: crossing progress");
    NSExecState ag{0, 15, 0, 0, 19};
    std::vector<NSAct> out;
    auto r = ns_solve({ag}, {NSAct::W}, {100.0}, COLS, valid_cell, out);
    assert(r.crossing_progress >= 1);
    PASS();
}

// NS8: 12 agents, <3ms
void test_ns8() {
    TEST("NS8: 12 agents performance");
    std::vector<NSExecState> agents;
    std::vector<NSAct> pibt;
    std::vector<double> prios;
    for (int i = 0; i < 12; i++) {
        int loc = 30 + (i % 4) + (i / 4) * COLS;
        agents.push_back({i, loc, i % 4, (i < 3) ? 5 : 0, 55});
        pibt.push_back(NSAct::W);
        prios.push_back(100.0 - i);
    }
    auto t0 = std::chrono::steady_clock::now();
    std::vector<NSAct> out;
    auto r = ns_solve(agents, pibt, prios, COLS, valid_cell, out);
    auto t1 = std::chrono::steady_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(t1 - t0).count();
    assert(r.agents_considered == 12);
    assert(ms < 3);
    std::cout << "PASS (" << ms << "ms, overrides=" << r.actions_overridden << ")" << std::endl;
    pass_count++;
}

// NS9: Reservation prevents collision
void test_ns9() {
    TEST("NS9: reservation prevents collision");
    NSIntervalReservation res;
    res.add_fixed(20, 5, 21);
    assert(res.conflicts(30, 21) == true);
    assert(res.conflicts(30, 20) == true);
    assert(res.conflicts(30, 22) == false);
    PASS();
}

// NS10: Dual check
void test_ns10() {
    TEST("NS10: interval + end-cell dual");
    NSIntervalReservation res;
    res.add_fixed(50, 8, 51);
    res.add_flexible(60, 61);
    assert(res.conflicts(70, 50) == true);
    assert(res.conflicts(70, 51) == true);
    assert(res.conflicts(70, 60) == true);
    assert(res.conflicts(70, 61) == true);
    assert(res.conflicts(70, 55) == false);
    PASS();
}

// NS11: Stay-in-place IS a conflict (someone arriving at our cell)
void test_ns11() {
    TEST("NS11: stay is completion conflict");
    NSIntervalReservation res;
    res.add_fixed(20, 3, 30);  // someone ends at 30
    // Stay at 30: end_cell=30 is in end_cells → conflict
    assert(res.conflicts(30, 30) == true);
    // Move from 30: current_cell has someone arriving → conflict
    assert(res.conflicts(30, 31) == true);
    // Move to 30 from elsewhere: end_cell in end_cells → conflict
    assert(res.conflicts(40, 30) == true);
    PASS();
}

// NS12: Empty reservation
void test_ns12() {
    TEST("NS12: empty reservation");
    NSIntervalReservation res;
    assert(res.conflicts(10, 20) == false);
    assert(res.conflicts(0, 0) == false);
    PASS();
}

int main() {
    std::cout << "=== Neighborhood Solver Tests ===" << std::endl;
    test_ns1(); test_ns2(); test_ns3(); test_ns4();
    test_ns5(); test_ns6(); test_ns7(); test_ns8();
    test_ns9(); test_ns10(); test_ns11(); test_ns12();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
