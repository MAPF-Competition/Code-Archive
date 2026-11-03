// Execution-Aware Penalty Tests
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/execution_aware_test.cpp \
//        -o /tmp/execution_aware_test
// Run:   /tmp/execution_aware_test

#include <cassert>
#include <iostream>
#include <vector>
#include <cmath>

#include "execution_aware.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

static const int MAP_SIZE = 100;

// EA1: Empty map → no penalties
void test_ea1() {
    TEST("EA1: empty map no penalties");
    ExecutionAwareContext ctx;
    ctx.build(MAP_SIZE, 0, {}, {}, 10, {}, {});
    assert(ctx.blocking_penalty(50, 0) == 0.0f);
    PASS();
}

// EA2: Mid-action agent → penalty proportional to remaining ticks
void test_ea2() {
    TEST("EA2: mid-action penalty");
    ExecutionAwareContext ctx;
    // Agent 0 at cell 15, counter=7 (3 ticks remaining), maxCounter=10
    ctx.build(MAP_SIZE, 1, {15}, {7}, 10, {false}, {0});

    float p = ctx.blocking_penalty(15, 99);  // agent 99 wants cell 15
    // remaining = 10-7 = 3. penalty = 3.0 * 3 = 9.0
    assert(std::fabs(p - 9.0f) < 0.01f);
    PASS();
}

// EA3: Own cell → no penalty (agent doesn't block itself)
void test_ea3() {
    TEST("EA3: own cell no penalty");
    ExecutionAwareContext ctx;
    ctx.build(MAP_SIZE, 1, {15}, {5}, 10, {false}, {0});
    float p = ctx.blocking_penalty(15, 0);  // agent 0 checking own cell
    assert(p == 0.0f);
    PASS();
}

// EA4: Agent in delay → delay penalty
void test_ea4() {
    TEST("EA4: delay penalty");
    ExecutionAwareContext ctx;
    ctx.build(MAP_SIZE, 1, {20}, {0}, 10, {true}, {0});
    float p = ctx.blocking_penalty(20, 99);
    assert(p >= 5.0f);  // delay_penalty = 5.0
    PASS();
}

// EA5: Agent with staged actions → staged queue penalty
void test_ea5() {
    TEST("EA5: staged queue penalty");
    ExecutionAwareContext ctx;
    ctx.build(MAP_SIZE, 1, {20}, {0}, 10, {false}, {3});
    float p = ctx.blocking_penalty(20, 99);
    // staged_depth=3, penalty = 1.0 * 3 = 3.0
    assert(std::fabs(p - 3.0f) < 0.01f);
    PASS();
}

// EA6: Combined: mid-action + delay + staged
void test_ea6() {
    TEST("EA6: combined penalties");
    ExecutionAwareContext ctx;
    ctx.build(MAP_SIZE, 1, {20}, {8}, 10, {true}, {2});
    float p = ctx.blocking_penalty(20, 99);
    // remaining = 10-8 = 2. mid_action = 3*2 = 6
    // delay = 5
    // staged = 1*2 = 2
    // total = 13
    assert(std::fabs(p - 13.0f) < 0.01f);
    PASS();
}

// EA7: Stationary agent (counter=0) → only staged/delay penalties
void test_ea7() {
    TEST("EA7: stationary agent");
    ExecutionAwareContext ctx;
    ctx.build(MAP_SIZE, 1, {20}, {0}, 10, {false}, {1});
    float p = ctx.blocking_penalty(20, 99);
    // remaining=0, no delay. staged=1 → penalty=1.0
    assert(std::fabs(p - 1.0f) < 0.01f);
    PASS();
}

// EA8: Multiple agents, correct cell mapping
void test_ea8() {
    TEST("EA8: multiple agents");
    ExecutionAwareContext ctx;
    ctx.build(MAP_SIZE, 3, {10, 20, 30}, {5, 0, 8}, 10, {false, true, false}, {0, 0, 2});

    float p10 = ctx.blocking_penalty(10, 99);  // agent 0: remaining=5, penalty=15
    float p20 = ctx.blocking_penalty(20, 99);  // agent 1: delay=5
    float p30 = ctx.blocking_penalty(30, 99);  // agent 2: remaining=2→6, staged=2→2
    assert(p10 > 0);
    assert(p20 >= 5.0f);
    assert(p30 > 0);
    PASS();
}

// EA9: Empty cell → 0 penalty
void test_ea9() {
    TEST("EA9: empty cell");
    ExecutionAwareContext ctx;
    ctx.build(MAP_SIZE, 1, {10}, {5}, 10, {false}, {0});
    float p = ctx.blocking_penalty(50, 99);  // cell 50 is empty
    assert(p == 0.0f);
    PASS();
}

// EA10: Performance — 200 agents
void test_ea10() {
    TEST("EA10: 200 agents build + query");
    std::vector<int> locs(200), counters(200), staged(200);
    std::vector<bool> delays(200);
    for (int i = 0; i < 200; i++) {
        locs[i] = i % MAP_SIZE;
        counters[i] = i % 10;
        delays[i] = (i % 20 == 0);
        staged[i] = i % 3;
    }
    ExecutionAwareContext ctx;
    auto t0 = std::chrono::steady_clock::now();
    ctx.build(MAP_SIZE, 200, locs, counters, 10, delays, staged);
    for (int c = 0; c < MAP_SIZE; c++) {
        ctx.blocking_penalty(c, 99);
    }
    auto t1 = std::chrono::steady_clock::now();
    auto us = std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count();
    assert(us < 1000);
    std::cout << "PASS (" << us << "us)" << std::endl;
    pass_count++;
}

int main() {
    std::cout << "=== Execution-Aware Penalty Tests ===" << std::endl;
    test_ea1(); test_ea2(); test_ea3(); test_ea4(); test_ea5();
    test_ea6(); test_ea7(); test_ea8(); test_ea9(); test_ea10();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
