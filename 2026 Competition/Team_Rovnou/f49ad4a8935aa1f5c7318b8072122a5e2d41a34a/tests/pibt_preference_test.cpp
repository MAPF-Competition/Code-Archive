// Phase 2c: PIBT Preference Feature Tests (PP1-PP10)
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/pibt_preference_test.cpp \
//        -o /tmp/pibt_preference_test
// Run:   /tmp/pibt_preference_test

#include <cassert>
#include <iostream>
#include <vector>
#include <cmath>

#include "pibt_features.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

static const int COLS = 10;
static const int MAP_SIZE = 100;

// PP1: All weights=0 → composite_score is pure -base_h
void test_pp1() {
    TEST("PP1: zero weights → pure base_h");
    float score = compute_composite_score(15, 0.0f, 0.0f, 0.0f, 0.0f);
    assert(std::fabs(score - (-15.0f)) < 0.01f);

    float score2 = compute_composite_score(10, 0.0f, 0.0f, 0.0f, 0.0f);
    assert(score2 > score);  // lower base_h → higher score (better)
    PASS();
}

// PP2: productive_fwd: FW toward goal gets bonus
void test_pp2() {
    TEST("PP2: productive_fwd bonus");
    // Agent at 15, goal at 19. FW to 16 (closer).
    float bonus = compute_productive_fwd(16, 15, 19, COLS, true, 3.0f);
    assert(bonus == 3.0f);

    // FW to 14 (further from goal)
    float no_bonus = compute_productive_fwd(14, 15, 19, COLS, true, 3.0f);
    assert(no_bonus == 0.0f);

    // Not a FW move
    float not_fw = compute_productive_fwd(16, 15, 19, COLS, false, 3.0f);
    assert(not_fw == 0.0f);
    PASS();
}

// PP3: hindrance: blocks high-priority neighbor → cost
void test_pp3() {
    TEST("PP3: hindrance cost");
    // Agent 5 (prio=100) considers cell 20.
    // Agent 3 (prio=200) is at cell 21 (neighbor of 20). Agent 3's best candidate is cell 20.
    std::vector<int> prev_dec(MAP_SIZE, -1);
    prev_dec[21] = 3;  // agent 3 at cell 21

    std::vector<double> prios = {0, 0, 0, 200.0, 0, 100.0};
    std::vector<int> best_cand = {-1, -1, -1, 20, -1, -1};  // agent 3 wants cell 20

    float cost = compute_hindrance(20, 5, COLS, MAP_SIZE, prev_dec, prios, best_cand, 5.0f);
    assert(cost == 5.0f);  // penalized for blocking agent 3

    // Agent 3 has LOWER priority than agent 5 → no penalty
    prios[3] = 50.0;
    cost = compute_hindrance(20, 5, COLS, MAP_SIZE, prev_dec, prios, best_cand, 5.0f);
    assert(cost == 0.0f);
    PASS();
}

// PP4: opposite_entry: entering hotspot against majority → cost
void test_pp4() {
    TEST("PP4: opposite_entry cost");
    PIBTPreferenceContext ctx;
    ctx.hotspot_majority[7] = 0;  // corridor 7, majority dir 0

    float cost_against = compute_opposite_entry(7, 1, ctx);  // dir 1 against majority 0
    assert(cost_against == 8.0f);

    float cost_with = compute_opposite_entry(7, 0, ctx);  // dir 0 same as majority
    assert(cost_with == 0.0f);

    float cost_non_hotspot = compute_opposite_entry(99, 0, ctx);  // not a hotspot
    assert(cost_non_hotspot == 0.0f);
    PASS();
}

// PP5: evacuation: contra-body agent prefers hub direction
void test_pp5() {
    TEST("PP5: evacuation bonus");
    // Agent at cell 25, hub at cell 21. Candidate 24 is closer to hub.
    float bonus = compute_evacuation(24, 25, 21, COLS, true, true, 6.0f);
    assert(bonus == 6.0f);

    // Candidate 26 is further from hub
    float no_bonus = compute_evacuation(26, 25, 21, COLS, true, true, 6.0f);
    assert(no_bonus == 0.0f);

    // Not on hotspot body
    float not_body = compute_evacuation(24, 25, 21, COLS, false, true, 6.0f);
    assert(not_body == 0.0f);

    // Not contra direction
    float not_contra = compute_evacuation(24, 25, 21, COLS, true, false, 6.0f);
    assert(not_contra == 0.0f);
    PASS();
}

// PP6: Combined features resolve junction choice
void test_pp6() {
    TEST("PP6: combined features");
    // Two candidates with same base_h=10.
    // Candidate A: productive (+3), no hindrance, no corridor
    float score_a = compute_composite_score(10, 3.0f, 0.0f, 0.0f, 0.0f);
    // Candidate B: not productive, blocks neighbor (cost 5), no corridor
    float score_b = compute_composite_score(10, 0.0f, 5.0f, 0.0f, 0.0f);

    assert(score_a > score_b);  // A wins: +3 vs -5
    PASS();
}

// PP7: hindrance zero weight → no cost regardless
void test_pp7() {
    TEST("PP7: hindrance weight=0 → always 0");
    std::vector<int> prev_dec(MAP_SIZE, -1);
    prev_dec[21] = 3;
    std::vector<double> prios = {0, 0, 0, 200.0, 0, 100.0};
    std::vector<int> best_cand = {-1, -1, -1, 20, -1, -1};

    float cost = compute_hindrance(20, 5, COLS, MAP_SIZE, prev_dec, prios, best_cand, 0.0f);
    assert(cost == 0.0f);
    PASS();
}

// PP8: composite_score arithmetic correctness
void test_pp8() {
    TEST("PP8: composite score arithmetic");
    // base_h=10, productive=3, hindrance=5, opposite=8, evacuation=6
    float s = compute_composite_score(10, 3.0f, 5.0f, 8.0f, 6.0f);
    // = -10 + 3 - 5 - 8 + 6 = -14
    assert(std::fabs(s - (-14.0f)) < 0.01f);
    PASS();
}

// PP9: Feature weights scaling
void test_pp9() {
    TEST("PP9: weight scaling");
    // Doubling hindrance doubles the cost
    std::vector<int> prev_dec(MAP_SIZE, -1);
    prev_dec[21] = 3;
    std::vector<double> prios = {0, 0, 0, 200.0, 0, 100.0};
    std::vector<int> best_cand = {-1, -1, -1, 20, -1, -1};

    float cost1 = compute_hindrance(20, 5, COLS, MAP_SIZE, prev_dec, prios, best_cand, 5.0f);
    float cost2 = compute_hindrance(20, 5, COLS, MAP_SIZE, prev_dec, prios, best_cand, 10.0f);
    assert(std::fabs(cost2 - 2.0f * cost1) < 0.01f);
    PASS();
}

// PP10: No neighbor agents → hindrance = 0
void test_pp10() {
    TEST("PP10: no neighbors → no hindrance");
    std::vector<int> prev_dec(MAP_SIZE, -1);  // no agents anywhere
    std::vector<double> prios = {100.0};
    std::vector<int> best_cand = {-1};

    float cost = compute_hindrance(50, 0, COLS, MAP_SIZE, prev_dec, prios, best_cand, 5.0f);
    assert(cost == 0.0f);
    PASS();
}

int main() {
    std::cout << "=== PIBT Preference Feature Tests ===" << std::endl;
    test_pp1(); test_pp2(); test_pp3(); test_pp4(); test_pp5();
    test_pp6(); test_pp7(); test_pp8(); test_pp9(); test_pp10();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
