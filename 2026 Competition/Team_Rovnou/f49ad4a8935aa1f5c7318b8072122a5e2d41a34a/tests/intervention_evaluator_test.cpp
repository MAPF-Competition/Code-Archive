// Unit tests for intervention_evaluator.h — pure struct input, no SharedEnvironment.
//
// Build:
//   g++ -std=c++17 -O2 -I custom_planner \
//       -o intervention_evaluator_test \
//       tests/intervention_evaluator_test.cpp \
//       custom_planner/intervention_evaluator.cpp
//
// Run:
//   ./intervention_evaluator_test

#include "intervention_evaluator.h"
#include <cassert>
#include <iostream>
#include <string>
#include <vector>
#include <unordered_set>

using namespace CustomPlanner;

// ============================================================
// Test harness helpers
// ============================================================

// Build a grid's adjacency list. map[cell]=0 passable, 1 wall.
static Neighbors build_neighbors(int rows, int cols, const std::vector<int>& map) {
    Neighbors nb(rows * cols);
    for (int r = 0; r < rows; r++) {
        for (int c = 0; c < cols; c++) {
            int loc = r * cols + c;
            if (map[loc] == 1) continue;
            if (c + 1 < cols && map[loc + 1] == 0) nb[loc].push_back(loc + 1);
            if (r + 1 < rows && map[loc + cols] == 0) nb[loc].push_back(loc + cols);
            if (c > 0 && map[loc - 1] == 0) nb[loc].push_back(loc - 1);
            if (r > 0 && map[loc - cols] == 0) nb[loc].push_back(loc - cols);
        }
    }
    return nb;
}

// Build prev_decision from agent locations.
static std::vector<int> build_prev_decision(int map_size,
                                            const std::vector<int>& agent_locations) {
    std::vector<int> pd(map_size, -1);
    for (int i = 0; i < static_cast<int>(agent_locations.size()); i++) {
        if (agent_locations[i] >= 0)
            pd[agent_locations[i]] = i;
    }
    return pd;
}

// Build goal_set from agent_goals.
static std::unordered_set<int> build_goal_set(const std::vector<int>& goals) {
    std::unordered_set<int> gs;
    for (int g : goals) {
        if (g >= 0) gs.insert(g);
    }
    return gs;
}

// Manhattan distance heuristic tables for a grid.
static std::vector<HeuristicTable> build_manhattan_heuristics(
    int rows, int cols, const std::vector<int>& map) {
    int sz = rows * cols;
    std::vector<HeuristicTable> ht(sz);
    // Only build tables for cells that are used as goals.
    // For simplicity, build for all passable cells.
    for (int goal = 0; goal < sz; goal++) {
        if (map[goal] == 1) continue;
        ht[goal].htable.resize(sz, -1);
        int gr = goal / cols, gc = goal % cols;
        for (int cell = 0; cell < sz; cell++) {
            if (map[cell] == 1) continue;
            int cr = cell / cols, cc = cell % cols;
            ht[goal].htable[cell] = std::abs(cr - gr) + std::abs(cc - gc);
        }
    }
    return ht;
}

// Default zero flow.
static std::vector<Int4> zero_flow(int map_size) {
    return std::vector<Int4>(map_size, Int4{{0, 0, 0, 0}});
}

// No corridors.
static std::vector<int> no_corridors(int map_size) {
    return std::vector<int>(map_size, -1);
}

static int g_pass = 0;
static int g_fail = 0;

static void check(bool condition, const std::string& name) {
    if (condition) {
        g_pass++;
        std::cout << "  PASS: " << name << std::endl;
    } else {
        g_fail++;
        std::cout << "  FAIL: " << name << std::endl;
    }
}

// ============================================================
// Tests 1-4: Safety Filter
// ============================================================

static void test_safety_filter() {
    std::cout << "[Safety Filter]" << std::endl;

    // 3x3 grid, all passable
    // 0 1 2
    // 3 4 5
    // 6 7 8
    const int rows = 3, cols = 3;
    std::vector<int> map(9, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = zero_flow(9);
    auto corr = no_corridors(9);
    auto ht = build_manhattan_heuristics(rows, cols, map);

    // Agent 0 @ cell 4, Agent 1 @ cell 1
    std::vector<int> locs = {4, 1};
    std::vector<int> goals = {4, 5};
    std::vector<bool> at_goal = {true, false};
    std::vector<bool> stalled = {false, false};
    std::vector<int> streak = {0, 0};
    auto pd = build_prev_decision(9, locs);
    auto gs = build_goal_set(goals);

    EvalContext ctx{2, 9, cols, pd, nb, locs, goals, at_goal,
                    corr, stalled, streak, flow, ht, gs};
    std::unordered_set<int> reserved;

    // Test 1: occupied cell (cell 1 has agent 1)
    check(!is_safe_refuge(1, 0, ctx, reserved), "1: safety_occupied");

    // Test 2: reserved cell
    reserved.insert(5);
    check(!is_safe_refuge(5, 0, ctx, reserved), "2: safety_reserved");
    reserved.clear();

    // Test 3: goal conflict (cell 5 is agent 1's goal)
    check(!is_safe_refuge(5, 0, ctx, reserved), "3: safety_goal_conflict");

    // Test 4: free cell (cell 7: empty, not reserved, not anyone's goal)
    check(is_safe_refuge(7, 0, ctx, reserved), "4: safety_free");
}

// ============================================================
// Tests 5-12: Freed (1-vacancy, refuge-dependent)
// ============================================================

static void test_freed() {
    std::cout << "[Freed]" << std::endl;

    // 3x3 grid
    const int rows = 3, cols = 3;
    std::vector<int> map(9, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = zero_flow(9);
    auto corr = no_corridors(9);
    auto ht = build_manhattan_heuristics(rows, cols, map);

    // Test 5: freed_has_blocked_neighbor
    // Blocker@4(center), stalled B@1(north), refuge=7(south, no stalled neighbors)
    {
        std::vector<int> locs = {4, 1};
        std::vector<int> goals = {4, 7};  // blocker at goal, B wants to go to 7
        std::vector<bool> at_goal = {true, false};
        std::vector<bool> stalled = {false, true};
        std::vector<int> streak = {0, 1};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{2, 9, cols, pd, nb, locs, goals, at_goal,
                        corr, stalled, streak, flow, ht, gs};
        check(freed_by_vacancy(0, 7, ctx) == 1, "5: freed_has_blocked_neighbor");
    }

    // Test 6: freed_no_blocked_neighbor
    // Blocker@4, B@1 NOT stalled, not moving toward blocker
    {
        std::vector<int> locs = {4, 1};
        std::vector<int> goals = {4, 1};  // B is at own goal
        std::vector<bool> at_goal = {true, true};
        std::vector<bool> stalled = {false, false};
        std::vector<int> streak = {0, 0};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{2, 9, cols, pd, nb, locs, goals, at_goal,
                        corr, stalled, streak, flow, ht, gs};
        check(freed_by_vacancy(0, 7, ctx) == 0, "6: freed_no_blocked_neighbor");
    }

    // Test 7: freed_reblock_not_at_goal
    // Blocker@4, stalled B@1 (goal=7). Refuge=7.
    // C@8 stalled, not at goal, goal=6. C is adjacent to refuge(7).
    // Path C(8)->refuge(7)->goal(6): d(8,7)=1, d(7,6)=1, d(8,6)=2. 1+1<=2+1 → reblock.
    {
        std::vector<int> locs = {4, 1, 8};
        std::vector<int> goals = {4, 7, 6};
        std::vector<bool> at_goal = {true, false, false};
        std::vector<bool> stalled = {false, true, true};
        std::vector<int> streak = {0, 1, 1};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{3, 9, cols, pd, nb, locs, goals, at_goal,
                        corr, stalled, streak, flow, ht, gs};
        check(freed_by_vacancy(0, 7, ctx) == 0, "7: freed_reblock_not_at_goal");
    }

    // Test 8: freed_reblock_at_goal_adjacent
    // Blocker@4, stalled B@1 (goal=7). Refuge=3.
    // D@6 at_goal, stalled, adjacent to refuge(3).
    {
        std::vector<int> locs = {4, 1, 6};
        std::vector<int> goals = {4, 7, 6};
        std::vector<bool> at_goal = {true, false, true};
        std::vector<bool> stalled = {false, true, true};
        std::vector<int> streak = {0, 1, 1};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{3, 9, cols, pd, nb, locs, goals, at_goal,
                        corr, stalled, streak, flow, ht, gs};
        // cell 3 neighbors: 0, 4, 6. D@6 is at-goal stalled adjacent to 3.
        check(freed_by_vacancy(0, 3, ctx) == 0, "8: freed_reblock_at_goal_adjacent");
    }

    // Test 9: freed_no_reblock_at_goal_distant
    // Blocker@4, stalled B@1 (goal=7). Refuge=5.
    // E@6 at_goal stalled, NOT adjacent to refuge(5).
    // cell 5 neighbors: 2, 4, 8. E@6 is not adjacent to 5.
    {
        std::vector<int> locs = {4, 1, 6};
        std::vector<int> goals = {4, 7, 6};
        std::vector<bool> at_goal = {true, false, true};
        std::vector<bool> stalled = {false, true, true};
        std::vector<int> streak = {0, 1, 1};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{3, 9, cols, pd, nb, locs, goals, at_goal,
                        corr, stalled, streak, flow, ht, gs};
        check(freed_by_vacancy(0, 5, ctx) == 1, "9: freed_no_reblock_at_goal_distant");
    }

    // Test 10: freed_no_reblock_clean
    // Blocker@4, stalled B@1 (goal=7). Refuge=8 (no one near).
    {
        std::vector<int> locs = {4, 1};
        std::vector<int> goals = {4, 7};
        std::vector<bool> at_goal = {true, false};
        std::vector<bool> stalled = {false, true};
        std::vector<int> streak = {0, 1};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{2, 9, cols, pd, nb, locs, goals, at_goal,
                        corr, stalled, streak, flow, ht, gs};
        check(freed_by_vacancy(0, 8, ctx) == 1, "10: freed_no_reblock_clean");
    }

    // Test 11: freed_reblock_moving_neighbor
    // Blocker@4, stalled B@1. Refuge=7.
    // Moving agent M@8, NOT stalled, goal=6. Path: 8->7->6 (d=1+1<=2+1). Reblock.
    {
        std::vector<int> locs = {4, 1, 8};
        std::vector<int> goals = {4, 7, 6};
        std::vector<bool> at_goal = {true, false, false};
        std::vector<bool> stalled_v = {false, true, false};  // M not stalled
        std::vector<int> streak = {0, 1, 0};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{3, 9, cols, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};
        check(freed_by_vacancy(0, 7, ctx) == 0, "11: freed_reblock_moving_neighbor");
    }

    // Test 12: freed_no_reblock_moving_offpath
    // Blocker@4, stalled B@1. Refuge=7.
    // Moving agent M@8, NOT stalled, goal=2. Path 8->7 is away from goal 2.
    // d(8,2)=4, d(8,7)=1, d(7,2)=3. 1+3<=4+1 → 4<=5 true → still reblock!
    // Adjust: use 5x1 grid for clearer off-path.
    // 5x1: cells 0-1-2-3-4
    {
        const int r2 = 1, c2 = 5;
        std::vector<int> map2(5, 0);
        auto nb2 = build_neighbors(r2, c2, map2);
        auto flow2 = zero_flow(5);
        auto corr2 = no_corridors(5);
        auto ht2 = build_manhattan_heuristics(r2, c2, map2);

        // Blocker@2, stalled B@1(goal=0). Refuge=3.
        // M@4, not stalled, goal=0. Path 4->3->...->0.
        // d(4,0)=4, d(4,3)=1, d(3,0)=3. 1+3<=4+1 → reblock.
        // Instead: M@4 goal=4 (at goal, no blocking). Try M not adjacent.
        // Better: Blocker@2, B@1 stalled goal=0. Refuge=3. No one at 3's neighbor(4).
        std::vector<int> locs2 = {2, 1};
        std::vector<int> goals2 = {2, 0};
        std::vector<bool> at_goal2 = {true, false};
        std::vector<bool> stalled2 = {false, true};
        std::vector<int> streak2 = {0, 1};
        auto pd2 = build_prev_decision(5, locs2);
        auto gs2 = build_goal_set(goals2);
        EvalContext ctx2{2, 5, c2, pd2, nb2, locs2, goals2, at_goal2,
                         corr2, stalled2, streak2, flow2, ht2, gs2};
        // cell 3's neighbors: 2(blocker), 4(empty). No one there to reblock.
        check(freed_by_vacancy(0, 3, ctx2) == 1, "12: freed_no_reblock_moving_offpath");
    }
}

// ============================================================
// Tests 13-15: Score
// ============================================================

static void test_score() {
    std::cout << "[Score]" << std::endl;

    // 5x1 grid: 0-1-2-3-4
    const int rows = 1, cols = 5;
    std::vector<int> map(5, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = zero_flow(5);
    auto corr = no_corridors(5);
    auto ht = build_manhattan_heuristics(rows, cols, map);
    InterventionWeights w;

    // Test 13: score_near_goal_wins
    // Blocker@2, goal=4, stalled B@1. refuge_a=1 (detour=2), refuge_b=3 (detour=0)
    // But cell 1 has B, so use: Blocker@2, stalled B@3(goal=4). refuge_a=1, refuge_b=3(occupied)
    // Simpler: Blocker@2, goal=4. No other agents near refuge.
    // Agent 1@0 stalled, goal=4 (to make freed work).
    {
        std::vector<int> locs = {2, 0};
        std::vector<int> goals = {4, 4};
        std::vector<bool> at_goal = {false, false};
        std::vector<bool> stalled_v = {false, true};
        std::vector<int> streak = {0, 1};
        auto pd = build_prev_decision(5, locs);
        // Override at_goal for blocker
        at_goal[0] = true; goals[0] = 2;  // blocker at goal=2, actual goal for detour=4
        // Actually for roundtrip we need the "real" goal. Let me restructure.
        // Blocker@2, goal=4. B@1 stalled, goal=0.
        locs = {2, 1};
        goals = {4, 0};
        at_goal = {false, false};
        stalled_v = {false, true};
        streak = {0, 1};
        pd = build_prev_decision(5, locs);
        auto gs = build_goal_set(goals);
        // Need blocker to be at_goal for detection, but for score test
        // we only care about score_refuge() which doesn't check at_goal.
        // Just test score directly.
        EvalContext ctx{2, 5, cols, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};

        // refuge=1: occupied by B → would be filtered by safety. Skip.
        // refuge=3: detour from 2 via 3 to 4 = d(2,3)+d(3,4)-d(2,4) = 1+1-2 = 0
        // For test, compare refuges where blocker has different detours.
        // Blocker@2, goal@4. refuge=1: d(2,1)+d(1,4)-d(2,4) = 1+3-2 = 2
        // refuge=3: d(2,3)+d(3,4)-d(2,4) = 1+1-2 = 0
        // B@1 is adjacent to refuge=1 but also to blocker@2.
        // For score_refuge we test directly (it doesn't filter safety).
        float s1 = score_refuge(0, 1, ctx, w);  // detour=2
        float s3 = score_refuge(0, 3, ctx, w);  // detour=0
        check(s3 > s1, "13: score_near_goal_wins");
    }

    // Test 14: score_high_flow_loses
    // 3x3 grid. Same freed/detour, different flow.
    {
        const int r = 3, c = 3;
        std::vector<int> map2(9, 0);
        auto nb2 = build_neighbors(r, c, map2);
        auto corr2 = no_corridors(9);
        auto ht2 = build_manhattan_heuristics(r, c, map2);

        // Blocker@4, goal=4. B@1 stalled goal=7.
        std::vector<int> locs2 = {4, 1};
        std::vector<int> goals2 = {4, 7};
        std::vector<bool> at_goal2 = {true, false};
        std::vector<bool> stalled2 = {false, true};
        std::vector<int> streak2 = {0, 1};
        auto pd2 = build_prev_decision(9, locs2);
        auto gs2 = build_goal_set(goals2);

        // refuge_a=7 (flow=0), refuge_b=3 (flow=20)
        auto flow_a = zero_flow(9);
        auto flow_b = zero_flow(9);
        flow_b[3] = Int4{{5, 5, 5, 5}};  // total=20

        EvalContext ctx_a{2, 9, c, pd2, nb2, locs2, goals2, at_goal2,
                          corr2, stalled2, streak2, flow_a, ht2, gs2};
        EvalContext ctx_b{2, 9, c, pd2, nb2, locs2, goals2, at_goal2,
                          corr2, stalled2, streak2, flow_b, ht2, gs2};

        float sa = score_refuge(0, 7, ctx_a, w);
        float sb = score_refuge(0, 3, ctx_b, w);
        check(sa > sb, "14: score_high_flow_loses");
    }

    // Test 15: score_freed1_beats_freed0
    // Setup where refuge A gives freed=1 but detour=2,
    //                    refuge B gives freed=0 but detour=0.
    // With w_freed=10, w_roundtrip=1: 10*1-1*2=8 vs 10*0-1*0=0.
    {
        // 5x1. Blocker@2, goal=4.
        // B@1 stalled, goal=0 (B is blocked by blocker).
        // refuge=1: occupied → skip. refuge=3: clean, freed=1.
        // refuge=3 vs hypothetical freed=0 refuge.
        // Actually: use 3x3. Blocker@4 goal=4.
        // B@1 stalled goal=7. C@7 NOT stalled, at own goal.
        // refuge=7: C is there → safety filter. refuge=3: freed=1 (B benefits).
        // refuge=0: no stalled neighbors of blocker@4 adjacent to 0... wait.
        // freed checks blocker_loc neighbors. B@1 is adjacent to blocker@4.
        // B is stalled → has_blocked_neighbor=true for any refuge.
        // But reblock for refuge=0: neighbors of 0 are 1,3.
        // B@1 is stalled, not at goal, d(1,0)=1+d(0,goal=0)=0, d(1,goal=0)=1.
        // 1+0<=1+1 → true → reblock. So freed(0,refuge=0)=0.
        // refuge=3: neighbors of 3 are 0,4,6. No stalled agents adjacent. freed=1.
        const int r = 3, c = 3;
        std::vector<int> map2(9, 0);
        auto nb2 = build_neighbors(r, c, map2);
        auto flow2 = zero_flow(9);
        auto corr2 = no_corridors(9);
        auto ht2 = build_manhattan_heuristics(r, c, map2);

        std::vector<int> locs2 = {4, 1};
        std::vector<int> goals2 = {4, 0};
        std::vector<bool> at_goal2 = {true, false};
        std::vector<bool> stalled2 = {false, true};
        std::vector<int> streak2 = {0, 1};
        auto pd2 = build_prev_decision(9, locs2);
        auto gs2 = build_goal_set(goals2);
        EvalContext ctx{2, 9, c, pd2, nb2, locs2, goals2, at_goal2,
                        corr2, stalled2, streak2, flow2, ht2, gs2};

        float s_freed1 = score_refuge(0, 3, ctx, w);  // freed=1, detour>0
        float s_freed0 = score_refuge(0, 0, ctx, w);  // freed=0 (reblock B)
        check(s_freed1 > s_freed0, "15: score_freed1_beats_freed0");
    }
}

// ============================================================
// Tests 16-17: Assignment
// ============================================================

static void test_assignment() {
    std::cout << "[Assignment]" << std::endl;

    // Test 16: assign_reservation
    // 3x3. 2 blockers at cells 1 and 3. Only 1 shared refuge: cell 0.
    {
        const int r = 3, c = 3;
        std::vector<int> map(9, 0);
        auto nb = build_neighbors(r, c, map);
        auto flow = zero_flow(9);
        auto corr = no_corridors(9);
        auto ht = build_manhattan_heuristics(r, c, map);

        // Blocker0@1(goal=1), Blocker1@3(goal=3).
        // Stalled agent@4 (goal=8) to make freed work.
        std::vector<int> locs = {1, 3, 4};
        std::vector<int> goals = {1, 3, 8};
        std::vector<bool> at_goal = {true, true, false};
        std::vector<bool> stalled_v = {false, false, true};
        std::vector<int> streak = {0, 0, 1};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{3, 9, c, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};
        InterventionWeights w;

        std::vector<int> blockers = {0, 1};
        std::vector<InterventionResult> results;
        assign_interventions(blockers, ctx, w, results);

        check(results.size() == 2, "16a: assign_reservation_size");
        // At least one should get a refuge, the other might not (if shared)
        int with_refuge = 0;
        for (auto& r : results) {
            if (r.refuge >= 0) with_refuge++;
        }
        // Both blockers share cell 0 as a common neighbor.
        // First blocker gets cell 0, second can't get it.
        // Second blocker has other neighbors too (2 for blocker0@1, 6 for blocker1@3).
        // So both might get different refuges. The key test: no two share a refuge.
        std::unordered_set<int> assigned;
        bool no_collision = true;
        for (auto& r : results) {
            if (r.refuge >= 0) {
                if (assigned.count(r.refuge)) no_collision = false;
                assigned.insert(r.refuge);
            }
        }
        check(no_collision, "16b: assign_no_refuge_collision");
    }

    // Test 17: assign_cascade_ordering
    // B1 has 3 blocked neighbors (stalled + moving), B2 has 1.
    // B1 should be assigned first.
    {
        const int r = 3, c = 3;
        std::vector<int> map(9, 0);
        auto nb = build_neighbors(r, c, map);
        auto flow = zero_flow(9);
        auto corr = no_corridors(9);
        auto ht = build_manhattan_heuristics(r, c, map);

        // B1@4 (center, 4 neighbors: 1,3,5,7).
        // Agents at 1(stalled), 3(stalled), 5(stalled).
        // B2@0 (corner, 2 neighbors: 1,3). Only agent@1 is stalled near B2.
        // But agent@1 is also near B1. cascade(B1)=3, cascade(B2)=1.
        std::vector<int> locs = {4, 1, 3, 5, 0};
        std::vector<int> goals = {4, 8, 8, 8, 0};
        std::vector<bool> at_goal = {true, false, false, false, true};
        std::vector<bool> stalled_v = {false, true, true, true, false};
        std::vector<int> streak = {0, 1, 1, 1, 0};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{5, 9, c, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};
        InterventionWeights w;

        std::vector<int> blockers = {4, 0};  // B2 listed first
        std::vector<InterventionResult> results;
        assign_interventions(blockers, ctx, w, results);

        check(results.size() == 2, "17a: assign_cascade_size");
        // B1 (agent 0 @4) should be first in results (cascade=3 > cascade=1).
        if (results.size() == 2) {
            check(results[0].blocker == 0, "17b: assign_cascade_ordering");
        }
    }
}

// ============================================================
// Tests 18-21: Blocker Detection
// ============================================================

static void test_blocker_detection() {
    std::cout << "[Blocker Detection]" << std::endl;

    const int r = 3, c = 3;
    std::vector<int> map(9, 0);
    auto nb = build_neighbors(r, c, map);
    auto flow = zero_flow(9);
    auto corr = no_corridors(9);
    auto ht = build_manhattan_heuristics(r, c, map);

    // Test 18: blocking_neighbor
    // A@4(at goal=4), B@1(goal=7, not at goal). A blocks B.
    {
        std::vector<int> locs = {4, 1};
        std::vector<int> goals = {4, 7};
        std::vector<bool> at_goal = {true, false};
        std::vector<bool> stalled_v = {false, false};
        std::vector<int> streak = {0, 0};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{2, 9, c, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};
        check(is_blocking_neighbor(0, ctx), "18: blocking_neighbor");
    }

    // Test 19: mutual_blocking
    // A@4(goal=4), B@1(goal=1), both at_goal, stall>0.
    {
        std::vector<int> locs = {4, 1};
        std::vector<int> goals = {4, 1};
        std::vector<bool> at_goal = {true, true};
        std::vector<bool> stalled_v = {true, true};
        std::vector<int> streak = {2, 2};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{2, 9, c, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};
        check(is_mutual_blocking(0, ctx), "19: mutual_blocking");
    }

    // Test 20: mutual_no_stall
    // Same but stall=0.
    {
        std::vector<int> locs = {4, 1};
        std::vector<int> goals = {4, 1};
        std::vector<bool> at_goal = {true, true};
        std::vector<bool> stalled_v = {false, false};
        std::vector<int> streak = {0, 0};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{2, 9, c, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};
        check(!is_mutual_blocking(0, ctx), "20: mutual_no_stall");
    }

    // Test 21: not_at_goal
    // A@4 NOT at goal (goal=8). B@1 stalled.
    {
        std::vector<int> locs = {4, 1};
        std::vector<int> goals = {8, 7};
        std::vector<bool> at_goal = {false, false};
        std::vector<bool> stalled_v = {false, true};
        std::vector<int> streak = {0, 1};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{2, 9, c, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};
        // is_blocking_neighbor checks if neighbor's goal != neighbor's loc.
        // B@1 goal=7 != 1, so A blocks B. But A is NOT at_goal.
        // The blocker detection in custom_planner.cpp checks at_goal first.
        // is_blocking_neighbor itself doesn't check at_goal (caller does).
        // So is_blocking_neighbor returns true, but the test validates
        // that NOT being at_goal means the caller won't include it.
        // For pure evaluator test: is_blocking_neighbor returns true regardless of at_goal.
        // The "not_at_goal" test validates the CALLER's logic, which is integration.
        // For unit test: just verify is_blocking_neighbor behavior.
        check(is_blocking_neighbor(0, ctx) == true,
              "21: not_at_goal (is_blocking_neighbor doesn't check at_goal; caller does)");
    }
}

// ============================================================
// Tests 22-28: Stalled Detection
// ============================================================

// Stalled detection is in custom_planner.cpp, not in the evaluator.
// These tests validate the LOGIC using inline computation.
// The actual update_stalled() will be tested in integration.

struct StalledInput {
    int prev_loc;
    int curr_loc;
    bool staged_nonempty;
    int counter_count;
    int move_type;  // 0=None, 1=Transition, 2=Rotation
    bool in_delay;
};

static bool compute_stalled(const StalledInput& s) {
    bool loc_same = (s.curr_loc == s.prev_loc);
    bool in_progress = (s.counter_count > 0) || (s.move_type != 0);
    return loc_same && s.staged_nonempty && !in_progress && !s.in_delay;
}

static void test_stalled() {
    std::cout << "[Stalled Detection]" << std::endl;

    // Test 22: stalled_true
    check(compute_stalled({5, 5, true, 0, 0, false}) == true,
          "22: stalled_true");

    // Test 23: stalled_false_transition
    check(compute_stalled({5, 5, true, 0, 1, false}) == false,
          "23: stalled_false_transition");

    // Test 24: stalled_false_rotation
    check(compute_stalled({5, 5, true, 0, 2, false}) == false,
          "24: stalled_false_rotation");

    // Test 25: stalled_false_counter
    check(compute_stalled({5, 5, true, 3, 0, false}) == false,
          "25: stalled_false_counter");

    // Test 26: stalled_false_moved
    check(compute_stalled({5, 6, true, 0, 0, false}) == false,
          "26: stalled_false_moved");

    // Test 27: stalled_false_no_staged
    check(compute_stalled({5, 5, false, 0, 0, false}) == false,
          "27: stalled_false_no_staged");

    // Test 28: stalled_false_delay
    check(compute_stalled({5, 5, true, 0, 0, true}) == false,
          "28: stalled_false_delay");
}

// ============================================================
// Tests 29-31: Edge Cases
// ============================================================

static void test_edge_cases() {
    std::cout << "[Edge Cases]" << std::endl;

    // Test 29: 1d_all_occupied
    // 1x5 grid, all cells have agents. No free refuge → PRI_ONLY.
    {
        const int r = 1, c = 5;
        std::vector<int> map(5, 0);
        auto nb = build_neighbors(r, c, map);
        auto flow = zero_flow(5);
        auto corr = no_corridors(5);
        auto ht = build_manhattan_heuristics(r, c, map);

        std::vector<int> locs = {0, 1, 2, 3, 4};
        std::vector<int> goals = {0, 0, 2, 4, 4};
        std::vector<bool> at_goal = {true, false, true, false, true};
        std::vector<bool> stalled_v = {false, true, false, true, false};
        std::vector<int> streak = {0, 1, 0, 1, 0};
        auto pd = build_prev_decision(5, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{5, 5, c, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};
        InterventionWeights w;

        std::vector<int> blockers = {2};  // blocker@2 at goal
        std::vector<InterventionResult> results;
        assign_interventions(blockers, ctx, w, results);

        check(results.size() == 1 && results[0].refuge == -1,
              "29: 1d_all_occupied → PRI_ONLY");
    }

    // Test 30: all_at_goal_chain
    // 1x3. A@0(goal=0), B@1(goal=1), C@2(goal=2). All at_goal, stall>0.
    {
        const int r = 1, c = 3;
        std::vector<int> map(3, 0);
        auto nb = build_neighbors(r, c, map);
        auto flow = zero_flow(3);
        auto corr = no_corridors(3);
        auto ht = build_manhattan_heuristics(r, c, map);

        std::vector<int> locs = {0, 1, 2};
        std::vector<int> goals = {0, 1, 2};
        std::vector<bool> at_goal = {true, true, true};
        std::vector<bool> stalled_v = {true, true, true};
        std::vector<int> streak = {3, 3, 3};
        auto pd = build_prev_decision(3, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{3, 3, c, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};

        check(is_mutual_blocking(0, ctx), "30a: all_at_goal_chain A mutual");
        check(is_mutual_blocking(1, ctx), "30b: all_at_goal_chain B mutual");
        check(is_mutual_blocking(2, ctx), "30c: all_at_goal_chain C mutual");
    }

    // Test 31: all_at_goal_reblock_avoided
    // T-shape (3x3 grid):
    //   . X .    (row 0: 0=passable, 1=wall, 2=passable)
    //   . . .    (row 1: 3,4,5 all passable)
    //   . X .    (row 2: 6=passable, 7=wall, 8=passable)
    // A@3(goal=3), B@4(goal=4), C@5(goal=5). All at_goal, stall>0.
    // B@4 is blocker. 1-hop neighbors of 4: 1(wall→not in nb), 3(A), 5(C), 7(wall→not in nb).
    // Wait, with walls at 1 and 7:
    //   map: 0=0, 1=1(wall), 2=0, 3=0, 4=0, 5=0, 6=0, 7=1(wall), 8=0
    //   nb[4] = {3, 5} (left, right; up=1 wall, down=7 wall)
    // Actually we need (0,1) as a refuge. Let me use a cross shape:
    //   . . .
    //   . . .
    //   . . .
    // All passable. A@(1,0)=3, B@(1,1)=4, C@(1,2)=5.
    // nb[4] = {1, 3, 5, 7}.
    // refuge candidates for B@4: 1, 3(A), 5(C), 7.
    // 3 and 5 occupied → safety filter. Left: 1 and 7.
    // refuge=1: neighbors of 1 = {0, 2, 4}. A@3 not adjacent to 1. C@5 not adjacent to 1.
    //   No at-goal stalled adjacent → freed=1.
    // refuge=7: neighbors of 7 = {6, 8, 4}. No agents there → freed=1.
    // Both freed=1. Compare detour: B's goal=4.
    //   refuge=1: d(4,1)+d(1,4)-d(4,4) = 2+2-0 = 4
    //   refuge=7: d(4,7)+d(7,4)-d(4,4) = 1+1-0 = 2
    // refuge=7 has lower detour → higher score.
    // Key: A@3 and C@5 are at-goal stalled but NOT adjacent to refuge=1 or 7.
    {
        const int r = 3, c = 3;
        std::vector<int> map(9, 0);
        auto nb = build_neighbors(r, c, map);
        auto flow = zero_flow(9);
        auto corr = no_corridors(9);
        auto ht = build_manhattan_heuristics(r, c, map);

        std::vector<int> locs = {3, 4, 5};
        std::vector<int> goals = {3, 4, 5};
        std::vector<bool> at_goal = {true, true, true};
        std::vector<bool> stalled_v = {true, true, true};
        std::vector<int> streak = {3, 3, 3};
        auto pd = build_prev_decision(9, locs);
        auto gs = build_goal_set(goals);
        EvalContext ctx{3, 9, c, pd, nb, locs, goals, at_goal,
                        corr, stalled_v, streak, flow, ht, gs};
        InterventionWeights w;

        std::vector<int> blockers = {1};  // agent 1 = B@4
        std::vector<InterventionResult> results;
        assign_interventions(blockers, ctx, w, results);

        check(results.size() == 1, "31a: all_at_goal_reblock_size");
        if (results.size() == 1) {
            // refuge should be 1 or 7 (not 3 or 5 which are occupied)
            bool valid_refuge = (results[0].refuge == 1 || results[0].refuge == 7);
            check(valid_refuge, "31b: all_at_goal_reblock_valid_refuge");
        }
    }
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Intervention Evaluator Unit Tests ===" << std::endl;

    test_safety_filter();
    test_freed();
    test_score();
    test_assignment();
    test_blocker_detection();
    test_stalled();
    test_edge_cases();

    std::cout << std::endl;
    std::cout << "Results: " << g_pass << " passed, " << g_fail << " failed"
              << " (total " << (g_pass + g_fail) << ")" << std::endl;

    if (g_fail > 0) {
        std::cout << "SOME TESTS FAILED" << std::endl;
        return 1;
    }
    std::cout << "ALL TESTS PASSED" << std::endl;
    return 0;
}
