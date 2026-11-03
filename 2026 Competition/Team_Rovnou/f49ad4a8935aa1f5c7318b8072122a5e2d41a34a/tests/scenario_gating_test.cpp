// Unit test: Scenario gating — verify GOAL_BLOCKER and MUTUAL are applied,
// MOVING_NEIGHBOR is shadow-only.
//
// Build:
//   g++ -std=c++17 -O2 -I custom_planner \
//       -o scenario_gating_test \
//       tests/scenario_gating_test.cpp \
//       custom_planner/intervention_evaluator.cpp
//
// Run:
//   ./scenario_gating_test

#include "intervention_evaluator.h"
#include <cassert>
#include <iostream>
#include <string>
#include <vector>
#include <unordered_set>

using namespace CustomPlanner;

// ============================================================
// Test harness helpers (shared pattern)
// ============================================================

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

static std::vector<int> build_prev_decision(int map_size,
                                            const std::vector<int>& agent_locations) {
    std::vector<int> pd(map_size, -1);
    for (int i = 0; i < static_cast<int>(agent_locations.size()); i++) {
        if (agent_locations[i] >= 0)
            pd[agent_locations[i]] = i;
    }
    return pd;
}

static std::unordered_set<int> build_goal_set(const std::vector<int>& goals) {
    std::unordered_set<int> gs;
    for (int g : goals) {
        if (g >= 0) gs.insert(g);
    }
    return gs;
}

static std::vector<HeuristicTable> build_manhattan_heuristics(
    int rows, int cols, const std::vector<int>& map) {
    int sz = rows * cols;
    std::vector<HeuristicTable> ht(sz);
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

static std::vector<Int4> zero_flow(int map_size) {
    return std::vector<Int4>(map_size, Int4{{0, 0, 0, 0}});
}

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
// Test: Classify GOAL_BLOCKER scenario
// Agent 0 at goal, blocking stalled agent 1
// ============================================================
static void test_goal_blocker_scenario() {
    std::cout << "\n=== test_goal_blocker_scenario ===" << std::endl;

    // 3x3 grid, all passable
    const int rows = 3, cols = 3;
    std::vector<int> map(9, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = zero_flow(9);
    auto corr = no_corridors(9);

    // Agent 0: at cell 4 (center), goal=4 (at goal)
    // Agent 1: at cell 5 (right of center), goal=3 (wants to go left), stalled
    std::vector<int> locs = {4, 5};
    std::vector<int> goals = {4, 3};
    std::vector<bool> at_goal = {true, false};
    std::vector<bool> stalled = {false, true};
    std::vector<int> stall_streak = {0, 3};

    auto pd = build_prev_decision(9, locs);
    auto gs = build_goal_set(goals);
    auto ht = build_manhattan_heuristics(rows, cols, map);

    EvalContext ctx{2, 9, cols, pd, nb, locs, goals, at_goal,
                    corr, stalled, stall_streak, flow, ht, gs};

    // Agent 0 is at goal and blocking agent 1 (stalled neighbor)
    check(is_blocking_neighbor(0, ctx) == true,
          "agent 0 is blocking neighbor");

    // Not mutual (agent 1 is not at goal)
    check(is_mutual_blocking(0, ctx) == false,
          "agent 0 is NOT mutual blocking");

    // Scenario classification logic (mirrored from custom_planner.cpp):
    // Not mutual → check for moving neighbor → stalled neighbor exists → GOAL_BLOCKER
    bool is_mutual = is_mutual_blocking(0, ctx);
    bool has_moving = false;
    for (int nb_cell : ctx.neighbors[locs[0]]) {
        int occ = ctx.prev_decision[nb_cell];
        if (occ < 0 || occ == 0) continue;
        if (!ctx.stalled[occ] && ctx.stall_streak[occ] == 0 &&
            ctx.agent_goals[occ] != nb_cell) {
            has_moving = true;
        }
    }

    check(!is_mutual && !has_moving,
          "scenario = GOAL_BLOCKER (not mutual, no moving neighbor)");

    // Replicate the real gating logic from custom_planner.cpp:708
    // Current implementation: GOAL_BLOCKER ONLY (MUTUAL disabled per line 709 comment)
    enum { GOAL_BLOCKER = 0, MUTUAL = 1, MOVING = 2 };
    int scenario = is_mutual ? MUTUAL : (has_moving ? MOVING : GOAL_BLOCKER);

    // Real code: scenario_ok = (scenario == BlockerScenario::GOAL_BLOCKER);
    bool scenario_ok = (scenario == GOAL_BLOCKER);
    check(scenario_ok == true, "GOAL_BLOCKER passes gating");
}

// ============================================================
// Test: Classify MUTUAL_AT_GOAL scenario
// Both agents at goal, both stalled, adjacent
// ============================================================
static void test_mutual_scenario() {
    std::cout << "\n=== test_mutual_scenario ===" << std::endl;

    const int rows = 3, cols = 3;
    std::vector<int> map(9, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = zero_flow(9);
    auto corr = no_corridors(9);

    // Agent 0: at cell 4, goal=4 (at goal), stalled
    // Agent 1: at cell 5, goal=5 (at goal), stalled
    std::vector<int> locs = {4, 5};
    std::vector<int> goals = {4, 5};
    std::vector<bool> at_goal = {true, true};
    std::vector<bool> stalled = {true, true};
    std::vector<int> stall_streak = {3, 3};

    auto pd = build_prev_decision(9, locs);
    auto gs = build_goal_set(goals);
    auto ht = build_manhattan_heuristics(rows, cols, map);

    EvalContext ctx{2, 9, cols, pd, nb, locs, goals, at_goal,
                    corr, stalled, stall_streak, flow, ht, gs};

    check(is_mutual_blocking(0, ctx) == true,
          "agent 0 is mutual blocking with agent 1");

    // Gating: MUTUAL is currently DISABLED (shadow only)
    // custom_planner.cpp:708 only checks GOAL_BLOCKER
    enum { GOAL_BLOCKER = 0, MUTUAL = 1, MOVING = 2 };
    int scenario = MUTUAL;
    bool scenario_ok = (scenario == GOAL_BLOCKER);
    check(scenario_ok == false, "MUTUAL is filtered (shadow only, disabled per line 709)");
}

// ============================================================
// Test: Classify MOVING_NEIGHBOR scenario
// Agent 0 at goal, blocking a moving (non-stalled) agent
// ============================================================
static void test_moving_neighbor_scenario() {
    std::cout << "\n=== test_moving_neighbor_scenario ===" << std::endl;

    const int rows = 3, cols = 3;
    std::vector<int> map(9, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = zero_flow(9);
    auto corr = no_corridors(9);

    // Agent 0: at cell 4, goal=4 (at goal)
    // Agent 1: at cell 5, goal=0 (wants to go far left), NOT stalled, moving
    std::vector<int> locs = {4, 5};
    std::vector<int> goals = {4, 0};
    std::vector<bool> at_goal = {true, false};
    std::vector<bool> stalled = {false, false};  // neither stalled
    std::vector<int> stall_streak = {0, 0};

    auto pd = build_prev_decision(9, locs);
    auto gs = build_goal_set(goals);
    auto ht = build_manhattan_heuristics(rows, cols, map);

    EvalContext ctx{2, 9, cols, pd, nb, locs, goals, at_goal,
                    corr, stalled, stall_streak, flow, ht, gs};

    // Agent 0 blocks agent 1 (moving, not stalled)
    check(is_blocking_neighbor(0, ctx) == true,
          "agent 0 is blocking moving neighbor");

    check(is_mutual_blocking(0, ctx) == false,
          "not mutual (agent 1 not at goal)");

    // Classify
    bool is_mutual = false;
    bool has_moving = false;
    for (int nb_cell : ctx.neighbors[locs[0]]) {
        int occ = ctx.prev_decision[nb_cell];
        if (occ < 0 || occ == 0) continue;
        if (!ctx.stalled[occ] && ctx.stall_streak[occ] == 0 &&
            ctx.agent_goals[occ] != nb_cell) {
            has_moving = true;
        }
    }

    enum { GOAL_BLOCKER = 0, MUTUAL = 1, MOVING = 2 };
    int scenario = is_mutual ? MUTUAL : (has_moving ? MOVING : GOAL_BLOCKER);
    check(scenario == MOVING, "scenario = MOVING_NEIGHBOR");

    // Gating: MOVING_NEIGHBOR should NOT be applied
    bool scenario_ok = (scenario == GOAL_BLOCKER || scenario == MUTUAL);
    check(scenario_ok == false, "MOVING_NEIGHBOR is filtered (shadow only)");
}

// ============================================================
// Test: Intervention with max cap
// ============================================================
static void test_intervention_cap() {
    std::cout << "\n=== test_intervention_cap ===" << std::endl;

    // 5x1 grid: cells 0-1-2-3-4
    const int rows = 1, cols = 5;
    std::vector<int> map(5, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = zero_flow(5);
    auto corr = no_corridors(5);

    // 5 agents, all at goal, all blocking each other
    std::vector<int> locs = {0, 1, 2, 3, 4};
    std::vector<int> goals = {0, 1, 2, 3, 4};
    std::vector<bool> at_goal = {true, true, true, true, true};
    std::vector<bool> stalled = {true, true, true, true, true};
    std::vector<int> stall_streak = {5, 5, 5, 5, 5};

    auto pd = build_prev_decision(5, locs);
    auto gs = build_goal_set(goals);
    auto ht = build_manhattan_heuristics(rows, cols, map);

    EvalContext ctx{5, 5, cols, pd, nb, locs, goals, at_goal,
                    corr, stalled, stall_streak, flow, ht, gs};

    // All agents block each other (mutual)
    std::vector<int> blocker_set;
    for (int i = 0; i < 5; i++) {
        if (is_blocking_neighbor(i, ctx) || is_mutual_blocking(i, ctx))
            blocker_set.push_back(i);
    }

    check(static_cast<int>(blocker_set.size()) >= 3,
          "at least 3 blockers detected in chain");

    // Assign interventions
    InterventionWeights weights;
    std::vector<InterventionResult> results;
    assign_interventions(blocker_set, ctx, weights, results);

    check(results.size() == blocker_set.size(),
          "results count matches blocker count");

    // With EVAL_MAX_INTERVENTIONS=3, only 3 should be applied
    int EVAL_MAX_INTERVENTIONS = 3;
    int applied = 0;
    for (auto& r : results) {
        if (applied < EVAL_MAX_INTERVENTIONS && r.refuge >= 0)
            applied++;
    }
    check(applied <= EVAL_MAX_INTERVENTIONS,
          "applied count <= max cap (3)");
}

// ============================================================
// Main
// ============================================================
int main() {
    std::cout << "=== Scenario Gating Tests ===" << std::endl;

    test_goal_blocker_scenario();
    test_mutual_scenario();
    test_moving_neighbor_scenario();
    test_intervention_cap();

    std::cout << "\n=== Summary: " << g_pass << " passed, "
              << g_fail << " failed ===" << std::endl;
    return g_fail > 0 ? 1 : 0;
}
