// Unit test: Feature extraction for bandit/ML input.
// Verifies normalization, range, and correctness of InterventionFeatures.
//
// Build:
//   g++ -std=c++17 -O2 -I custom_planner \
//       -o feature_extraction_test \
//       tests/feature_extraction_test.cpp \
//       custom_planner/intervention_evaluator.cpp
//
// Run:
//   ./feature_extraction_test

#include "intervention_evaluator.h"
#include <cassert>
#include <iostream>
#include <vector>
#include <unordered_set>
#include <cmath>
#include <algorithm>

using namespace CustomPlanner;

// ============================================================
// InterventionFeatures — extracted from EvalContext for ML input
// ============================================================
struct InterventionFeatures {
    // Blocker features
    float stall_streak;          // normalized: min(stall, 10) / 10
    float at_goal;               // 0 or 1
    float degree;                // neighbors.size() / 4.0
    float local_occupancy;       // occupied_neighbors / total_neighbors
    float local_stalled_frac;    // stalled_neighbors / max(1, occupied_neighbors)

    // Refuge features
    float refuge_degree;         // refuge neighbors.size() / 4.0
    float roundtrip_detour_norm; // min(detour, 20) / 20.0
    float refuge_flow;           // min(flow_sum, 20) / 20.0
    float freed_score;           // freed_by_vacancy: 0 or 1
    float cascade_score;         // min(cascade, 4) / 4.0

    // Context features
    float map_type;              // 0, 0.25, 0.5, 0.75, 1.0
    float cycle_frac;            // current_cycle / 5000.0
    float global_stalled_frac;   // global_stalled / num_agents
};

static float classify_map(const std::string& name) {
    if (name.find("random") != std::string::npos) return 0.0f;
    if (name.find("paris") != std::string::npos || name.find("Paris") != std::string::npos) return 0.25f;
    if (name.find("brc") != std::string::npos) return 0.5f;
    if (name.find("warehouse") != std::string::npos) return 0.75f;
    if (name.find("sortation") != std::string::npos) return 1.0f;
    return 0.0f;
}

static InterventionFeatures extract_features(
    int blocker, int refuge, const EvalContext& ctx,
    const std::string& map_name, int current_cycle, int global_stalled)
{
    InterventionFeatures f;

    // Blocker features
    f.stall_streak = std::min(ctx.stall_streak[blocker], 10) / 10.0f;
    f.at_goal = ctx.at_goal[blocker] ? 1.0f : 0.0f;
    int bloc_loc = ctx.agent_locations[blocker];
    f.degree = static_cast<float>(ctx.neighbors[bloc_loc].size()) / 4.0f;

    int occ = 0, stalled_nb = 0;
    for (int nb : ctx.neighbors[bloc_loc]) {
        int a = ctx.prev_decision[nb];
        if (a >= 0 && a != blocker) {
            occ++;
            if (ctx.stalled[a] || ctx.stall_streak[a] > 0) stalled_nb++;
        }
    }
    int total_nb = static_cast<int>(ctx.neighbors[bloc_loc].size());
    f.local_occupancy = (total_nb > 0) ? static_cast<float>(occ) / total_nb : 0.0f;
    f.local_stalled_frac = (occ > 0) ? static_cast<float>(stalled_nb) / occ : 0.0f;

    // Refuge features
    if (refuge >= 0 && refuge < ctx.map_size) {
        f.refuge_degree = static_cast<float>(ctx.neighbors[refuge].size()) / 4.0f;
        float detour = roundtrip_detour(blocker, refuge, ctx);
        f.roundtrip_detour_norm = std::min(detour, 20.0f) / 20.0f;
        float flow_sum = vertex_flow_sum(refuge, ctx);
        f.refuge_flow = std::min(flow_sum, 20.0f) / 20.0f;
        f.freed_score = static_cast<float>(freed_by_vacancy(blocker, refuge, ctx));
        float cascade = static_cast<float>(cascade_potential(blocker, ctx));
        f.cascade_score = std::min(cascade, 4.0f) / 4.0f;
    } else {
        f.refuge_degree = 0.0f;
        f.roundtrip_detour_norm = 1.0f;  // worst case
        f.refuge_flow = 0.0f;
        f.freed_score = 0.0f;
        f.cascade_score = 0.0f;
    }

    // Context features
    f.map_type = classify_map(map_name);
    f.cycle_frac = std::min(static_cast<float>(current_cycle), 5000.0f) / 5000.0f;
    f.global_stalled_frac = (ctx.num_agents > 0)
        ? static_cast<float>(global_stalled) / ctx.num_agents : 0.0f;

    return f;
}

// ============================================================
// Helpers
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
                                            const std::vector<int>& locs) {
    std::vector<int> pd(map_size, -1);
    for (int i = 0; i < static_cast<int>(locs.size()); i++) {
        if (locs[i] >= 0) pd[locs[i]] = i;
    }
    return pd;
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

static void check_range(float val, float lo, float hi, const std::string& name) {
    check(val >= lo && val <= hi,
          name + " in [" + std::to_string(lo) + ", " + std::to_string(hi) + "] (got " + std::to_string(val) + ")");
}

// ============================================================
// Test: All features in [0, 1] range
// ============================================================
static void test_feature_range() {
    std::cout << "\n=== test_feature_range ===" << std::endl;

    const int rows = 4, cols = 4;
    std::vector<int> map(16, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = std::vector<Int4>(16, Int4{{2, 3, 1, 4}});
    auto corr = std::vector<int>(16, -1);

    // Agent 0: at cell 5, goal=5 (at goal), stall_streak=7
    // Agent 1: at cell 6, goal=0 (not at goal), stall_streak=0, stalled
    std::vector<int> locs = {5, 6};
    std::vector<int> goals = {5, 0};
    std::vector<bool> at_goal = {true, false};
    std::vector<bool> stalled = {false, true};
    std::vector<int> stall_streak = {7, 0};

    auto pd = build_prev_decision(16, locs);
    auto gs = std::unordered_set<int>{5, 0};
    auto ht = build_manhattan_heuristics(rows, cols, map);

    EvalContext ctx{2, 16, cols, pd, nb, locs, goals, at_goal,
                    corr, stalled, stall_streak, flow, ht, gs};

    int refuge = 9;  // cell below center
    auto f = extract_features(0, refuge, ctx, "warehouse_small.map", 2500, 1);

    check_range(f.stall_streak, 0.0f, 1.0f, "stall_streak");
    check_range(f.at_goal, 0.0f, 1.0f, "at_goal");
    check_range(f.degree, 0.0f, 1.0f, "degree");
    check_range(f.local_occupancy, 0.0f, 1.0f, "local_occupancy");
    check_range(f.local_stalled_frac, 0.0f, 1.0f, "local_stalled_frac");
    check_range(f.refuge_degree, 0.0f, 1.0f, "refuge_degree");
    check_range(f.roundtrip_detour_norm, 0.0f, 1.0f, "roundtrip_detour_norm");
    check_range(f.refuge_flow, 0.0f, 1.0f, "refuge_flow");
    check_range(f.freed_score, 0.0f, 1.0f, "freed_score");
    check_range(f.cascade_score, 0.0f, 1.0f, "cascade_score");
    check_range(f.map_type, 0.0f, 1.0f, "map_type");
    check_range(f.cycle_frac, 0.0f, 1.0f, "cycle_frac");
    check_range(f.global_stalled_frac, 0.0f, 1.0f, "global_stalled_frac");
}

// ============================================================
// Test: Specific feature values
// ============================================================
static void test_specific_values() {
    std::cout << "\n=== test_specific_values ===" << std::endl;

    const int rows = 3, cols = 3;
    std::vector<int> map(9, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = std::vector<Int4>(9, Int4{{0, 0, 0, 0}});
    auto corr = std::vector<int>(9, -1);

    // Agent 0: at cell 4 (center, degree=4), stall_streak=10
    std::vector<int> locs = {4};
    std::vector<int> goals = {4};
    std::vector<bool> at_goal = {true};
    std::vector<bool> stalled = {false};
    std::vector<int> stall_streak = {10};

    auto pd = build_prev_decision(9, locs);
    auto gs = std::unordered_set<int>{4};
    auto ht = build_manhattan_heuristics(rows, cols, map);

    EvalContext ctx{1, 9, cols, pd, nb, locs, goals, at_goal,
                    corr, stalled, stall_streak, flow, ht, gs};

    auto f = extract_features(0, 5, ctx, "warehouse_small.map", 5000, 0);

    check(f.stall_streak == 1.0f, "stall_streak=10 → feature=1.0");
    check(f.at_goal == 1.0f, "at_goal=true → feature=1.0");
    check(f.degree == 1.0f, "center cell degree=4 → 4/4=1.0");
    check(f.local_occupancy == 0.0f, "no occupied neighbors → 0.0");
    check(f.cycle_frac == 1.0f, "cycle=5000 → 5000/5000=1.0");
    check(f.global_stalled_frac == 0.0f, "no stalled agents → 0.0");
}

// ============================================================
// Test: Map type encoding
// ============================================================
static void test_map_type_encoding() {
    std::cout << "\n=== test_map_type_encoding ===" << std::endl;

    check(classify_map("random-32-32-20.map") == 0.0f, "random → 0.0");
    check(classify_map("Paris_1_256.map") == 0.25f, "Paris → 0.25");
    check(classify_map("brc202d.map") == 0.5f, "brc202d → 0.5");
    check(classify_map("warehouse_small.map") == 0.75f, "warehouse → 0.75");
    check(classify_map("sortation_large.map") == 1.0f, "sortation → 1.0");
    check(classify_map("unknown_map.map") == 0.0f, "unknown → 0.0 (default)");
}

// ============================================================
// Test: Edge cases
// ============================================================
static void test_edge_cases() {
    std::cout << "\n=== test_edge_cases ===" << std::endl;

    const int rows = 3, cols = 3;
    std::vector<int> map(9, 0);
    auto nb = build_neighbors(rows, cols, map);
    auto flow = std::vector<Int4>(9, Int4{{0, 0, 0, 0}});
    auto corr = std::vector<int>(9, -1);

    std::vector<int> locs = {4};
    std::vector<int> goals = {4};
    std::vector<bool> at_goal = {true};
    std::vector<bool> stalled = {false};
    std::vector<int> stall_streak = {100};  // very large

    auto pd = build_prev_decision(9, locs);
    auto gs = std::unordered_set<int>{4};
    auto ht = build_manhattan_heuristics(rows, cols, map);

    EvalContext ctx{1, 9, cols, pd, nb, locs, goals, at_goal,
                    corr, stalled, stall_streak, flow, ht, gs};

    // Stall streak clamped at 10
    auto f = extract_features(0, 5, ctx, "warehouse", 10000, 1);
    check(f.stall_streak == 1.0f, "stall_streak=100 clamped to 1.0");
    check(f.cycle_frac == 1.0f, "cycle=10000 clamped to 1.0");

    // Invalid refuge (-1)
    auto f2 = extract_features(0, -1, ctx, "warehouse", 0, 0);
    check(f2.refuge_degree == 0.0f, "invalid refuge → refuge_degree=0");
    check(f2.roundtrip_detour_norm == 1.0f, "invalid refuge → worst detour");
}

// ============================================================
// Main
// ============================================================
int main() {
    std::cout << "=== Feature Extraction Tests ===" << std::endl;

    test_feature_range();
    test_specific_values();
    test_map_type_encoding();
    test_edge_cases();

    std::cout << "\n=== Summary: " << g_pass << " passed, "
              << g_fail << " failed ===" << std::endl;
    return g_fail > 0 ? 1 : 0;
}
