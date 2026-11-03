// Unit test: Hot-path priority Frank-Wolfe ordering (Phase 1).
// Tests the new FW metric computation and sorting logic.
// Based on TFO (AAAI 2024): prioritize agents by traffic cost contribution.
//
// Build: g++ -std=c++17 -O2 -I../default_planner -I../custom_planner -I../inc \
//        -o hot_path_fw_test tests/hot_path_fw_test.cpp
// Run:   ./hot_path_fw_test

#include <cassert>
#include <iostream>
#include <vector>
#include <array>
#include <algorithm>
#include <numeric>
#include <cmath>
#include <cstdlib>

// ============================================================
// Replicate data structures for standalone testing
// ============================================================

struct Int4 {
    int d[4] = {0, 0, 0, 0};
};

// Trajectory = sequence of cell IDs
using Traj = std::vector<int>;

// Direction from cell diff (simplified: 0=E, 1=S, 2=W, 3=N)
static int get_d_test(int diff, int cols) {
    if (diff == 1) return 0;       // East
    if (diff == cols) return 1;    // South
    if (diff == -1) return 2;     // West
    if (diff == -cols) return 3;  // North
    return -1;
}

// ============================================================
// Hot-path metric: the core logic to be implemented
// ============================================================

constexpr int HOT_EDGE_THRESHOLD = 3;

struct HotPathMetric {
    int id;
    int congestion_contribution;  // sum of flow on agent's traj edges
    int hot_edge_count;           // count of edges where S > HOT_EDGE_THRESHOLD
    int deviation;
    int last_replan_t;
    int rand_val;
};

// Compute congestion contribution for a single agent's trajectory.
// This sums the same-direction flow count on each edge of the trajectory.
static HotPathMetric compute_hot_path_metric(
    int agent_id,
    const Traj& traj,
    const std::vector<Int4>& flow,
    int cols,
    int deviation,
    int last_replan_t,
    int rand_val)
{
    HotPathMetric m;
    m.id = agent_id;
    m.congestion_contribution = 0;
    m.hot_edge_count = 0;
    m.deviation = deviation;
    m.last_replan_t = last_replan_t;
    m.rand_val = rand_val;

    if (traj.size() <= 1) return m;

    for (size_t j = 1; j < traj.size(); j++) {
        int prev = traj[j - 1];
        int curr = traj[j];
        int diff = curr - prev;
        int d = get_d_test(diff, cols);
        if (d < 0) continue;

        int S = flow[prev].d[d];
        m.congestion_contribution += S;
        if (S > HOT_EDGE_THRESHOLD) {
            m.hot_edge_count++;
        }
    }

    return m;
}

// Sort comparator: hot-path priority ordering
// 1. hot_edge_count DESC (agents on congested edges first)
// 2. congestion_contribution DESC
// 3. deviation DESC
// 4. last_replan_t ASC (oldest first)
// 5. random tiebreak
static bool hot_path_cmp(const HotPathMetric& a, const HotPathMetric& b) {
    if (a.hot_edge_count != b.hot_edge_count)
        return a.hot_edge_count > b.hot_edge_count;
    if (a.congestion_contribution != b.congestion_contribution)
        return a.congestion_contribution > b.congestion_contribution;
    if (a.deviation != b.deviation)
        return a.deviation > b.deviation;
    if (a.last_replan_t != b.last_replan_t)
        return a.last_replan_t < b.last_replan_t;
    return a.rand_val > b.rand_val;
}

// ============================================================
// Test infrastructure
// ============================================================
static int tests_passed = 0;
static int tests_total = 0;

#define CHECK(cond, msg) do { \
    tests_total++; \
    if (!(cond)) { \
        std::cerr << "FAIL: " << msg << " (line " << __LINE__ << ")" << std::endl; \
        assert(false); \
    } else { \
        tests_passed++; \
    } \
} while(0)

// ============================================================
// Test: congestion_contribution computation
// ============================================================

void test_empty_traj_zero_contribution() {
    std::vector<Int4> flow(100);
    Traj empty_traj = {};
    auto m = compute_hot_path_metric(0, empty_traj, flow, 10, 0, 0, 0);
    CHECK(m.congestion_contribution == 0, "empty traj → 0 congestion");
    CHECK(m.hot_edge_count == 0, "empty traj → 0 hot edges");

    Traj single = {42};
    m = compute_hot_path_metric(0, single, flow, 10, 0, 0, 0);
    CHECK(m.congestion_contribution == 0, "single-cell traj → 0 congestion");

    std::cout << "  test_empty_traj_zero_contribution: PASSED" << std::endl;
}

void test_no_flow_zero_contribution() {
    // 10x10 grid, all flow = 0
    const int cols = 10;
    std::vector<Int4> flow(100);  // all zeros

    // Path: (0,0)→(1,0)→(2,0)→(3,0) = cells 0→1→2→3 (East)
    Traj traj = {0, 1, 2, 3};
    auto m = compute_hot_path_metric(0, traj, flow, cols, 0, 0, 0);
    CHECK(m.congestion_contribution == 0, "zero flow → 0 congestion");
    CHECK(m.hot_edge_count == 0, "zero flow → 0 hot edges");

    std::cout << "  test_no_flow_zero_contribution: PASSED" << std::endl;
}

void test_uniform_flow_contribution() {
    // 10x10 grid, all eastward flow = 5
    const int cols = 10;
    std::vector<Int4> flow(100);
    for (auto& f : flow) f.d[0] = 5;  // East = 5 everywhere

    // Path: 0→1→2→3 (3 edges, all East, S=5 each)
    Traj traj = {0, 1, 2, 3};
    auto m = compute_hot_path_metric(0, traj, flow, cols, 0, 0, 0);
    CHECK(m.congestion_contribution == 15, "3 edges * S=5 = 15");
    CHECK(m.hot_edge_count == 3, "all 3 edges have S=5 > threshold=3");

    std::cout << "  test_uniform_flow_contribution: PASSED" << std::endl;
}

void test_mixed_flow_contribution() {
    // 10x10 grid, varying flow
    const int cols = 10;
    std::vector<Int4> flow(100);

    // Set specific eastward flows
    flow[0].d[0] = 1;   // edge 0→1: S=1 (not hot)
    flow[1].d[0] = 5;   // edge 1→2: S=5 (hot)
    flow[2].d[0] = 2;   // edge 2→3: S=2 (not hot)
    flow[3].d[0] = 10;  // edge 3→4: S=10 (hot)

    Traj traj = {0, 1, 2, 3, 4};
    auto m = compute_hot_path_metric(0, traj, flow, cols, 0, 0, 0);
    CHECK(m.congestion_contribution == 18, "1+5+2+10=18");
    CHECK(m.hot_edge_count == 2, "S=5 and S=10 are hot (>3)");

    std::cout << "  test_mixed_flow_contribution: PASSED" << std::endl;
}

void test_direction_awareness() {
    // Flow is directional: high East flow should not count for South movement
    const int cols = 10;
    std::vector<Int4> flow(100);
    flow[0].d[0] = 10;  // East flow at cell 0
    flow[0].d[1] = 0;   // South flow at cell 0

    // Path going South: 0→10 (d=1)
    Traj traj_south = {0, 10};
    auto m = compute_hot_path_metric(0, traj_south, flow, cols, 0, 0, 0);
    CHECK(m.congestion_contribution == 0, "South path ignores East flow");
    CHECK(m.hot_edge_count == 0, "no hot edges for South");

    // Path going East: 0→1 (d=0)
    Traj traj_east = {0, 1};
    m = compute_hot_path_metric(0, traj_east, flow, cols, 0, 0, 0);
    CHECK(m.congestion_contribution == 10, "East path sees East flow=10");
    CHECK(m.hot_edge_count == 1, "one hot edge");

    std::cout << "  test_direction_awareness: PASSED" << std::endl;
}

// ============================================================
// Test: sorting order
// ============================================================

void test_hot_edge_count_primary() {
    // Agent A: 3 hot edges, 10 congestion
    // Agent B: 1 hot edge,  20 congestion
    // A should come first (hot_edge_count > congestion_contribution)
    HotPathMetric a{0, 10, 3, 0, 0, 0};
    HotPathMetric b{1, 20, 1, 0, 0, 0};
    CHECK(hot_path_cmp(a, b) == true, "A (3 hot) before B (1 hot)");
    CHECK(hot_path_cmp(b, a) == false, "B not before A");

    std::cout << "  test_hot_edge_count_primary: PASSED" << std::endl;
}

void test_congestion_secondary() {
    // Same hot_edge_count, different congestion
    HotPathMetric a{0, 20, 2, 0, 0, 0};
    HotPathMetric b{1, 10, 2, 0, 0, 0};
    CHECK(hot_path_cmp(a, b) == true, "A (congestion=20) before B (10)");

    std::cout << "  test_congestion_secondary: PASSED" << std::endl;
}

void test_deviation_tertiary() {
    // Same hot+congestion, different deviation
    HotPathMetric a{0, 10, 2, 5, 0, 0};
    HotPathMetric b{1, 10, 2, 3, 0, 0};
    CHECK(hot_path_cmp(a, b) == true, "A (dev=5) before B (dev=3)");

    std::cout << "  test_deviation_tertiary: PASSED" << std::endl;
}

void test_last_replan_quaternary() {
    // Same everything except last_replan_t
    HotPathMetric a{0, 10, 2, 5, 100, 0};  // replanned at t=100
    HotPathMetric b{1, 10, 2, 5, 200, 0};  // replanned at t=200
    CHECK(hot_path_cmp(a, b) == true, "A (older replan) before B (newer)");

    std::cout << "  test_last_replan_quaternary: PASSED" << std::endl;
}

void test_sort_full_ordering() {
    // 5 agents with different characteristics
    std::vector<HotPathMetric> agents = {
        {0, 5,  0, 2, 100, 1},  // low priority: no hot edges
        {1, 15, 3, 1, 50,  2},  // high priority: 3 hot edges
        {2, 20, 3, 0, 200, 3},  // high priority: 3 hot, more congestion
        {3, 8,  1, 5, 150, 4},  // medium: 1 hot edge, high deviation
        {4, 12, 2, 3, 80,  5},  // medium: 2 hot edges
    };

    std::sort(agents.begin(), agents.end(), hot_path_cmp);

    // Expected order:
    // 1st: agent 2 (hot=3, congestion=20)
    // 2nd: agent 1 (hot=3, congestion=15)
    // 3rd: agent 4 (hot=2, congestion=12)
    // 4th: agent 3 (hot=1, congestion=8)
    // 5th: agent 0 (hot=0, congestion=5)
    CHECK(agents[0].id == 2, "1st: agent 2 (hot=3, cong=20)");
    CHECK(agents[1].id == 1, "2nd: agent 1 (hot=3, cong=15)");
    CHECK(agents[2].id == 4, "3rd: agent 4 (hot=2)");
    CHECK(agents[3].id == 3, "4th: agent 3 (hot=1)");
    CHECK(agents[4].id == 0, "5th: agent 0 (hot=0)");

    std::cout << "  test_sort_full_ordering: PASSED" << std::endl;
}

// ============================================================
// Test: hot-path vs deviation-only comparison
// ============================================================

void test_deviation_only_misses_congested_agents() {
    // Scenario: Agent A has deviation=0 but sits on massively congested path
    //           Agent B has deviation=5 but on uncongested path
    // Deviation-only FW would replan B first. Hot-path FW replans A first.

    const int cols = 10;
    std::vector<Int4> flow(100);

    // Congested corridor: cells 0-4 have East flow = 8
    for (int i = 0; i < 5; i++) flow[i].d[0] = 8;

    // Agent A: on congested path 0→1→2→3→4, deviation=0
    Traj traj_a = {0, 1, 2, 3, 4};
    auto ma = compute_hot_path_metric(0, traj_a, flow, cols, 0, 0, 1);

    // Agent B: on clean path 50→51→52→53→54, deviation=5
    Traj traj_b = {50, 51, 52, 53, 54};
    auto mb = compute_hot_path_metric(1, traj_b, flow, cols, 5, 0, 2);

    // Deviation-only: B first (dev=5 > dev=0)
    CHECK(mb.deviation > ma.deviation, "deviation-only prefers B");

    // Hot-path: A first (hot_edge_count=4, congestion=32 vs 0)
    CHECK(ma.hot_edge_count == 4, "A has 4 hot edges");
    CHECK(mb.hot_edge_count == 0, "B has 0 hot edges");
    CHECK(hot_path_cmp(ma, mb) == true, "hot-path prefers A (congested)");

    std::cout << "  test_deviation_only_misses_congested_agents: PASSED" << std::endl;
}

void test_convergence_scenario() {
    // Simulate: 4 agents all going East through cells 0-4.
    // After first FW round replans agent with highest congestion,
    // the remaining agents should have lower congestion_contribution.
    const int cols = 10;
    std::vector<Int4> flow(100);

    // 4 agents going East: each contributes +1 to eastward flow
    std::vector<Traj> trajs = {
        {0, 1, 2, 3, 4},
        {0, 1, 2, 3, 4},
        {0, 1, 2, 3, 4},
        {0, 1, 2, 3, 4},
    };

    // Build flow from trajectories
    for (const auto& t : trajs) {
        for (size_t j = 1; j < t.size(); j++) {
            int d = get_d_test(t[j] - t[j-1], cols);
            if (d >= 0) flow[t[j-1]].d[d]++;
        }
    }

    // All edges 0→1, 1→2, 2→3, 3→4 have S=4
    CHECK(flow[0].d[0] == 4, "edge 0→1 flow=4");
    CHECK(flow[1].d[0] == 4, "edge 1→2 flow=4");

    // Compute metrics for all 4 agents
    std::vector<HotPathMetric> metrics;
    for (int i = 0; i < 4; i++) {
        metrics.push_back(compute_hot_path_metric(i, trajs[i], flow, cols, 0, 0, i));
    }

    // All agents have same congestion_contribution = 4*4 = 16
    for (int i = 0; i < 4; i++) {
        CHECK(metrics[i].congestion_contribution == 16,
              "agent has congestion=16 (4 edges * S=4)");
        CHECK(metrics[i].hot_edge_count == 4,
              "agent has 4 hot edges (S=4 > threshold=3)");
    }

    // Simulate removing one agent's trajectory (FW replan):
    // Remove agent 0's flow contribution
    for (size_t j = 1; j < trajs[0].size(); j++) {
        int d = get_d_test(trajs[0][j] - trajs[0][j-1], cols);
        if (d >= 0) flow[trajs[0][j-1]].d[d]--;
    }

    // Now S=3 on each edge
    CHECK(flow[0].d[0] == 3, "after removal: edge 0→1 flow=3");

    // Remaining agents' congestion_contribution drops to 3*4 = 12
    auto m1 = compute_hot_path_metric(1, trajs[1], flow, cols, 0, 0, 1);
    CHECK(m1.congestion_contribution == 12, "remaining agent congestion=12");
    // S=3 is NOT > HOT_EDGE_THRESHOLD=3 (strictly greater)
    CHECK(m1.hot_edge_count == 0, "S=3 is at threshold, not above → 0 hot");

    std::cout << "  test_convergence_scenario: PASSED" << std::endl;
}

// ============================================================
// Test: edge cases
// ============================================================

void test_bidirectional_path() {
    // Path that goes East then West (U-turn): 0→1→0
    const int cols = 10;
    std::vector<Int4> flow(100);
    flow[0].d[0] = 5;  // East flow at 0
    flow[1].d[2] = 3;  // West flow at 1

    Traj traj = {0, 1, 0};
    auto m = compute_hot_path_metric(0, traj, flow, cols, 0, 0, 0);
    // edge 0→1 (East): S = flow[0].d[0] = 5
    // edge 1→0 (West): S = flow[1].d[2] = 3
    CHECK(m.congestion_contribution == 8, "5+3=8");
    CHECK(m.hot_edge_count == 1, "only S=5 > 3");

    std::cout << "  test_bidirectional_path: PASSED" << std::endl;
}

void test_large_agent_count() {
    // Simulate 200 agents with random trajectories
    const int cols = 10;
    const int map_size = 100;
    std::vector<Int4> flow(map_size);

    srand(42);
    std::vector<Traj> trajs(200);
    for (int i = 0; i < 200; i++) {
        int start = rand() % (map_size - 5);
        trajs[i] = {start, start + 1, start + 2};
        for (size_t j = 1; j < trajs[i].size(); j++) {
            int d = get_d_test(trajs[i][j] - trajs[i][j-1], cols);
            if (d >= 0 && trajs[i][j-1] < map_size)
                flow[trajs[i][j-1]].d[d]++;
        }
    }

    // Compute metrics for all agents
    std::vector<HotPathMetric> metrics;
    for (int i = 0; i < 200; i++) {
        metrics.push_back(compute_hot_path_metric(
            i, trajs[i], flow, cols, rand() % 10, i, rand()));
    }

    // Sort should not crash
    std::sort(metrics.begin(), metrics.end(), hot_path_cmp);

    // First agent should have highest hot_edge_count
    for (size_t i = 1; i < metrics.size(); i++) {
        CHECK(metrics[0].hot_edge_count >= metrics[i].hot_edge_count,
              "first has highest hot_edge_count");
    }

    // Verify monotonicity of primary sort key
    for (size_t i = 1; i < metrics.size(); i++) {
        CHECK(metrics[i-1].hot_edge_count >= metrics[i].hot_edge_count,
              "hot_edge_count is non-increasing");
    }

    std::cout << "  test_large_agent_count: PASSED (200 agents)" << std::endl;
}

// ============================================================
// Test: performance (compute cost)
// ============================================================

void test_compute_cost_linear() {
    // Verify that compute cost scales linearly with traj length
    const int cols = 100;
    std::vector<Int4> flow(10000);
    for (auto& f : flow) f.d[0] = 2;

    // Short traj (5 edges)
    Traj short_traj;
    for (int i = 0; i < 6; i++) short_traj.push_back(i);
    auto ms = compute_hot_path_metric(0, short_traj, flow, cols, 0, 0, 0);
    CHECK(ms.congestion_contribution == 10, "5 edges * S=2 = 10");

    // Long traj (100 edges)
    Traj long_traj;
    for (int i = 0; i < 101; i++) long_traj.push_back(i);
    auto ml = compute_hot_path_metric(0, long_traj, flow, cols, 0, 0, 0);
    CHECK(ml.congestion_contribution == 200, "100 edges * S=2 = 200");

    std::cout << "  test_compute_cost_linear: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Hot-Path Priority Frank-Wolfe Tests (Phase 1) ===" << std::endl;

    std::cout << std::endl << "--- Congestion contribution ---" << std::endl;
    test_empty_traj_zero_contribution();
    test_no_flow_zero_contribution();
    test_uniform_flow_contribution();
    test_mixed_flow_contribution();
    test_direction_awareness();

    std::cout << std::endl << "--- Sorting order ---" << std::endl;
    test_hot_edge_count_primary();
    test_congestion_secondary();
    test_deviation_tertiary();
    test_last_replan_quaternary();
    test_sort_full_ordering();

    std::cout << std::endl << "--- Hot-path vs deviation-only ---" << std::endl;
    test_deviation_only_misses_congested_agents();
    test_convergence_scenario();

    std::cout << std::endl << "--- Edge cases ---" << std::endl;
    test_bidirectional_path();
    test_large_agent_count();
    test_compute_cost_linear();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total
              << " tests PASSED." << std::endl;
    return 0;
}
