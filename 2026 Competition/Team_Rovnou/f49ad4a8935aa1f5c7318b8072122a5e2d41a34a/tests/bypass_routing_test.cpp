// Bypass routing test.
// Tests whether adding flow penalty on stuck cells helps agents
// AVOID entering congested corridors (not escape from within).
//
// Key insight from previous tests: once agents are IN a corridor chain,
// no priority manipulation helps (1D = no escape room).
// The fix must be PREVENTIVE: stop agents from entering congested corridors.
//
// This test verifies: if planner adds flow cost on stuck cells,
// do NEW agents choose alternative routes?
//
// Build: g++ -std=c++17 -O2 -o bypass_routing_test \
//        tests/bypass_routing_test.cpp
// Run:   ./bypass_routing_test

#include <cassert>
#include <iostream>
#include <vector>
#include <queue>
#include <algorithm>
#include <iomanip>
#include <random>
#include <unordered_set>

static int manhattan(int a, int b, int cols) {
    return std::abs(a/cols - b/cols) + std::abs(a%cols - b%cols);
}

struct Grid {
    int rows, cols;
    std::vector<int> map;
    std::vector<int> neighbors(int loc) const {
        std::vector<int> nbs;
        int r = loc / cols, c = loc % cols;
        if (c < cols-1 && map[loc+1] == 0) nbs.push_back(loc+1);
        if (r < rows-1 && map[loc+cols] == 0) nbs.push_back(loc+cols);
        if (c > 0 && map[loc-1] == 0) nbs.push_back(loc-1);
        if (r > 0 && map[loc-cols] == 0) nbs.push_back(loc-cols);
        return nbs;
    }

    // BFS shortest path
    std::vector<int> bfs_path(int s, int g) const {
        if (s == g) return {s};
        std::vector<int> parent(rows * cols, -1);
        std::queue<int> q; q.push(s); parent[s] = s;
        while (!q.empty()) {
            int cur = q.front(); q.pop();
            if (cur == g) break;
            for (int nb : neighbors(cur))
                if (parent[nb] < 0) { parent[nb] = cur; q.push(nb); }
        }
        if (parent[g] < 0) return {};
        std::vector<int> path;
        for (int c = g; c != s; c = parent[c]) path.push_back(c);
        path.push_back(s);
        std::reverse(path.begin(), path.end());
        return path;
    }

    // A* with cost penalty on certain cells
    std::vector<int> astar_avoid(int s, int g, const std::vector<float>& penalty) const {
        if (s == g) return {s};
        struct Node { int loc; float f; int parent; };
        std::vector<float> g_cost(rows * cols, 1e9f);
        std::vector<int> parent(rows * cols, -1);
        // Simple priority queue
        std::vector<std::pair<float, int>> open;
        g_cost[s] = 0;
        parent[s] = s;
        open.push_back({static_cast<float>(manhattan(s, g, cols)), s});

        while (!open.empty()) {
            std::sort(open.begin(), open.end());
            auto [f, cur] = open[0];
            open.erase(open.begin());
            if (cur == g) break;
            for (int nb : neighbors(cur)) {
                float cost = g_cost[cur] + 1.0f + penalty[nb];
                if (cost < g_cost[nb]) {
                    g_cost[nb] = cost;
                    parent[nb] = cur;
                    float h = static_cast<float>(manhattan(nb, g, cols));
                    open.push_back({cost + h, nb});
                }
            }
        }
        if (parent[g] < 0) return {};
        std::vector<int> path;
        for (int c = g; c != s; c = parent[c]) path.push_back(c);
        path.push_back(s);
        std::reverse(path.begin(), path.end());
        return path;
    }
};

// ============================================================
// Tests
// ============================================================
static int tests_passed = 0;
static int tests_total = 0;
#define CHECK(cond, msg) do { \
    tests_total++; \
    if (!(cond)) { \
        std::cerr << "FAIL: " << msg << " (line " << __LINE__ << ")" << std::endl; \
        assert(false); \
    } else { tests_passed++; } \
} while(0)

// ============================================================
// Test 1: 2 routes, one congested → A* with penalty chooses alternative
// ============================================================

void test_two_routes() {
    std::cout << "--- Test: Two routes, one congested ---" << std::endl;

    // 5x7 grid:
    //   S . . . . . G    row 0 (route A: open)
    //   . @ @ @ @ @ .    row 1 (wall)
    //   . . C C C . .    row 2 (route B: corridor, congested)
    //   . @ @ @ @ @ .    row 3 (wall)
    //   . . . . . . .    row 4 (route C: open)
    Grid g{5, 7, std::vector<int>(35, 0)};
    for (int c = 1; c <= 5; c++) { g.map[1*7+c] = 1; g.map[3*7+c] = 1; }

    int start = 0*7+0;  // (0,0)
    int goal = 0*7+6;   // (0,6)

    // BFS: shortest path (will go through row 0 directly)
    auto path_bfs = g.bfs_path(start, goal);
    std::cout << "  BFS path length: " << path_bfs.size() - 1 << " via: ";
    for (int p : path_bfs) std::cout << "(" << p/7 << "," << p%7 << ") ";
    std::cout << std::endl;

    // Now mark row 2 cells (corridor) as congested
    std::vector<float> penalty(35, 0.0f);
    for (int c = 2; c <= 4; c++) penalty[2*7+c] = 10.0f;  // high penalty

    // A* with penalty: should still use row 0 (shortest and uncongested)
    auto path_avoid = g.astar_avoid(start, goal, penalty);
    std::cout << "  A* avoid path length: " << path_avoid.size() - 1 << " via: ";
    for (int p : path_avoid) std::cout << "(" << p/7 << "," << p%7 << ") ";
    std::cout << std::endl;

    // Now test from (4,0) to (0,6) — must go through row 0 or row 2
    int start2 = 4*7+0;
    auto path_bfs2 = g.bfs_path(start2, goal);
    auto path_avoid2 = g.astar_avoid(start2, goal, penalty);

    std::cout << "  From (4,0): BFS len=" << path_bfs2.size()-1
              << " A*-avoid len=" << path_avoid2.size()-1 << std::endl;

    // Check that A* avoids the congested corridor
    bool bfs_uses_congested = false, avoid_uses_congested = false;
    for (int p : path_bfs2) if (penalty[p] > 0) bfs_uses_congested = true;
    for (int p : path_avoid2) if (penalty[p] > 0) avoid_uses_congested = true;

    std::cout << "  BFS uses congested: " << bfs_uses_congested << std::endl;
    std::cout << "  A*-avoid uses congested: " << avoid_uses_congested << std::endl;

    CHECK(!avoid_uses_congested || path_avoid2.size() <= path_bfs2.size(),
          "A* should avoid or not increase path length");

    std::cout << "  test_two_routes: PASSED" << std::endl;
}

// ============================================================
// Test 2: Warehouse-like with congested corridor
// Agents should route around stuck cells
// ============================================================

void test_warehouse_bypass() {
    std::cout << std::endl << "--- Test: Warehouse bypass routing ---" << std::endl;

    // 7x9 warehouse:
    // . . . . . . . . .  row 0 (aisle)
    // . @ . @ . @ . @ .  row 1 (shelf)
    // . @ . @ . @ . @ .  row 2 (shelf)
    // . . . . . . . . .  row 3 (aisle)
    // . @ . @ . @ . @ .  row 4 (shelf)
    // . @ . @ . @ . @ .  row 5 (shelf)
    // . . . . . . . . .  row 6 (aisle)
    Grid g{7, 9, std::vector<int>(63, 0)};
    for (int r : {1, 2, 4, 5}) {
        for (int c : {1, 3, 5, 7}) {
            g.map[r*9+c] = 1;
        }
    }

    // Stuck agents at corridor col=2, rows 1-2 (between shelves)
    std::vector<float> penalty(63, 0.0f);
    penalty[1*9+2] = 20.0f;  // stuck agent at (1,2)
    penalty[2*9+2] = 20.0f;  // stuck agent at (2,2)

    // Agent at (0,0) wants to reach (6,4)
    int start = 0*9+0;
    int goal = 6*9+4;

    auto path_bfs = g.bfs_path(start, goal);
    auto path_avoid = g.astar_avoid(start, goal, penalty);

    // Count how many path cells are in congested corridor
    int bfs_congested = 0, avoid_congested = 0;
    for (int p : path_bfs) if (penalty[p] > 0) bfs_congested++;
    for (int p : path_avoid) if (penalty[p] > 0) avoid_congested++;

    std::cout << "  BFS: len=" << path_bfs.size()-1
              << " congested_cells=" << bfs_congested << std::endl;
    std::cout << "  A*-avoid: len=" << path_avoid.size()-1
              << " congested_cells=" << avoid_congested << std::endl;

    // Check: how many corridor alternatives exist?
    // Corridors at col 0, 2, 4, 6, 8
    std::cout << "  BFS path: ";
    for (int p : path_bfs) std::cout << "(" << p/9 << "," << p%9 << ") ";
    std::cout << std::endl;
    std::cout << "  A*-avoid: ";
    for (int p : path_avoid) std::cout << "(" << p/9 << "," << p%9 << ") ";
    std::cout << std::endl;

    CHECK(avoid_congested <= bfs_congested,
          "A*-avoid should use fewer congested cells");

    if (avoid_congested < bfs_congested) {
        std::cout << "  >>> A* successfully routes AROUND stuck corridor!" << std::endl;
        std::cout << "  >>> This is the mechanism to implement in custom_astar." << std::endl;
    }

    std::cout << "  test_warehouse_bypass: PASSED" << std::endl;
}

// ============================================================
// Test 3: Quantify bypass effectiveness on multiple start/goal pairs
// ============================================================

void test_bypass_effectiveness() {
    std::cout << std::endl << "--- Test: Bypass effectiveness (multi-pair) ---" << std::endl;

    Grid g{7, 9, std::vector<int>(63, 0)};
    for (int r : {1, 2, 4, 5}) {
        for (int c : {1, 3, 5, 7}) g.map[r*9+c] = 1;
    }

    // Mark 3 corridors as congested (simulating stuck agents)
    std::vector<float> penalty(63, 0.0f);
    for (int r : {1, 2}) {
        penalty[r*9+2] = 15.0f;   // corridor at col 2
        penalty[r*9+4] = 15.0f;   // corridor at col 4
    }

    std::vector<int> passable;
    for (int i = 0; i < 63; i++) if (g.map[i] == 0) passable.push_back(i);

    std::mt19937 rng(42);
    int n_pairs = 50;
    int bfs_total_congested = 0, avoid_total_congested = 0;
    int bfs_total_len = 0, avoid_total_len = 0;
    int pairs_improved = 0;

    for (int i = 0; i < n_pairs; i++) {
        int s = passable[rng() % passable.size()];
        int g2 = passable[rng() % passable.size()];
        if (s == g2) continue;

        auto pb = g.bfs_path(s, g2);
        auto pa = g.astar_avoid(s, g2, penalty);
        if (pb.empty() || pa.empty()) continue;

        int bc = 0, ac = 0;
        for (int p : pb) if (penalty[p] > 0) bc++;
        for (int p : pa) if (penalty[p] > 0) ac++;

        bfs_total_congested += bc;
        avoid_total_congested += ac;
        bfs_total_len += static_cast<int>(pb.size()) - 1;
        avoid_total_len += static_cast<int>(pa.size()) - 1;
        if (ac < bc) pairs_improved++;
    }

    float congestion_reduction = (bfs_total_congested > 0)
        ? 100.0f * (1.0f - static_cast<float>(avoid_total_congested) /
                    static_cast<float>(bfs_total_congested))
        : 0;
    float len_increase = (bfs_total_len > 0)
        ? 100.0f * (static_cast<float>(avoid_total_len - bfs_total_len) /
                    static_cast<float>(bfs_total_len))
        : 0;

    std::cout << "  50 random pairs:" << std::endl;
    std::cout << "    BFS congested_cells=" << bfs_total_congested
              << " A*-avoid=" << avoid_total_congested << std::endl;
    std::cout << "    Congestion reduction: " << std::setprecision(0)
              << congestion_reduction << "%" << std::endl;
    std::cout << "    Path length increase: " << std::setprecision(1)
              << len_increase << "%" << std::endl;
    std::cout << "    Pairs that improved: " << pairs_improved << "/50" << std::endl;

    CHECK(congestion_reduction > 0, "some congestion reduction expected");

    std::cout << "  test_bypass_effectiveness: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Bypass Routing Test ===" << std::endl;

    test_two_routes();
    test_warehouse_bypass();
    test_bypass_effectiveness();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total << " tests PASSED." << std::endl;
    return 0;
}
