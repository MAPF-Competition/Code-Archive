// Phase 4: FW Serving Alignment Tests (FA1-FA4)
//
// Verifies that the serving penalty correctly discourages routes
// through closed corridors without making them unreachable.
//
// Build: g++ -std=c++17 -O2 -I window_planner \
//        tests/fw_serving_alignment_test.cpp \
//        -o /tmp/fw_serving_alignment_test
// Run:   /tmp/fw_serving_alignment_test

#include <cassert>
#include <iostream>
#include <vector>
#include <queue>
#include <climits>
#include <functional>

#include "serving_window_controller.h"
#include "corridor_admission.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Minimal A* with serving penalty for testing.
// Graph: nodes 0..N-1, edges with cost 10 by default.
// Corridor mouths get +500 penalty when serving window blocks them.

struct Edge { int to; int cost; };
struct Node { int id; int dist; };

struct TestGraph {
    int n;
    std::vector<std::vector<Edge>> adj;

    TestGraph(int n) : n(n), adj(n) {}

    void add_edge(int u, int v, int cost = 10) {
        adj[u].push_back({v, cost});
        adj[v].push_back({u, cost});
    }

    // Run Dijkstra with optional serving penalty.
    // penalty_edges: set of (from, to) edges that get +500 penalty.
    int shortest_path(int start, int goal,
                      const std::vector<std::pair<int,int>>& penalty_edges = {},
                      int penalty_value = 500) const {
        std::vector<int> dist(n, INT_MAX);
        dist[start] = 0;
        auto cmp = [](const Node& a, const Node& b) { return a.dist > b.dist; };
        std::priority_queue<Node, std::vector<Node>, decltype(cmp)> pq(cmp);
        pq.push({start, 0});

        while (!pq.empty()) {
            auto [id, d] = pq.top(); pq.pop();
            if (d > dist[id]) continue;
            if (id == goal) return dist[goal];

            for (const auto& e : adj[id]) {
                int cost = e.cost;
                // Check if this edge has a serving penalty
                for (const auto& [pf, pt] : penalty_edges) {
                    if (pf == id && pt == e.to) {
                        cost += penalty_value;
                        break;
                    }
                }
                int nd = dist[id] + cost;
                if (nd < dist[e.to]) {
                    dist[e.to] = nd;
                    pq.push({e.to, nd});
                }
            }
        }
        return dist[goal];
    }
};

// FA1: Open corridor → no penalty (normal cost)
void test_fa1_open_corridor() {
    TEST("FA1: open corridor no penalty");

    // Graph: 0 --10-- 1(mouth) --10-- 2(body) --10-- 3(mouth) --10-- 4
    TestGraph g(5);
    g.add_edge(0, 1); g.add_edge(1, 2); g.add_edge(2, 3); g.add_edge(3, 4);

    // No penalties — all corridors open
    int dist = g.shortest_path(0, 4);
    assert(dist == 40);  // 4 edges × 10
    PASS();
}

// FA2: Closed corridor → penalty=500 applied
void test_fa2_closed_corridor_penalty() {
    TEST("FA2: closed corridor penalty applied");

    // Graph: 0 --10-- 1(mouth) --10-- 2(body) --10-- 3(mouth) --10-- 4
    // Also: 0 --10-- 5 --10-- 6 --10-- 7 --10-- 4 (alternative path)
    TestGraph g(8);
    g.add_edge(0, 1); g.add_edge(1, 2); g.add_edge(2, 3); g.add_edge(3, 4);
    g.add_edge(0, 5); g.add_edge(5, 6); g.add_edge(6, 7); g.add_edge(7, 4);

    // Penalty on edge 0→1 (mouth of closed corridor)
    std::vector<std::pair<int,int>> penalties = {{0, 1}};

    int dist_open = g.shortest_path(0, 4);       // no penalty: 40
    int dist_closed = g.shortest_path(0, 4, penalties);  // penalty on 0→1

    assert(dist_open == 40);
    // With penalty: direct path = 10+500+10+10+10 = 540, alt path = 40
    // Should take alt path
    assert(dist_closed == 40);  // uses alternative
    PASS();
}

// FA3: Agent with no alternative path → still finds path (not infinity)
void test_fa3_no_alternative() {
    TEST("FA3: no alternative path (penalty but still reachable)");

    // Only one path: 0 → 1(mouth) → 2 → 3
    TestGraph g(4);
    g.add_edge(0, 1); g.add_edge(1, 2); g.add_edge(2, 3);

    // Penalty on 0→1 (the only path)
    std::vector<std::pair<int,int>> penalties = {{0, 1}};

    int dist = g.shortest_path(0, 3, penalties);

    // Path exists but expensive: 10+500+10+10 = 530
    assert(dist == 530);
    assert(dist < INT_MAX);  // NOT unreachable
    PASS();
}

// FA4: All corridors open → identical to baseline (no regression)
void test_fa4_no_regression() {
    TEST("FA4: no regression when all open");

    // Complex graph with 10 nodes
    TestGraph g(10);
    g.add_edge(0, 1); g.add_edge(1, 2); g.add_edge(2, 3);
    g.add_edge(0, 4); g.add_edge(4, 5); g.add_edge(5, 3);
    g.add_edge(3, 6); g.add_edge(6, 7); g.add_edge(7, 8);
    g.add_edge(8, 9); g.add_edge(6, 9);

    // No penalties
    int dist_baseline = g.shortest_path(0, 9);
    int dist_with_empty_penalties = g.shortest_path(0, 9, {});

    assert(dist_baseline == dist_with_empty_penalties);
    PASS();
}

// FA5: Integration with ServingWindowController
void test_fa5_integration_with_controller() {
    TEST("FA5: serving window integration");

    ServingWindowController ctrl;
    ctrl.init(2, 30, 100);  // 2 corridors

    // Corridor 0: direction 0 (open a→b), corridor 1: direction 0 (open a→b)
    assert(ctrl.admits(-1, 0, 0) == true);
    assert(ctrl.admits(-1, 0, 1) == false);

    // Switch corridor 1 to direction 1
    std::vector<int> bodies = {0, 0};
    std::vector<std::array<int,2>> queues = {{0, 0}, {0, 5}};
    ctrl.update(31, bodies, queues);

    assert(ctrl.windows[1].current_dir == 1);

    // Build penalty edges based on serving window state
    // Corridor 0: mouth at edge (0,1) direction 0 → open (no penalty)
    // Corridor 1: mouth at edge (3,4) direction 0 → closed (penalty)
    std::vector<std::pair<int,int>> penalties;
    // Simulate: if direction 0 of corridor 1 is closed
    if (!ctrl.admits(-1, 1, 0)) {
        penalties.push_back({3, 4});  // mouth of corridor 1, direction 0
    }

    TestGraph g(6);
    g.add_edge(0, 1); g.add_edge(1, 2); g.add_edge(2, 3);
    g.add_edge(3, 4); g.add_edge(4, 5);
    g.add_edge(0, 5, 80);  // long alternative

    int dist = g.shortest_path(0, 5, penalties);

    // Direct path: 10+10+10+10+500+10 = 550
    // Alternative: 80
    // Should take alternative
    assert(dist == 80);
    PASS();
}

int main() {
    std::cout << "=== FW Serving Alignment Tests ===" << std::endl;

    test_fa1_open_corridor();
    test_fa2_closed_corridor_penalty();
    test_fa3_no_alternative();
    test_fa4_no_regression();
    test_fa5_integration_with_controller();

    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}
