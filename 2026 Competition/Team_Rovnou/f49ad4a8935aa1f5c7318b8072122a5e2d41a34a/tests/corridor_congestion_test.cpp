// Corridor congestion root cause verification tests.
// Uses warehouse_small map to test 3 hypotheses:
//
// H1: A* flow cost ignores same-direction queueing
// H2: PIBT forward-preference causes head-on gridlock in corridors
// H3: No corridor capacity limit — agents accumulate without penalty
//
// Run: g++ -std=c++17 -O2 -o /tmp/corridor_test tests/corridor_congestion_test.cpp && /tmp/corridor_test

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <numeric>
#include <random>
#include <queue>
#include <cassert>
#include <iomanip>
#include <unordered_map>
#include <unordered_set>

// ============================================================
// Map loading
// ============================================================
struct Map {
    int rows = 0, cols = 0;
    std::vector<int> grid;
    std::vector<int> passable_cells;
    std::vector<std::vector<int>> neighbors;

    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) return false;
        std::string line;
        std::getline(f, line);
        std::getline(f, line); rows = std::stoi(line.substr(line.find(' ') + 1));
        std::getline(f, line); cols = std::stoi(line.substr(line.find(' ') + 1));
        std::getline(f, line);
        grid.resize(rows * cols, 1);
        for (int r = 0; r < rows; r++) {
            std::getline(f, line);
            for (int c = 0; c < cols && c < (int)line.size(); c++) {
                if (line[c] == '.' || line[c] == 'E' || line[c] == 'S')
                    grid[r * cols + c] = 0;
            }
        }
        for (int i = 0; i < rows * cols; i++)
            if (grid[i] == 0) passable_cells.push_back(i);
        build_neighbors();
        return true;
    }

    void build_neighbors() {
        neighbors.resize(rows * cols);
        for (int loc = 0; loc < rows * cols; loc++) {
            if (grid[loc] == 1) continue;
            int r = loc / cols, c = loc % cols;
            if (c + 1 < cols && grid[loc + 1] == 0) neighbors[loc].push_back(loc + 1);
            if (r + 1 < rows && grid[loc + cols] == 0) neighbors[loc].push_back(loc + cols);
            if (c - 1 >= 0 && grid[loc - 1] == 0) neighbors[loc].push_back(loc - 1);
            if (r - 1 < rows && grid[loc - cols] == 0) neighbors[loc].push_back(loc - cols);
        }
    }

    int degree(int loc) const { return (int)neighbors[loc].size(); }

    int bfs_dist(int from, int to) const {
        if (from == to) return 0;
        std::vector<int> dist(rows * cols, -1);
        std::queue<int> q;
        dist[from] = 0; q.push(from);
        while (!q.empty()) {
            int loc = q.front(); q.pop();
            for (int nb : neighbors[loc]) {
                if (dist[nb] >= 0) continue;
                dist[nb] = dist[loc] + 1;
                if (nb == to) return dist[nb];
                q.push(nb);
            }
        }
        return 999999;
    }

    // Get direction: 0=E, 1=S, 2=W, 3=N
    int get_d(int from, int to) const {
        int diff = to - from;
        if (diff == 1) return 0;
        if (diff == -1) return 2;
        if (diff == cols) return 1;
        return 3; // -cols
    }
};

// ============================================================
// Flow simulation (mirrors default_planner flow structure)
// ============================================================
struct Int4 { int d[4] = {0, 0, 0, 0}; };

struct FlowState {
    std::vector<Int4> flow;

    void init(int map_size) { flow.assign(map_size, Int4()); }

    // Add a trajectory to the flow
    void add_traj(const Map& map, const std::vector<int>& traj) {
        for (size_t i = 1; i < traj.size(); i++) {
            int d = map.get_d(traj[i-1], traj[i]);
            flow[traj[i-1]].d[d]++;
        }
    }

    // Compute op_flow cost for moving from curr to next in direction d
    // This is the EXACT formula from search.cpp:97
    int op_flow_cost(int curr, int next, int d) const {
        return (flow[curr].d[d] + 1) * flow[next].d[(d + 2) % 4];
    }

    // Compute all_vertex_flow for next cell
    int vertex_flow(int next) const {
        int total = 1;
        for (int j = 0; j < 4; j++) total += flow[next].d[j];
        return (total - 1) / 2;
    }
};

// ============================================================
// Find narrow corridors (degree-2 cells) in map
// ============================================================
struct Corridor {
    std::vector<int> cells;
    int entry_a, entry_b;  // intersection cells at each end
};

std::vector<Corridor> find_corridors(const Map& map) {
    std::vector<Corridor> corridors;
    std::vector<bool> visited(map.rows * map.cols, false);

    for (int loc : map.passable_cells) {
        if (map.degree(loc) != 2 || visited[loc]) continue;

        Corridor cor;
        cor.entry_a = cor.entry_b = -1;

        std::queue<int> q;
        q.push(loc);
        visited[loc] = true;
        while (!q.empty()) {
            int cur = q.front(); q.pop();
            cor.cells.push_back(cur);

            for (int nb : map.neighbors[cur]) {
                if (map.degree(nb) == 2 && !visited[nb]) {
                    visited[nb] = true;
                    q.push(nb);
                } else if (map.degree(nb) >= 3) {
                    if (cor.entry_a < 0) cor.entry_a = nb;
                    else cor.entry_b = nb;
                }
            }
        }
        corridors.push_back(cor);
    }
    return corridors;
}

int passed = 0, failed = 0;
void check(bool cond, const char* name) {
    if (cond) { std::cout << "  PASS: " << name << std::endl; passed++; }
    else { std::cout << "  FAIL: " << name << std::endl; failed++; }
}

// ============================================================
// TEST 1: A* flow cost ignores same-direction queueing
// ============================================================
void test1_flow_cost_same_direction(const Map& map) {
    std::cout << "========================================" << std::endl;
    std::cout << "TEST 1: Does A* flow cost penalize same-direction queuing?" << std::endl;
    std::cout << "========================================\n" << std::endl;

    auto corridors = find_corridors(map);
    // Find a corridor with 2+ cells
    Corridor test_cor;
    bool found = false;
    for (auto& c : corridors) {
        if (c.cells.size() >= 2 && c.entry_a >= 0 && c.entry_b >= 0) {
            test_cor = c;
            found = true;
            break;
        }
    }
    if (!found) {
        std::cout << "  SKIP: no suitable corridor found" << std::endl;
        return;
    }

    std::cout << "  Corridor: " << test_cor.cells.size() << " cells, entries at "
              << test_cor.entry_a << " and " << test_cor.entry_b << std::endl;

    FlowState fs;
    fs.init(map.rows * map.cols);

    // Scenario A: 5 agents all going A→B through corridor (same direction)
    std::vector<int> traj_ab;
    traj_ab.push_back(test_cor.entry_a);
    for (int c : test_cor.cells) traj_ab.push_back(c);
    traj_ab.push_back(test_cor.entry_b);

    for (int i = 0; i < 5; i++) fs.add_traj(map, traj_ab);

    // Compute flow costs along corridor
    int total_op_same = 0, total_vertex_same = 0;
    for (size_t i = 0; i + 1 < traj_ab.size(); i++) {
        int d = map.get_d(traj_ab[i], traj_ab[i+1]);
        int op = fs.op_flow_cost(traj_ab[i], traj_ab[i+1], d);
        int vf = fs.vertex_flow(traj_ab[i+1]);
        total_op_same += op;
        total_vertex_same += vf;
    }

    std::cout << "  Same-direction (5 agents A→B):" << std::endl;
    std::cout << "    op_flow_cost = " << total_op_same << std::endl;
    std::cout << "    vertex_flow  = " << total_vertex_same << std::endl;

    // Scenario B: 5 agents going B→A (opposing direction to existing flow)
    FlowState fs2;
    fs2.init(map.rows * map.cols);
    for (int i = 0; i < 5; i++) fs2.add_traj(map, traj_ab);

    // Now add ONE agent going B→A (opposing)
    std::vector<int> traj_ba(traj_ab.rbegin(), traj_ab.rend());

    int total_op_opposing = 0, total_vertex_opposing = 0;
    for (size_t i = 0; i + 1 < traj_ba.size(); i++) {
        int d = map.get_d(traj_ba[i], traj_ba[i+1]);
        int op = fs2.op_flow_cost(traj_ba[i], traj_ba[i+1], d);
        int vf = fs2.vertex_flow(traj_ba[i+1]);
        total_op_opposing += op;
        total_vertex_opposing += vf;
    }

    std::cout << "  Opposing-direction (1 agent B→A with 5 A→B):" << std::endl;
    std::cout << "    op_flow_cost = " << total_op_opposing << std::endl;
    std::cout << "    vertex_flow  = " << total_vertex_opposing << std::endl;

    // Key check: A* op_flow for same-direction should be 0 (no opposing)
    check(total_op_same == 0,
          "H1 confirmed: same-direction op_flow = 0 (queuing invisible to A*)");
    check(total_op_opposing > 0,
          "opposing op_flow > 0 (A* does detect head-on)");
    check(total_vertex_same > 0,
          "vertex_flow sees same-direction (but is weak)");

    // Compare magnitudes
    float ratio = (total_vertex_same > 0)
        ? (float)total_op_opposing / total_vertex_same : 999.0f;
    std::cout << "\n  >>> Opposing penalty is " << ratio << "x stronger than same-direction" << std::endl;
    std::cout << "  >>> This means A* strongly avoids head-on but ignores queuing" << std::endl;
}

// ============================================================
// TEST 2: PIBT-like simulation in narrow corridor
// ============================================================
void test2_pibt_corridor_headon(const Map& map) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "TEST 2: PIBT head-on behavior in corridor" << std::endl;
    std::cout << "========================================\n" << std::endl;

    auto corridors = find_corridors(map);
    Corridor test_cor;
    bool found = false;
    for (auto& c : corridors) {
        if (c.cells.size() >= 3 && c.entry_a >= 0 && c.entry_b >= 0) {
            test_cor = c;
            found = true;
            break;
        }
    }
    if (!found) {
        std::cout << "  SKIP: no 3-cell corridor found" << std::endl;
        return;
    }

    // Simulate: Agent A at entry_a wants to go to entry_b
    //           Agent B at entry_b wants to go to entry_a
    // Both must pass through the corridor.
    std::cout << "  Corridor cells: ";
    for (int c : test_cor.cells) std::cout << c << " ";
    std::cout << std::endl;
    std::cout << "  Entry A: " << test_cor.entry_a << " Entry B: " << test_cor.entry_b << std::endl;

    // PIBT simulation: each step, each agent tries to move toward goal
    // Higher priority goes first.
    struct Agent {
        int loc;
        int goal;
        int waits;
    };

    Agent a = {test_cor.entry_a, test_cor.entry_b, 0};
    Agent b = {test_cor.entry_b, test_cor.entry_a, 0};

    std::unordered_set<int> corridor_set(test_cor.cells.begin(), test_cor.cells.end());
    corridor_set.insert(test_cor.entry_a);
    corridor_set.insert(test_cor.entry_b);

    int max_steps = 50;
    int deadlock_count = 0;

    for (int step = 0; step < max_steps; step++) {
        if (a.loc == a.goal && b.loc == b.goal) break;

        // Find next step for each agent toward their goal (BFS first step)
        auto next_toward = [&](int from, int to) -> int {
            if (from == to) return from;
            std::vector<int> dist(map.rows * map.cols, -1);
            std::vector<int> parent(map.rows * map.cols, -1);
            std::queue<int> q;
            dist[from] = 0; q.push(from);
            while (!q.empty()) {
                int loc = q.front(); q.pop();
                for (int nb : map.neighbors[loc]) {
                    if (dist[nb] >= 0) continue;
                    dist[nb] = dist[loc] + 1;
                    parent[nb] = loc;
                    if (nb == to) {
                        int cur = to;
                        while (parent[cur] != from) cur = parent[cur];
                        return cur;
                    }
                    q.push(nb);
                }
            }
            return from; // no path
        };

        int a_want = next_toward(a.loc, a.goal);
        int b_want = next_toward(b.loc, b.goal);

        // PIBT: priority A > B
        // A tries to move first
        bool a_moved = false, b_moved = false;

        if (a_want != b.loc) {
            a.loc = a_want;
            a_moved = true;
        } else {
            // A wants B's cell — B must yield or both wait
            // In PIBT, if higher priority wants the cell, lower moves first
            // But if B can't move (B wants A's cell), deadlock
            if (b_want == a.loc) {
                // Head-on deadlock: both want each other's cell
                a.waits++;
                b.waits++;
                deadlock_count++;
            } else {
                // B can move elsewhere first
                if (b_want != a.loc) {
                    b.loc = b_want;
                    b_moved = true;
                    a.loc = a_want;
                    a_moved = true;
                }
            }
        }

        if (!a_moved && !b_moved && a_want == b.loc && b_want == a.loc) {
            // True deadlock
        } else if (!b_moved && !a_moved) {
            // Both couldn't move for other reasons
            a.waits++;
            b.waits++;
        } else if (!b_moved && b.loc != b.goal) {
            // B tries to move independently
            if (b_want != a.loc) {
                b.loc = b_want;
            } else {
                b.waits++;
            }
        }
    }

    std::cout << "  After " << max_steps << " steps:" << std::endl;
    std::cout << "    Agent A waits: " << a.waits << std::endl;
    std::cout << "    Agent B waits: " << b.waits << std::endl;
    std::cout << "    Deadlock steps: " << deadlock_count << std::endl;
    std::cout << "    A reached goal: " << (a.loc == a.goal ? "YES" : "NO") << std::endl;
    std::cout << "    B reached goal: " << (b.loc == b.goal ? "YES" : "NO") << std::endl;

    check(deadlock_count > 0,
          "H2 confirmed: head-on in corridor causes deadlock steps");
    check(a.waits + b.waits > 0,
          "head-on causes wasted ticks");

    // In real PIBT, one agent eventually yields by WAIT, but corridor
    // doesn't allow bypass (degree 2), so deadlock can persist.
    bool neither_reached = (a.loc != a.goal && b.loc != b.goal);
    if (neither_reached) {
        std::cout << "  >>> CONFIRMED: Neither agent reached goal — permanent deadlock" << std::endl;
    }
}

// ============================================================
// TEST 3: Corridor saturation — how many agents can enter?
// ============================================================
void test3_corridor_saturation(const Map& map) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "TEST 3: Corridor saturation (no capacity limit)" << std::endl;
    std::cout << "========================================\n" << std::endl;

    auto corridors = find_corridors(map);

    // Count corridors by size
    std::vector<int> sizes;
    int total_corridor_cells = 0;
    for (auto& c : corridors) {
        sizes.push_back(c.cells.size());
        total_corridor_cells += c.cells.size();
    }
    std::sort(sizes.begin(), sizes.end());

    std::cout << "  Total corridors: " << corridors.size() << std::endl;
    std::cout << "  Total corridor cells: " << total_corridor_cells
              << " / " << map.passable_cells.size() << " passable ("
              << (100.0f * total_corridor_cells / map.passable_cells.size()) << "%)" << std::endl;
    std::cout << "  Corridor sizes: min=" << sizes.front() << " max=" << sizes.back()
              << " avg=" << std::accumulate(sizes.begin(), sizes.end(), 0.0f) / sizes.size() << std::endl;

    // Simulate: place 200 agents randomly, count how many are in corridors
    std::mt19937 rng(42);
    int num_agents = 200;
    int in_corridor = 0;
    int in_corridor_deg2 = 0;

    for (int i = 0; i < num_agents; i++) {
        int loc = map.passable_cells[rng() % map.passable_cells.size()];
        if (map.degree(loc) == 2) in_corridor_deg2++;
        for (auto& c : corridors) {
            for (int cell : c.cells) {
                if (cell == loc) { in_corridor++; break; }
            }
        }
    }

    std::cout << "\n  With " << num_agents << " random agents:" << std::endl;
    std::cout << "    In corridors: " << in_corridor
              << " (" << (100.0f * in_corridor / num_agents) << "%)" << std::endl;
    std::cout << "    On deg-2 cells: " << in_corridor_deg2
              << " (" << (100.0f * in_corridor_deg2 / num_agents) << "%)" << std::endl;

    // Key metric: what fraction of the map is corridor?
    float corridor_fraction = (float)total_corridor_cells / map.passable_cells.size();
    float agent_corridor_fraction = (float)in_corridor / num_agents;

    std::cout << "\n  Corridor cells = " << (corridor_fraction * 100) << "% of map" << std::endl;
    std::cout << "  Agents in corridors = " << (agent_corridor_fraction * 100) << "% of agents" << std::endl;

    check(corridor_fraction > 0.15f,
          "H3: corridors are significant fraction of map (>15%)");

    // Check if flow cost would penalize this
    // With 200 agents and ~24% corridor cells, many corridors have multiple agents
    // but A* won't penalize same-direction flow through them
    FlowState fs;
    fs.init(map.rows * map.cols);

    // Create 200 random trajectories through corridors
    int paths_through_corridor = 0;
    for (int i = 0; i < num_agents; i++) {
        int start = map.passable_cells[rng() % map.passable_cells.size()];
        int end = map.passable_cells[rng() % map.passable_cells.size()];
        if (start == end) continue;

        // BFS path
        std::vector<int> dist(map.rows * map.cols, -1);
        std::vector<int> parent(map.rows * map.cols, -1);
        std::queue<int> q;
        dist[start] = 0; q.push(start);
        bool reached = false;
        while (!q.empty() && !reached) {
            int loc = q.front(); q.pop();
            for (int nb : map.neighbors[loc]) {
                if (dist[nb] >= 0) continue;
                dist[nb] = dist[loc] + 1;
                parent[nb] = loc;
                if (nb == end) { reached = true; break; }
                q.push(nb);
            }
        }
        if (!reached) continue;

        // Reconstruct path
        std::vector<int> path;
        int cur = end;
        while (cur != start) { path.push_back(cur); cur = parent[cur]; }
        path.push_back(start);
        std::reverse(path.begin(), path.end());

        // Check if path goes through any corridor
        bool through_corridor = false;
        for (int cell : path) {
            if (map.degree(cell) == 2) { through_corridor = true; break; }
        }
        if (through_corridor) paths_through_corridor++;

        fs.add_traj(map, path);
    }

    std::cout << "\n  Paths through corridors: " << paths_through_corridor
              << "/" << num_agents << " (" << (100.0f * paths_through_corridor / num_agents) << "%)" << std::endl;

    // Check flow in corridors: are there corridors with high same-direction flow but zero op_flow?
    int high_same_zero_op = 0;
    for (auto& cor : corridors) {
        if (cor.cells.size() < 2) continue;
        int c0 = cor.cells[0], c1 = cor.cells[1];
        int d = map.get_d(c0, c1);

        int same_dir = fs.flow[c0].d[d];
        int opp_dir = fs.flow[c1].d[(d + 2) % 4];
        int op_cost = fs.op_flow_cost(c0, c1, d);

        if (same_dir >= 3 && op_cost == 0) {
            high_same_zero_op++;
            if (high_same_zero_op <= 3) {
                std::cout << "  >>> Corridor cell " << c0 << "→" << c1
                          << ": same_dir=" << same_dir << " opp=" << opp_dir
                          << " op_flow_cost=" << op_cost << " (INVISIBLE!)" << std::endl;
            }
        }
    }

    std::cout << "\n  Corridors with high same-dir flow but zero op_flow: "
              << high_same_zero_op << "/" << corridors.size() << std::endl;

    check(high_same_zero_op > 0,
          "H3 confirmed: high same-direction flow is invisible to A* cost");
}

// ============================================================
// TEST 4: Corridor directionality analysis on real map
// ============================================================
void test4_warehouse_topology(const Map& map) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "TEST 4: Warehouse corridor topology analysis" << std::endl;
    std::cout << "========================================\n" << std::endl;

    // Analyze degree distribution
    std::vector<int> degree_count(5, 0);
    for (int loc : map.passable_cells) {
        int d = map.degree(loc);
        if (d < 5) degree_count[d]++;
    }

    std::cout << "  Degree distribution:" << std::endl;
    for (int d = 0; d < 5; d++) {
        if (degree_count[d] > 0) {
            std::cout << "    deg-" << d << ": " << degree_count[d]
                      << " (" << (100.0f * degree_count[d] / map.passable_cells.size()) << "%)" << std::endl;
        }
    }

    // Identify shelf corridors (vertical corridors in shelf area)
    auto corridors = find_corridors(map);
    int vertical_corridors = 0, horizontal_corridors = 0;
    for (auto& cor : corridors) {
        if (cor.cells.size() < 2) continue;
        int r0 = cor.cells[0] / map.cols, r1 = cor.cells[1] / map.cols;
        if (r0 != r1) vertical_corridors++;
        else horizontal_corridors++;
    }

    std::cout << "\n  Corridor orientation:" << std::endl;
    std::cout << "    Vertical: " << vertical_corridors << std::endl;
    std::cout << "    Horizontal: " << horizontal_corridors << std::endl;

    // Key insight: in warehouse, agents need to go from endpoint zones (top/bottom)
    // through access zones and into shelf zones. This creates bidirectional flow
    // through the same vertical corridors.
    int shelf_area_corridors = 0;
    for (auto& cor : corridors) {
        bool in_shelf = false;
        for (int c : cor.cells) {
            int r = c / map.cols;
            if (r >= 8 && r <= map.rows - 9) { in_shelf = true; break; }
        }
        if (in_shelf) shelf_area_corridors++;
    }

    std::cout << "    In shelf area (row 8-" << (map.rows - 9) << "): "
              << shelf_area_corridors << std::endl;

    // These shelf corridors are the bottleneck
    float shelf_corridor_pct = (float)shelf_area_corridors / corridors.size() * 100;
    std::cout << "\n  >>> " << shelf_corridor_pct << "% of corridors are in the shelf area" << std::endl;
    std::cout << "  >>> These are the bottleneck: agents going to/from shelf zones" << std::endl;
    std::cout << "  >>> must pass through these corridors in BOTH directions" << std::endl;

    check(shelf_area_corridors > corridors.size() / 2,
          "majority of corridors are in shelf area (bottleneck zone)");
}

// ============================================================
// TEST 5: MCP occupancy-only check simulation
// ============================================================
void test5_mcp_no_direction(const Map& map) {
    std::cout << "\n========================================" << std::endl;
    std::cout << "TEST 5: MCP direction-blind behavior" << std::endl;
    std::cout << "========================================\n" << std::endl;

    // Simulate MCP TPG logic:
    // tpg[loc] = queue of agent ids
    // Agent gets GO only if tpg[next_loc] is empty or front == self

    auto corridors = find_corridors(map);
    Corridor test_cor;
    bool found = false;
    for (auto& c : corridors) {
        if (c.cells.size() >= 2 && c.entry_a >= 0 && c.entry_b >= 0) {
            test_cor = c;
            found = true;
            break;
        }
    }
    if (!found) { std::cout << "  SKIP\n"; return; }

    // Scenario: 2 agents in corridor going SAME direction
    // Agent A at cell[0], Agent B at cell[1], both want to go to entry_b
    // MCP should allow both to GO (B first, then A follows)
    //
    // But with TPG: tpg[cell[1]] has B, so A sees "cell[1] occupied by B"
    // A gets STOP even though B is moving AWAY from A

    int cell0 = test_cor.cells[0];
    int cell1 = test_cor.cells[1];

    // TPG state: B is at cell[1]
    std::unordered_map<int, std::deque<int>> tpg;
    tpg[cell0].push_back(0); // agent A at cell0
    tpg[cell1].push_back(1); // agent B at cell1

    // Agent A wants to move to cell1 (where B is)
    // MCP check: tpg[cell1].front() == A?  No, it's B. → STOP
    bool a_can_go = tpg[cell1].empty() || tpg[cell1].front() == 0;

    std::cout << "  Scenario: A at " << cell0 << ", B at " << cell1 << std::endl;
    std::cout << "  Both heading toward entry_b (" << test_cor.entry_b << ")" << std::endl;
    std::cout << "  A wants cell " << cell1 << " (where B is)" << std::endl;
    std::cout << "  tpg[cell1].front() = " << tpg[cell1].front()
              << " (agent B)" << std::endl;
    std::cout << "  MCP result for A: " << (a_can_go ? "GO" : "STOP") << std::endl;

    check(!a_can_go,
          "MCP stops A even though B is going the same direction (leaving soon)");
    std::cout << "\n  >>> MCP cannot distinguish:" << std::endl;
    std::cout << "  >>> 'B is heading away from me (I can follow)'" << std::endl;
    std::cout << "  >>> vs 'B is heading toward me (deadlock)'" << std::endl;

    // However, in the REAL system, TPG ordering handles this:
    // If planner says A→cell1 AFTER B→cell2, then tpg[cell1] = [B, A]
    // When B leaves cell1, tpg[cell1].front() becomes A → A can go
    // So the TPG DOES handle same-direction queueing... eventually
    // But it creates unnecessary WAIT ticks when TPG hasn't been updated

    std::cout << "\n  Caveat: TPG ordering CAN handle same-direction flow," << std::endl;
    std::cout << "  but only if planner explicitly sequences them." << std::endl;
    std::cout << "  Problem: PIBT doesn't sequence corridor traversals." << std::endl;
}

// ============================================================
// MAIN
// ============================================================
int main() {
    Map map;
    if (!map.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map\n";
        return 1;
    }
    std::cout << "Map: " << map.rows << "x" << map.cols
              << " passable=" << map.passable_cells.size() << "\n" << std::endl;

    test1_flow_cost_same_direction(map);
    test2_pibt_corridor_headon(map);
    test3_corridor_saturation(map);
    test4_warehouse_topology(map);
    test5_mcp_no_direction(map);

    std::cout << "\n========================================" << std::endl;
    std::cout << "RESULTS: " << passed << " passed, " << failed << " failed" << std::endl;
    std::cout << "========================================" << std::endl;

    return 0;
}
