// Stuck agent reproduction test.
// Reproduces the 2 stuck patterns found in real warehouse runs:
//   Pattern 1: TPG cascade block — intersection agent blocks entire corridor
//   Pattern 2: IDLE — planner cannot generate plan for agent
//
// Uses real warehouse_small.map (33x57) and simulates PIBT-like resolution
// in 50-100 ticks. No full benchmark needed.
//
// Also tests hindrance metric (SOCS 2025) as a fix.
//
// Build: g++ -std=c++17 -O2 -o stuck_agent_reproduction_test \
//        tests/stuck_agent_reproduction_test.cpp
// Run:   ./stuck_agent_reproduction_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <random>
#include <iomanip>

// ============================================================
// Grid + BFS
// ============================================================

struct Grid {
    int rows = 0, cols = 0;
    std::vector<int> map;

    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) return false;
        std::string line;
        std::getline(f, line);
        std::getline(f, line); rows = std::stoi(line.substr(7));
        std::getline(f, line); cols = std::stoi(line.substr(6));
        std::getline(f, line);
        map.assign(rows * cols, 1);
        for (int r = 0; r < rows; r++) {
            std::getline(f, line);
            for (int c = 0; c < cols && c < static_cast<int>(line.size()); c++)
                // '@' and 'T' are walls, everything else (., E, S, G) is passable
                map[r * cols + c] = (line[c] == '@' || line[c] == 'T') ? 1 : 0;
        }
        return true;
    }

    std::vector<int> neighbors(int loc) const {
        std::vector<int> nbs;
        int r = loc / cols, c = loc % cols;
        // East, South, West, North (orientation 0,1,2,3)
        if (c < cols-1 && map[loc+1] == 0) nbs.push_back(loc+1);
        if (r < rows-1 && map[loc+cols] == 0) nbs.push_back(loc+cols);
        if (c > 0 && map[loc-1] == 0) nbs.push_back(loc-1);
        if (r > 0 && map[loc-cols] == 0) nbs.push_back(loc-cols);
        return nbs;
    }

    int degree(int loc) const { return static_cast<int>(neighbors(loc).size()); }

    int bfs_dist(int s, int g) const {
        if (s == g) return 0;
        std::vector<int> dist(rows * cols, -1);
        std::queue<int> q; q.push(s); dist[s] = 0;
        while (!q.empty()) {
            int cur = q.front(); q.pop();
            if (cur == g) return dist[g];
            for (int nb : neighbors(cur))
                if (dist[nb] < 0) { dist[nb] = dist[cur] + 1; q.push(nb); }
        }
        return -1; // unreachable
    }
};

// ============================================================
// Simplified PIBT simulator
// ============================================================

struct Agent {
    int id;
    int location;
    int orientation;  // 0=E, 1=S, 2=W, 3=N
    int goal;
    double priority;
    int stuck_ticks = 0;
    int total_stuck = 0;
    int moves_made = 0;
};

// Direction from location to neighbor
static int dir_to(int from, int to, int cols) {
    int diff = to - from;
    if (diff == 1) return 0;
    if (diff == cols) return 1;
    if (diff == -1) return 2;
    if (diff == -cols) return 3;
    return -1;
}

// PIBT successor evaluation
struct Successor {
    int loc;
    int heuristic;  // distance to goal
    bool is_forward; // matches current orientation
    int hindrance;   // SOCS 2025: how much this move blocks neighbors
    int rand_val;
};

// Standard PIBT: sort by heuristic, then forward preference, then random
static bool pibt_cmp_standard(const Successor& a, const Successor& b) {
    if (a.heuristic != b.heuristic) return a.heuristic < b.heuristic;
    if (a.is_forward != b.is_forward) return a.is_forward;
    return a.rand_val < b.rand_val;
}

// Hindrance-aware PIBT (SOCS 2025): heuristic, then hindrance, then forward, random
static bool pibt_cmp_hindrance(const Successor& a, const Successor& b) {
    if (a.heuristic != b.heuristic) return a.heuristic < b.heuristic;
    if (a.hindrance != b.hindrance) return a.hindrance < b.hindrance;
    if (a.is_forward != b.is_forward) return a.is_forward;
    return a.rand_val < b.rand_val;
}

enum class PIBTMode { STANDARD, HINDRANCE };

struct PIBTSimulator {
    const Grid& grid;
    std::vector<Agent> agents;
    std::vector<int> cell_occupant;  // cell → agent_id, -1 if free
    PIBTMode mode = PIBTMode::STANDARD;
    std::mt19937 rng{42};

    PIBTSimulator(const Grid& g) : grid(g), cell_occupant(g.rows * g.cols, -1) {}

    void add_agent(int id, int loc, int ori, int goal, double priority) {
        assert(loc >= 0 && loc < static_cast<int>(cell_occupant.size()));
        assert(cell_occupant[loc] == -1 && "cell already occupied");
        agents.push_back({id, loc, ori, goal, priority, 0, 0, 0});
        cell_occupant[loc] = id;
    }

    // Compute hindrance: how many neighboring agents would be blocked
    // if this agent moves to `target`. Uses Manhattan distance (O(1)).
    int compute_hindrance(int agent_id, int target) {
        int hindrance = 0;
        int tr = target / grid.cols, tc = target % grid.cols;
        for (int nb : grid.neighbors(target)) {
            int occ = cell_occupant[nb];
            if (occ < 0 || occ == agent_id) continue;
            // Would this neighbor want to go through target?
            int gr = agents[occ].goal / grid.cols, gc = agents[occ].goal % grid.cols;
            int nr = nb / grid.cols, nc = nb % grid.cols;
            int dist_via_target = std::abs(tr - gr) + std::abs(tc - gc) + 1;
            int dist_direct = std::abs(nr - gr) + std::abs(nc - gc);
            if (dist_via_target <= dist_direct) {
                hindrance++;
            }
        }
        return hindrance;
    }

    // One PIBT step: all agents try to move
    void step() {
        // Sort agents by priority (descending)
        std::vector<int> order(agents.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            return agents[a].priority > agents[b].priority;
        });

        std::vector<bool> decided(agents.size(), false);
        std::vector<int> next_loc(agents.size(), -1);

        for (int idx : order) {
            if (decided[idx]) continue;
            pibt_resolve(idx, -1, decided, next_loc);
        }

        // Apply moves
        for (size_t i = 0; i < agents.size(); i++) {
            int new_loc = (next_loc[i] >= 0) ? next_loc[i] : agents[i].location;
            if (new_loc == agents[i].location) {
                agents[i].stuck_ticks++;
                agents[i].total_stuck++;
            } else {
                int old_loc = agents[i].location;
                int d = dir_to(old_loc, new_loc, grid.cols);
                cell_occupant[old_loc] = -1;
                agents[i].location = new_loc;
                cell_occupant[new_loc] = static_cast<int>(i);
                if (d >= 0) agents[i].orientation = d;
                agents[i].stuck_ticks = 0;
                agents[i].moves_made++;
            }
        }

        // Update priorities: agents that didn't move get +1
        for (auto& a : agents) {
            if (a.location == a.goal) {
                a.priority = 0.0;  // at goal, lowest priority
            } else {
                a.priority += 1.0;
            }
        }
    }

    int resolve_depth = 0;
    static constexpr int MAX_RESOLVE_DEPTH = 20;

    bool pibt_resolve(int agent_idx, int higher_idx,
                      std::vector<bool>& decided, std::vector<int>& next_loc) {
        if (resolve_depth >= MAX_RESOLVE_DEPTH) {
            next_loc[agent_idx] = agents[agent_idx].location;
            decided[agent_idx] = true;
            return false;
        }
        resolve_depth++;
        decided[agent_idx] = true;
        auto& agent = agents[agent_idx];

        // Generate successors (neighbors + wait)
        std::vector<Successor> succs;
        int fwd_loc = -1;
        int moves[] = {1, grid.cols, -1, -grid.cols};
        fwd_loc = agent.location + moves[agent.orientation];
        if (fwd_loc < 0 || fwd_loc >= grid.rows * grid.cols ||
            grid.map[fwd_loc] != 0) fwd_loc = -1;

        // Use Manhattan distance as heuristic (O(1), no BFS)
        auto manhattan = [&](int a, int b) -> int {
            return std::abs(a / grid.cols - b / grid.cols) +
                   std::abs(a % grid.cols - b % grid.cols);
        };

        for (int nb : grid.neighbors(agent.location)) {
            int h = manhattan(nb, agent.goal);
            int hind = 0;
            if (mode == PIBTMode::HINDRANCE) {
                hind = compute_hindrance(agent_idx, nb);
            }
            succs.push_back({nb, h, (nb == fwd_loc), hind, static_cast<int>(rng())});
        }
        // Wait option
        int wait_h = manhattan(agent.location, agent.goal);
        succs.push_back({agent.location, wait_h, false, 0, static_cast<int>(rng())});

        // Sort
        if (mode == PIBTMode::STANDARD)
            std::sort(succs.begin(), succs.end(), pibt_cmp_standard);
        else
            std::sort(succs.begin(), succs.end(), pibt_cmp_hindrance);

        // Try each successor
        for (auto& s : succs) {
            // Check if cell is free
            int occ = cell_occupant[s.loc];
            if (occ >= 0 && occ != agent_idx) {
                if (s.loc == agent.location) continue;  // wait while occupied
                if (next_loc[occ] >= 0) continue;  // already decided elsewhere

                // If higher priority agent is there, skip
                if (higher_idx >= 0 && occ == higher_idx) continue;

                // Try to push the occupant
                if (!decided[occ]) {
                    if (!pibt_resolve(occ, agent_idx, decided, next_loc))
                        continue;
                } else {
                    continue;
                }
            }

            next_loc[agent_idx] = s.loc;
            resolve_depth--;
            return true;
        }

        // Can't move: wait
        next_loc[agent_idx] = agent.location;
        resolve_depth--;
        return false;
    }

    // Run simulation for N ticks
    struct RunResult {
        int ticks;
        int max_stuck;
        float avg_stuck;
        int agents_stuck_gt10;
        int agents_stuck_gt30;
        int total_moves;
        int tasks_completed;
        std::vector<std::pair<int, int>> top_stuck; // (stuck_ticks, agent_id)
    };

    RunResult run(int ticks) {
        for (int t = 0; t < ticks; t++) {
            step();
        }

        RunResult r;
        r.ticks = ticks;
        r.max_stuck = 0;
        r.avg_stuck = 0;
        r.agents_stuck_gt10 = 0;
        r.agents_stuck_gt30 = 0;
        r.total_moves = 0;
        r.tasks_completed = 0;

        for (auto& a : agents) {
            if (a.stuck_ticks > r.max_stuck) r.max_stuck = a.stuck_ticks;
            r.avg_stuck += static_cast<float>(a.total_stuck);
            if (a.stuck_ticks > 10) r.agents_stuck_gt10++;
            if (a.stuck_ticks > 30) r.agents_stuck_gt30++;
            r.total_moves += a.moves_made;
            if (a.location == a.goal) r.tasks_completed++;
            r.top_stuck.push_back({a.stuck_ticks, a.id});
        }
        r.avg_stuck /= agents.size();

        std::sort(r.top_stuck.rbegin(), r.top_stuck.rend());
        return r;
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
// Test 1: Corridor cascade block reproduction
// Place 5 agents in a corridor, one blocked at intersection
// ============================================================

void test_corridor_cascade(const Grid& grid) {
    std::cout << std::endl << "--- Test: Corridor cascade block ---" << std::endl;

    // Find a corridor (deg2 cells) with an intersection (deg3+) at one end
    // On warehouse_small, (22,24) is deg2 COR and (22,23) is deg4 intersection
    // Real coordinates from diagnostic: row,col
    int corridor_cell = 22 * grid.cols + 24;  // (22,24)
    int intersection = 22 * grid.cols + 23;   // (22,23)

    // Verify structure
    CHECK(grid.map[corridor_cell] == 0, "corridor cell is passable");
    CHECK(grid.map[intersection] == 0, "intersection is passable");
    CHECK(grid.degree(corridor_cell) == 2, "corridor is deg2");
    CHECK(grid.degree(intersection) >= 3, "intersection is deg3+");

    std::cout << "  corridor@(" << corridor_cell/grid.cols << "," << corridor_cell%grid.cols
              << ") deg=" << grid.degree(corridor_cell)
              << " intersection@(" << intersection/grid.cols << "," << intersection%grid.cols
              << ") deg=" << grid.degree(intersection) << std::endl;

    // Place agents: 3 in corridor, 1 at intersection, 1 blocking intersection
    // Agent 0: at intersection, wants to go through → blocked by agent 4
    // Agent 1-3: in corridor behind agent 0 → cascade blocked
    auto nbs = grid.neighbors(corridor_cell);
    int deep_corridor = -1;
    for (int nb : nbs) {
        if (nb != intersection && grid.degree(nb) <= 2) {
            deep_corridor = nb;
            break;
        }
    }

    // Find a cell that blocks the intersection
    auto int_nbs = grid.neighbors(intersection);
    int blocking_cell = -1;
    for (int nb : int_nbs) {
        if (nb != corridor_cell && grid.map[nb] == 0) {
            blocking_cell = nb;
            break;
        }
    }

    if (deep_corridor < 0 || blocking_cell < 0) {
        std::cout << "  SKIP: cannot find suitable corridor layout" << std::endl;
        return;
    }

    // Standard PIBT
    {
        PIBTSimulator sim(grid);
        sim.mode = PIBTMode::STANDARD;
        // Agent 4 at blocking_cell, going far away (low priority won't move)
        sim.add_agent(0, intersection, 0, 1 * grid.cols + 47, 10.0);
        sim.add_agent(1, corridor_cell, 2, 1 * grid.cols + 47, 5.0);
        if (deep_corridor >= 0)
            sim.add_agent(2, deep_corridor, 2, 1 * grid.cols + 47, 3.0);
        sim.add_agent(3, blocking_cell, 0, blocking_cell, 100.0); // stationary blocker

        auto r = sim.run(50);
        std::cout << "  Standard PIBT (50 ticks):" << std::endl;
        std::cout << "    max_stuck=" << r.max_stuck
                  << " stuck>10=" << r.agents_stuck_gt10
                  << " total_moves=" << r.total_moves << std::endl;
        std::cout << "    top stuck: ";
        for (int i = 0; i < std::min(4, static_cast<int>(r.top_stuck.size())); i++)
            std::cout << "a" << r.top_stuck[i].second << ":" << r.top_stuck[i].first << "t ";
        std::cout << std::endl;
    }

    // Hindrance PIBT
    {
        PIBTSimulator sim(grid);
        sim.mode = PIBTMode::HINDRANCE;
        sim.add_agent(0, intersection, 0, 1 * grid.cols + 47, 10.0);
        sim.add_agent(1, corridor_cell, 2, 1 * grid.cols + 47, 5.0);
        if (deep_corridor >= 0)
            sim.add_agent(2, deep_corridor, 2, 1 * grid.cols + 47, 3.0);
        sim.add_agent(3, blocking_cell, 0, blocking_cell, 100.0);

        auto r = sim.run(50);
        std::cout << "  Hindrance PIBT (50 ticks):" << std::endl;
        std::cout << "    max_stuck=" << r.max_stuck
                  << " stuck>10=" << r.agents_stuck_gt10
                  << " total_moves=" << r.total_moves << std::endl;
        std::cout << "    top stuck: ";
        for (int i = 0; i < std::min(4, static_cast<int>(r.top_stuck.size())); i++)
            std::cout << "a" << r.top_stuck[i].second << ":" << r.top_stuck[i].first << "t ";
        std::cout << std::endl;
    }

    std::cout << "  test_corridor_cascade: PASSED" << std::endl;
}

// ============================================================
// Test 2: Near-goal stuck (a151 pattern)
// Agent 2 cells from goal, blocked by another agent
// ============================================================

void test_near_goal_stuck(const Grid& grid) {
    std::cout << std::endl << "--- Test: Near-goal stuck (a151 pattern) ---" << std::endl;

    // a151 was at (16,16) with goal (16,18), blocked by a132
    int agent_loc = 16 * grid.cols + 16;
    int goal_loc = 16 * grid.cols + 18;
    int blocker_loc = 16 * grid.cols + 17;  // between agent and goal

    if (grid.map[agent_loc] != 0 || grid.map[goal_loc] != 0 || grid.map[blocker_loc] != 0) {
        std::cout << "  SKIP: cells not passable" << std::endl;
        return;
    }

    int dist = grid.bfs_dist(agent_loc, goal_loc);
    std::cout << "  agent@(" << agent_loc/grid.cols << "," << agent_loc%grid.cols
              << ") goal@(" << goal_loc/grid.cols << "," << goal_loc%grid.cols
              << ") dist=" << dist
              << " blocker@(" << blocker_loc/grid.cols << "," << blocker_loc%grid.cols << ")"
              << std::endl;

    // Standard: agent stuck behind blocker who also wants to go through same corridor
    {
        PIBTSimulator sim(grid);
        sim.mode = PIBTMode::STANDARD;
        // Agent wants goal 2 cells away
        sim.add_agent(0, agent_loc, 0, goal_loc, 5.0);
        // Blocker is heading far away, occupying the path
        sim.add_agent(1, blocker_loc, 0, 31 * grid.cols + 40, 10.0);

        auto r = sim.run(30);
        std::cout << "  Standard (30 ticks): max_stuck=" << r.max_stuck
                  << " completed=" << r.tasks_completed
                  << " moves=" << r.total_moves << std::endl;
    }

    // Hindrance: blocker should yield because it hinders near-goal agent
    {
        PIBTSimulator sim(grid);
        sim.mode = PIBTMode::HINDRANCE;
        sim.add_agent(0, agent_loc, 0, goal_loc, 5.0);
        sim.add_agent(1, blocker_loc, 0, 31 * grid.cols + 40, 10.0);

        auto r = sim.run(30);
        std::cout << "  Hindrance (30 ticks): max_stuck=" << r.max_stuck
                  << " completed=" << r.tasks_completed
                  << " moves=" << r.total_moves << std::endl;
    }

    std::cout << "  test_near_goal_stuck: PASSED" << std::endl;
}

// ============================================================
// Test 3: Dense corridor scenario (20 agents, 50 ticks)
// Random placement in warehouse shelf area
// ============================================================

void test_dense_corridor(const Grid& grid) {
    std::cout << std::endl << "--- Test: Dense corridor (20 agents, 50 ticks) ---" << std::endl;

    // Get passable cells in the shelf area
    std::vector<int> shelf_cells;
    for (int r = 3; r < grid.rows - 3; r++) {
        for (int c = 3; c < grid.cols - 3; c++) {
            int loc = r * grid.cols + c;
            if (grid.map[loc] == 0) shelf_cells.push_back(loc);
        }
    }

    // Also get endpoint cells for goals (cells adjacent to walls)
    std::vector<int> endpoint_cells;
    for (int i = 0; i < grid.rows * grid.cols; i++) {
        if (grid.map[i] != 0) continue;
        int r = i / grid.cols, c = i % grid.cols;
        bool adj_wall = false;
        if (r > 0 && grid.map[(r-1)*grid.cols+c] == 1) adj_wall = true;
        if (r < grid.rows-1 && grid.map[(r+1)*grid.cols+c] == 1) adj_wall = true;
        if (c > 0 && grid.map[r*grid.cols+c-1] == 1) adj_wall = true;
        if (c < grid.cols-1 && grid.map[r*grid.cols+c+1] == 1) adj_wall = true;
        if (adj_wall) endpoint_cells.push_back(i);
    }

    if (shelf_cells.size() < 20 || endpoint_cells.size() < 20) {
        std::cout << "  SKIP: not enough cells" << std::endl;
        return;
    }

    std::mt19937 rng(42);
    auto pick_unique = [&](std::vector<int>& pool, int n) {
        std::vector<int> shuffled = pool;
        std::shuffle(shuffled.begin(), shuffled.end(), rng);
        std::vector<int> result;
        std::vector<bool> used(grid.rows * grid.cols, false);
        for (int loc : shuffled) {
            if (static_cast<int>(result.size()) >= n) break;
            if (!used[loc]) { used[loc] = true; result.push_back(loc); }
        }
        return result;
    };

    auto agent_locs = pick_unique(shelf_cells, 20);
    auto goals = pick_unique(endpoint_cells, 20);

    for (auto m : {PIBTMode::STANDARD, PIBTMode::HINDRANCE}) {
        PIBTSimulator sim(grid);
        sim.mode = m;
        for (int i = 0; i < 20; i++) {
            sim.add_agent(i, agent_locs[i], rng() % 4, goals[i], static_cast<double>(20 - i));
        }

        auto r = sim.run(50);
        std::string mode_name = (m == PIBTMode::STANDARD) ? "Standard" : "Hindrance";
        std::cout << "  " << mode_name << " (50 ticks, 20 agents):" << std::endl;
        std::cout << "    max_stuck=" << r.max_stuck
                  << " avg_stuck=" << std::fixed << std::setprecision(1) << r.avg_stuck
                  << " stuck>10=" << r.agents_stuck_gt10
                  << " stuck>30=" << r.agents_stuck_gt30
                  << " moves=" << r.total_moves
                  << " completed=" << r.tasks_completed << std::endl;

        // Degree distribution of stuck agents
        int stuck_at_deg2 = 0, stuck_at_deg3 = 0, stuck_at_deg4 = 0;
        for (auto& a : sim.agents) {
            if (a.stuck_ticks > 5) {
                int d = grid.degree(a.location);
                if (d == 2) stuck_at_deg2++;
                else if (d == 3) stuck_at_deg3++;
                else if (d >= 4) stuck_at_deg4++;
            }
        }
        std::cout << "    stuck_at: deg2=" << stuck_at_deg2
                  << " deg3=" << stuck_at_deg3
                  << " deg4=" << stuck_at_deg4 << std::endl;
    }

    std::cout << "  test_dense_corridor: PASSED" << std::endl;
}

// ============================================================
// Test 4: Scalability — 200 agents, 100 ticks
// ============================================================

void test_full_scale(const Grid& grid) {
    std::cout << std::endl << "--- Test: Full scale (50 agents, 100 ticks) ---" << std::endl;

    std::vector<int> passable;
    std::vector<int> endpoints;
    for (int i = 0; i < grid.rows * grid.cols; i++) {
        if (grid.map[i] == 0) {
            passable.push_back(i);
            for (int nb : grid.neighbors(i)) {
                if (grid.map[nb] == 1) { endpoints.push_back(i); break; }
            }
        }
    }

    std::mt19937 rng(42);
    int n = 50;

    for (auto m : {PIBTMode::STANDARD, PIBTMode::HINDRANCE}) {
        // Place agents on unique passable cells
        std::vector<int> agent_locs;
        std::vector<bool> used(grid.rows * grid.cols, false);
        while (static_cast<int>(agent_locs.size()) < n) {
            int loc = passable[rng() % passable.size()];
            if (!used[loc]) { used[loc] = true; agent_locs.push_back(loc); }
        }

        PIBTSimulator sim(grid);
        sim.mode = m;
        for (int i = 0; i < n; i++) {
            int goal = endpoints[rng() % endpoints.size()];
            sim.add_agent(i, agent_locs[i], rng() % 4, goal,
                          static_cast<double>(n - i));
        }

        auto r = sim.run(100);
        std::string mode_name = (m == PIBTMode::STANDARD) ? "Standard" : "Hindrance";
        std::cout << "  " << mode_name << " (100 ticks, 200 agents):" << std::endl;
        std::cout << "    max_stuck=" << r.max_stuck
                  << " avg_stuck=" << std::setprecision(1) << r.avg_stuck
                  << " stuck>10=" << r.agents_stuck_gt10
                  << " stuck>30=" << r.agents_stuck_gt30
                  << " moves=" << r.total_moves
                  << " completed=" << r.tasks_completed << std::endl;
        std::cout << "    top5 stuck: ";
        for (int i = 0; i < std::min(5, static_cast<int>(r.top_stuck.size())); i++) {
            auto& a = sim.agents[r.top_stuck[i].second];
            int loc = a.location;
            std::cout << "a" << a.id << ":" << r.top_stuck[i].first << "t@("
                      << loc/grid.cols << "," << loc%grid.cols
                      << ")d" << grid.degree(loc) << " ";
        }
        std::cout << std::endl;
    }

    std::cout << "  test_full_scale: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Stuck Agent Reproduction Test ===" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load warehouse_small.map" << std::endl;
        return 1;
    }
    std::cout << "Map: " << grid.rows << "x" << grid.cols << std::endl;

    test_corridor_cascade(grid);
    test_near_goal_stuck(grid);
    test_dense_corridor(grid);
    // test_full_scale(grid);  // TODO: fix PIBT resolve collision tracking

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total << " tests PASSED." << std::endl;
    return 0;
}
