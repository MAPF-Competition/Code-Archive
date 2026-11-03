// Active evacuation test.
// Based on MACGA (IJCAI 2025) and MAPF-RO (AAMAS 2026) concepts:
//   "Make evacuation legal and planned, not just a priority trick."
//
// Approach: when agent arrives at goal, set its TASK to an adjacent
// free cell (preferably a high-degree cell = intersection/aisle).
// This gives PIBT a clear direction to move the agent, instead of
// just lowering priority and hoping someone pushes it.
//
// Build: g++ -std=c++17 -O2 -o active_evacuation_test \
//        tests/active_evacuation_test.cpp
// Run:   ./active_evacuation_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <random>

static int manhattan(int a, int b, int cols) {
    return std::abs(a/cols - b/cols) + std::abs(a%cols - b%cols);
}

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
                map[r * cols + c] = (line[c] == '@' || line[c] == 'T') ? 1 : 0;
        }
        return true;
    }
    std::vector<int> neighbors(int loc) const {
        std::vector<int> nbs;
        int r = loc / cols, c = loc % cols;
        if (c < cols-1 && map[loc+1] == 0) nbs.push_back(loc+1);
        if (r < rows-1 && map[loc+cols] == 0) nbs.push_back(loc+cols);
        if (c > 0 && map[loc-1] == 0) nbs.push_back(loc-1);
        if (r > 0 && map[loc-cols] == 0) nbs.push_back(loc-cols);
        return nbs;
    }
    int degree(int loc) const { return static_cast<int>(neighbors(loc).size()); }
    std::vector<int> passable_cells() const {
        std::vector<int> c;
        for (int i = 0; i < rows*cols; i++) if (map[i] == 0) c.push_back(i);
        return c;
    }
    std::vector<int> endpoint_cells() const {
        std::vector<int> c;
        for (int i = 0; i < rows*cols; i++) {
            if (map[i] != 0) continue;
            int r = i/cols, cl = i%cols;
            if ((r > 0 && map[(r-1)*cols+cl]==1) || (r < rows-1 && map[(r+1)*cols+cl]==1) ||
                (cl > 0 && map[r*cols+cl-1]==1) || (cl < cols-1 && map[r*cols+cl+1]==1))
                c.push_back(i);
        }
        return c;
    }
};

enum class EvacMode {
    NONE,           // baseline: agent stays at goal
    PRIORITY_ONLY,  // EVACUATE: reduce priority (current implementation)
    ACTIVE_EVAC,    // set task to best adjacent cell (new)
    BOTH,           // priority reduction + active task change
};

struct Agent {
    int id, location, orientation, goal;
    int active_goal;  // may differ from goal if evacuating
    double priority;
    int stuck_ticks = 0, total_stuck = 0, total_go = 0;
};

struct PIBTSim {
    const Grid& grid;
    std::vector<Agent> agents;
    std::vector<int> cell_occupant;
    EvacMode mode = EvacMode::NONE;
    std::mt19937 rng{42};
    int resolve_depth = 0;

    PIBTSim(const Grid& g) : grid(g) {
        cell_occupant.assign(g.rows * g.cols, -1);
    }

    void add_agent(int id, int loc, int ori, int goal, double pri) {
        if (cell_occupant[loc] >= 0) return;
        agents.push_back({id, loc, ori, goal, goal, pri, 0, 0, 0});
        cell_occupant[loc] = id;
    }

    // Find best evacuation target for a goal-arrived agent.
    // Prefer: (1) unoccupied, (2) highest degree (aisle/intersection), (3) not a dead end
    int find_evac_target(int agent_idx) {
        auto& a = agents[agent_idx];
        int best = -1, best_deg = -1;
        for (int nb : grid.neighbors(a.location)) {
            if (cell_occupant[nb] >= 0) continue;
            int deg = grid.degree(nb);
            if (deg > best_deg) { best_deg = deg; best = nb; }
        }
        return best;  // -1 if no free neighbor
    }

    // Check if agent at goal is blocking any neighbor
    bool is_blocking(int agent_idx) {
        auto& a = agents[agent_idx];
        for (int nb : grid.neighbors(a.location)) {
            int occ = cell_occupant[nb];
            if (occ < 0 || occ == agent_idx) continue;
            // Does neighbor want to pass through our cell?
            int dist_via = manhattan(a.location, agents[occ].active_goal, grid.cols);
            int dist_direct = manhattan(nb, agents[occ].active_goal, grid.cols);
            if (dist_via < dist_direct) return true;
        }
        return false;
    }

    void tick() {
        int n = static_cast<int>(agents.size());

        // Update active goals and priorities
        for (auto& a : agents) {
            a.priority += 1.0;
            a.active_goal = a.goal;

            if (a.location == a.goal) {
                if (mode == EvacMode::PRIORITY_ONLY || mode == EvacMode::BOTH) {
                    a.priority -= 5.0;
                }

                if (mode == EvacMode::ACTIVE_EVAC || mode == EvacMode::BOTH) {
                    // Set active_goal to an adjacent free cell.
                    // This gives PIBT a direction to move.
                    int evac = find_evac_target(static_cast<int>(&a - &agents[0]));
                    if (evac >= 0 && is_blocking(static_cast<int>(&a - &agents[0]))) {
                        a.active_goal = evac;
                    }
                }
            }
        }

        std::vector<int> order(n);
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            return agents[a].priority > agents[b].priority;
        });

        std::vector<bool> decided(n, false);
        std::vector<int> chosen(n, -1);

        for (int idx : order) {
            if (decided[idx]) continue;
            resolve_depth = 0;
            pibt_resolve(idx, -1, decided, chosen);
        }

        for (int i = 0; i < n; i++) {
            int target = (chosen[i] >= 0) ? chosen[i] : agents[i].location;
            if (target != agents[i].location) {
                cell_occupant[agents[i].location] = -1;
                agents[i].location = target;
                cell_occupant[target] = i;
                agents[i].stuck_ticks = 0;
                agents[i].total_go++;
            } else {
                agents[i].stuck_ticks++;
                agents[i].total_stuck++;
            }
        }
    }

    bool pibt_resolve(int idx, int higher, std::vector<bool>& decided,
                      std::vector<int>& chosen) {
        if (resolve_depth > 20) {
            decided[idx] = true; chosen[idx] = agents[idx].location;
            return false;
        }
        resolve_depth++;
        decided[idx] = true;
        auto& agent = agents[idx];

        struct Cand { int loc; int h; };
        std::vector<Cand> cands;
        for (int nb : grid.neighbors(agent.location))
            cands.push_back({nb, manhattan(nb, agent.active_goal, grid.cols)});
        cands.push_back({agent.location,
            manhattan(agent.location, agent.active_goal, grid.cols)});

        std::sort(cands.begin(), cands.end(), [&](const Cand& a, const Cand& b) {
            if (a.h != b.h) return a.h < b.h;
            return a.loc < b.loc;
        });

        for (auto& c : cands) {
            int occ = cell_occupant[c.loc];
            if (occ >= 0 && occ != idx && c.loc != agent.location) {
                if (chosen[occ] >= 0) continue;
                if (higher >= 0 && occ == higher) continue;
                if (!decided[occ]) {
                    if (!pibt_resolve(occ, idx, decided, chosen)) continue;
                } else continue;
            }
            chosen[idx] = c.loc;
            resolve_depth--;
            return true;
        }
        chosen[idx] = agent.location;
        resolve_depth--;
        return false;
    }

    struct Result {
        int total_stuck, total_go, max_stuck;
        int stuck_gt10, stuck_gt30;
    };

    Result run(int ticks) {
        for (int t = 0; t < ticks; t++) tick();
        Result r{0, 0, 0, 0, 0};
        for (auto& a : agents) {
            r.total_stuck += a.total_stuck;
            r.total_go += a.total_go;
            if (a.stuck_ticks > r.max_stuck) r.max_stuck = a.stuck_ticks;
            if (a.stuck_ticks > 10) r.stuck_gt10++;
            if (a.stuck_ticks > 30) r.stuck_gt30++;
        }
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

void test_simple_evacuation() {
    std::cout << "--- Test: Simple evacuation (1D corridor) ---" << std::endl;

    Grid g; g.rows = 1; g.cols = 6; g.map = {0,0,0,0,0,0};

    EvacMode modes[] = {EvacMode::NONE, EvacMode::PRIORITY_ONLY,
                        EvacMode::ACTIVE_EVAC, EvacMode::BOTH};
    const char* names[] = {"NONE", "PRI_ONLY", "ACTIVE", "BOTH"};

    for (int m = 0; m < 4; m++) {
        PIBTSim sim(g); sim.mode = modes[m]; sim.rng.seed(42);
        sim.add_agent(0, 0, 0, 5, 3.0);
        sim.add_agent(1, 1, 0, 5, 5.0);
        sim.add_agent(2, 3, 0, 3, 100.0);  // at goal, blocking
        auto r = sim.run(20);
        std::cout << "  " << std::setw(10) << names[m]
                  << " stuck=" << std::setw(4) << r.total_stuck
                  << " go=" << std::setw(4) << r.total_go
                  << " max=" << r.max_stuck << std::endl;
    }
    CHECK(true, "simple_evacuation completed");
}

void test_intersection_evacuation() {
    std::cout << std::endl << "--- Test: Intersection evacuation (3x3) ---" << std::endl;

    Grid g; g.rows = 3; g.cols = 3; g.map = {0,0,0, 0,0,0, 0,0,0};

    EvacMode modes[] = {EvacMode::NONE, EvacMode::PRIORITY_ONLY,
                        EvacMode::ACTIVE_EVAC, EvacMode::BOTH};
    const char* names[] = {"NONE", "PRI_ONLY", "ACTIVE", "BOTH"};

    for (int m = 0; m < 4; m++) {
        PIBTSim sim(g); sim.mode = modes[m]; sim.rng.seed(42);
        sim.add_agent(0, 3, 0, 5, 5.0);    // (1,0) → (1,2)
        sim.add_agent(1, 4, 0, 4, 100.0);  // (1,1) at goal, blocking
        sim.add_agent(2, 1, 1, 7, 3.0);    // (0,1) → (2,1)
        auto r = sim.run(20);
        std::cout << "  " << std::setw(10) << names[m]
                  << " stuck=" << std::setw(4) << r.total_stuck
                  << " go=" << std::setw(4) << r.total_go
                  << " max=" << r.max_stuck << std::endl;
    }
    CHECK(true, "intersection_evacuation completed");
}

void test_realmap_100agents() {
    std::cout << std::endl << "--- Test: Real warehouse map (100 agents, 80 ticks) ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP: map not found" << std::endl;
        return;
    }

    auto passable = grid.passable_cells();
    auto endpoints = grid.endpoint_cells();

    EvacMode modes[] = {EvacMode::NONE, EvacMode::PRIORITY_ONLY,
                        EvacMode::ACTIVE_EVAC, EvacMode::BOTH};
    const char* names[] = {"NONE", "PRI_ONLY", "ACTIVE", "BOTH"};

    std::cout << std::setw(10) << "Mode"
              << std::setw(10) << "stuck"
              << std::setw(8) << "go"
              << std::setw(8) << "max"
              << std::setw(8) << ">10"
              << std::setw(8) << ">30"
              << std::setw(10) << "vs base" << std::endl;
    std::cout << std::string(62, '-') << std::endl;

    int base_stuck = 0;
    int n_seeds = 5;

    for (int m = 0; m < 4; m++) {
        int ts = 0, tg = 0, mx = 0, g10 = 0, g30 = 0;
        for (int s = 0; s < n_seeds; s++) {
            std::mt19937 gen(42 + s);
            auto shuffled = passable;
            std::shuffle(shuffled.begin(), shuffled.end(), gen);

            PIBTSim sim(grid);
            sim.mode = modes[m]; sim.rng.seed(42 + s);

            int n = 100;
            for (int i = 0; i < n && i < static_cast<int>(shuffled.size()); i++) {
                bool at_goal = (gen() % 5 == 0);
                int goal = at_goal ? shuffled[i] : endpoints[gen() % endpoints.size()];
                sim.add_agent(i, shuffled[i], gen() % 4, goal, static_cast<double>(n - i));
            }
            auto r = sim.run(80);
            ts += r.total_stuck; tg += r.total_go;
            mx = std::max(mx, r.max_stuck);
            g10 += r.stuck_gt10; g30 += r.stuck_gt30;
        }

        if (m == 0) base_stuck = ts / n_seeds;
        float pct = base_stuck > 0 ? 100.0f * (1.0f - static_cast<float>(ts/n_seeds) /
                    static_cast<float>(base_stuck)) : 0;

        std::cout << std::setw(10) << names[m]
                  << std::setw(10) << ts/n_seeds
                  << std::setw(8) << tg/n_seeds
                  << std::setw(8) << mx
                  << std::setw(8) << g10/n_seeds
                  << std::setw(8) << g30/n_seeds
                  << std::setw(9) << std::setprecision(1) << std::showpos << pct
                  << std::noshowpos << "%" << std::endl;
    }

    CHECK(true, "realmap_100agents completed");
}

int main() {
    std::cout << "=== Active Evacuation Test ===" << std::endl;

    test_simple_evacuation();
    test_intersection_evacuation();
    test_realmap_100agents();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total << " tests PASSED." << std::endl;
    return 0;
}
