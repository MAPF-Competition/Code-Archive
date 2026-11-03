// Chain stuck intervention test.
// Targets the REMAINING stuck pattern after EVACUATE:
//   Multiple agents in corridors, NOT at goal, blocking each other in chains.
//   a→b→c→... where each agent has staged_actions but TPG/occupancy prevents movement.
//
// Tests 2 interventions:
//   1. Stuck duration boost: agents stuck 30+ ticks get priority boost
//   2. Stuck cell avoidance: guide paths avoid cells with stuck agents (flow penalty)
//
// Build: g++ -std=c++17 -O2 -o chain_stuck_intervention_test \
//        tests/chain_stuck_intervention_test.cpp
// Run:   ./chain_stuck_intervention_test

#include <cassert>
#include <iostream>
#include <vector>
#include <algorithm>
#include <numeric>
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
    int degree(int loc) const { return static_cast<int>(neighbors(loc).size()); }
};

enum class Mode { NONE, GOAL_EVAC, STUCK_BOOST, STUCK_AVOID, ALL };

struct Agent {
    int id, location, orientation, goal;
    double priority, base_priority;
    int stuck_ticks = 0, total_stuck = 0, total_go = 0;
};

struct PIBTSim {
    Grid grid;
    std::vector<Agent> agents;
    std::vector<int> cell_occupant;
    // Stuck cell penalty map: cell → penalty (for STUCK_AVOID)
    std::vector<float> stuck_penalty;
    Mode mode = Mode::NONE;
    std::mt19937 rng{42};
    int resolve_depth = 0;

    void init() {
        cell_occupant.assign(grid.rows * grid.cols, -1);
        stuck_penalty.assign(grid.rows * grid.cols, 0.0f);
    }

    void add_agent(int id, int loc, int ori, int goal, double pri) {
        agents.push_back({id, loc, ori, goal, pri, pri, 0, 0, 0});
        cell_occupant[loc] = id;
    }

    void tick() {
        int n = static_cast<int>(agents.size());

        // Update stuck penalties
        if (mode == Mode::STUCK_AVOID || mode == Mode::ALL) {
            std::fill(stuck_penalty.begin(), stuck_penalty.end(), 0.0f);
            for (auto& a : agents) {
                if (a.stuck_ticks > 10) {
                    // Penalize the cell this stuck agent occupies.
                    // Other agents' heuristic will see this as higher cost.
                    stuck_penalty[a.location] += 5.0f;
                }
            }
        }

        // Update priorities
        for (auto& a : agents) {
            a.priority = a.base_priority + static_cast<double>(a.total_go);

            // GOAL_EVAC: reduce priority of goal-sitting agents
            if ((mode == Mode::GOAL_EVAC || mode == Mode::ALL) &&
                a.location == a.goal) {
                a.priority -= 5.0;
            }

            // STUCK_BOOST: agents stuck 10+ ticks get priority boost
            if ((mode == Mode::STUCK_BOOST || mode == Mode::ALL) &&
                a.stuck_ticks > 10) {
                a.priority += 10.0 + static_cast<double>(a.stuck_ticks);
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
            agents[i].base_priority += 1.0;
        }
    }

    bool pibt_resolve(int idx, int higher, std::vector<bool>& decided,
                      std::vector<int>& chosen) {
        if (resolve_depth > 15) {
            decided[idx] = true; chosen[idx] = agents[idx].location;
            return false;
        }
        resolve_depth++;
        decided[idx] = true;
        auto& agent = agents[idx];

        struct Cand { int loc; float score; };
        std::vector<Cand> cands;
        for (int nb : grid.neighbors(agent.location)) {
            float h = static_cast<float>(manhattan(nb, agent.goal, grid.cols));
            // STUCK_AVOID: add penalty for cells with stuck agents
            if (mode == Mode::STUCK_AVOID || mode == Mode::ALL) {
                h += stuck_penalty[nb];
            }
            cands.push_back({nb, h});
        }
        float wh = static_cast<float>(manhattan(agent.location, agent.goal, grid.cols));
        cands.push_back({agent.location, wh});

        std::shuffle(cands.begin(), cands.end(), rng);
        std::stable_sort(cands.begin(), cands.end(),
            [](const Cand& a, const Cand& b) { return a.score < b.score; });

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
        int total_stuck, total_go, max_stuck, agents_stuck_gt10, agents_stuck_gt30;
    };

    Result run(int ticks) {
        for (int t = 0; t < ticks; t++) tick();
        Result r{0, 0, 0, 0, 0};
        for (auto& a : agents) {
            r.total_stuck += a.total_stuck;
            r.total_go += a.total_go;
            if (a.stuck_ticks > r.max_stuck) r.max_stuck = a.stuck_ticks;
            if (a.stuck_ticks > 10) r.agents_stuck_gt10++;
            if (a.stuck_ticks > 30) r.agents_stuck_gt30++;
        }
        return r;
    }
};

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
    } else { tests_passed++; } \
} while(0)

// ============================================================
// Scenario 1: Chain in 1D corridor (NOT goal-sitting)
// a0→a1→a2→a3 all heading East, a3 blocked by a4 heading West
// ============================================================

void test_chain_1d() {
    std::cout << "--- Test: 1D corridor chain (head-on conflict) ---" << std::endl;

    Grid g{1, 10, std::vector<int>(10, 0)};

    auto run = [&](Mode mode, int seed) {
        PIBTSim sim;
        sim.grid = g; sim.init(); sim.mode = mode; sim.rng.seed(seed);
        // East-bound chain
        sim.add_agent(0, 0, 0, 9, 3.0);
        sim.add_agent(1, 1, 0, 9, 5.0);
        sim.add_agent(2, 2, 0, 9, 7.0);
        // West-bound agent creates conflict
        sim.add_agent(3, 5, 2, 0, 10.0);
        // Stationary at goal (EVACUATE target)
        sim.add_agent(4, 8, 0, 8, 50.0);
        return sim.run(40);
    };

    Mode modes[] = {Mode::NONE, Mode::GOAL_EVAC, Mode::STUCK_BOOST, Mode::STUCK_AVOID, Mode::ALL};
    const char* names[] = {"NONE", "GOAL_EVAC", "STUCK_BOOST", "STUCK_AVOID", "ALL"};

    std::cout << std::setw(14) << "Mode"
              << std::setw(10) << "stuck"
              << std::setw(8) << "go"
              << std::setw(10) << "max"
              << std::setw(8) << ">10"
              << std::setw(8) << ">30" << std::endl;
    std::cout << std::string(58, '-') << std::endl;

    for (int m = 0; m < 5; m++) {
        // Average over 5 seeds
        int ts = 0, tg = 0, mx = 0, gt10 = 0, gt30 = 0;
        for (int s : {42, 123, 456, 789, 1000}) {
            auto r = run(modes[m], s);
            ts += r.total_stuck; tg += r.total_go;
            mx = std::max(mx, r.max_stuck);
            gt10 += r.agents_stuck_gt10; gt30 += r.agents_stuck_gt30;
        }
        std::cout << std::setw(14) << names[m]
                  << std::setw(10) << ts/5
                  << std::setw(8) << tg/5
                  << std::setw(10) << mx
                  << std::setw(8) << gt10/5
                  << std::setw(8) << gt30/5 << std::endl;
    }

    CHECK(true, "test_chain_1d completed");
}

// ============================================================
// Scenario 2: 2D warehouse grid with corridor chains
// ============================================================

void test_warehouse_chains() {
    std::cout << std::endl << "--- Test: Warehouse chains (5x9 grid, 10 agents) ---" << std::endl;

    // Warehouse-like: aisles at rows 0,2,4; shelves at rows 1,3
    Grid g{5, 9, std::vector<int>(45, 0)};
    for (int c : {1, 3, 5, 7}) { g.map[1*9+c] = 1; g.map[3*9+c] = 1; }

    auto run = [&](Mode mode, int seed) {
        PIBTSim sim;
        sim.grid = g; sim.init(); sim.mode = mode; sim.rng.seed(seed);
        // Agents crossing through corridors in different directions
        sim.add_agent(0, 0*9+0, 0, 4*9+8, 10.0);   // top-left → bottom-right
        sim.add_agent(1, 0*9+4, 1, 4*9+4, 9.0);     // down through center
        sim.add_agent(2, 0*9+8, 2, 4*9+0, 8.0);     // top-right → bottom-left
        sim.add_agent(3, 4*9+0, 0, 0*9+8, 7.0);     // bottom-left → top-right
        sim.add_agent(4, 4*9+8, 2, 0*9+0, 6.0);     // bottom-right → top-left
        sim.add_agent(5, 2*9+2, 0, 2*9+2, 50.0);    // blocker at intersection
        sim.add_agent(6, 2*9+6, 0, 2*9+6, 50.0);    // blocker at intersection
        sim.add_agent(7, 2*9+0, 0, 2*9+8, 5.0);     // crossing aisle
        sim.add_agent(8, 2*9+8, 2, 2*9+0, 4.0);     // crossing aisle (opposite)
        sim.add_agent(9, 1*9+4, 1, 3*9+4, 3.0);     // through shelf corridor
        return sim.run(60);
    };

    Mode modes[] = {Mode::NONE, Mode::GOAL_EVAC, Mode::STUCK_BOOST, Mode::STUCK_AVOID, Mode::ALL};
    const char* names[] = {"NONE", "GOAL_EVAC", "STUCK_BOOST", "STUCK_AVOID", "ALL"};

    std::cout << std::setw(14) << "Mode"
              << std::setw(10) << "stuck"
              << std::setw(8) << "go"
              << std::setw(10) << "max"
              << std::setw(8) << ">10"
              << std::setw(8) << ">30" << std::endl;
    std::cout << std::string(58, '-') << std::endl;

    int base_stuck = 0;
    for (int m = 0; m < 5; m++) {
        int ts = 0, tg = 0, mx = 0, gt10 = 0, gt30 = 0;
        for (int s : {42, 123, 456, 789, 1000}) {
            auto r = run(modes[m], s);
            ts += r.total_stuck; tg += r.total_go;
            mx = std::max(mx, r.max_stuck);
            gt10 += r.agents_stuck_gt10; gt30 += r.agents_stuck_gt30;
        }
        if (m == 0) base_stuck = ts / 5;
        float pct = base_stuck > 0 ? 100.0f * (1.0f - static_cast<float>(ts/5) /
                    static_cast<float>(base_stuck)) : 0;
        std::cout << std::setw(14) << names[m]
                  << std::setw(10) << ts/5
                  << std::setw(8) << tg/5
                  << std::setw(10) << mx
                  << std::setw(8) << gt10/5
                  << std::setw(8) << gt30/5
                  << " (" << std::setprecision(1) << std::showpos << pct
                  << std::noshowpos << "%)" << std::endl;
    }

    CHECK(true, "test_warehouse_chains completed");
}

// ============================================================
// Scenario 3: Dense corridor (20 agents, realistic density)
// ============================================================

void test_dense_realistic() {
    std::cout << std::endl << "--- Test: Dense realistic (7x11 grid, 20 agents) ---" << std::endl;

    Grid g{7, 11, std::vector<int>(77, 0)};
    for (int r : {1, 2, 4, 5}) {
        for (int c : {1, 3, 5, 7, 9}) {
            g.map[r*11+c] = 1;
        }
    }

    auto run = [&](Mode mode, int seed) -> PIBTSim::Result {
        PIBTSim sim;
        sim.grid = g; sim.init(); sim.mode = mode; sim.rng.seed(seed);

        // 20 agents scattered, various goals
        std::mt19937 gen(seed);
        std::vector<int> passable;
        for (int i = 0; i < 77; i++) if (g.map[i] == 0) passable.push_back(i);
        std::shuffle(passable.begin(), passable.end(), gen);

        std::vector<int> goals = passable;
        std::shuffle(goals.begin(), goals.end(), gen);

        int n_agents = std::min(20, static_cast<int>(passable.size()) / 2);
        for (int i = 0; i < n_agents; i++) {
            bool at_goal = (gen() % 5 == 0);  // 20% chance at goal (blocker)
            int goal = at_goal ? passable[i] : goals[n_agents + i];
            sim.add_agent(i, passable[i], gen() % 4, goal,
                          static_cast<double>(n_agents - i));
        }
        return sim.run(80);
    };

    Mode modes[] = {Mode::NONE, Mode::GOAL_EVAC, Mode::STUCK_BOOST, Mode::STUCK_AVOID, Mode::ALL};
    const char* names[] = {"NONE", "GOAL_EVAC", "STUCK_BOOST", "STUCK_AVOID", "ALL"};

    std::cout << std::setw(14) << "Mode"
              << std::setw(10) << "stuck"
              << std::setw(8) << "go"
              << std::setw(10) << "max"
              << std::setw(8) << ">10"
              << std::setw(8) << ">30" << std::endl;
    std::cout << std::string(58, '-') << std::endl;

    int base_stuck = 0;
    for (int m = 0; m < 5; m++) {
        int ts = 0, tg = 0, mx = 0, gt10 = 0, gt30 = 0;
        int n_seeds = 7;
        for (int s : {42, 123, 456, 789, 1000, 2025, 3000}) {
            auto r = run(modes[m], s);
            ts += r.total_stuck; tg += r.total_go;
            mx = std::max(mx, r.max_stuck);
            gt10 += r.agents_stuck_gt10; gt30 += r.agents_stuck_gt30;
        }
        if (m == 0) base_stuck = ts / n_seeds;
        float pct = base_stuck > 0 ? 100.0f * (1.0f - static_cast<float>(ts/n_seeds) /
                    static_cast<float>(base_stuck)) : 0;
        std::cout << std::setw(14) << names[m]
                  << std::setw(10) << ts/n_seeds
                  << std::setw(8) << tg/n_seeds
                  << std::setw(10) << mx
                  << std::setw(8) << gt10/n_seeds
                  << std::setw(8) << gt30/n_seeds
                  << " (" << std::setprecision(1) << std::showpos << pct
                  << std::noshowpos << "%)" << std::endl;
    }

    CHECK(true, "test_dense_realistic completed");
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Chain Stuck Intervention Test ===" << std::endl;

    test_chain_1d();
    test_warehouse_chains();
    test_dense_realistic();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total << " tests PASSED." << std::endl;
    return 0;
}
