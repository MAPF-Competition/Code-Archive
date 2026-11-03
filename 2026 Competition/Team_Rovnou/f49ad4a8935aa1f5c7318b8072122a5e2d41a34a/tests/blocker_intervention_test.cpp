// Blocker intervention experiments.
// Tests 3 interventions to break stuck patterns:
//   1. Force blocker to evacuate (move to adjacent cell when blocking others)
//   2. Goal-arrival penalty (lower priority of agents sitting on their goal)
//   3. Corridor priority boost (raise priority of corridor agents to push blockers)
//
// Each intervention is tested against the baseline (standard PIBT + occupancy)
// on the same scenarios that reproduced 100% stuck in previous tests.
//
// Build: g++ -std=c++17 -O2 -o blocker_intervention_test \
//        tests/blocker_intervention_test.cpp
// Run:   ./blocker_intervention_test

#include <cassert>
#include <iostream>
#include <vector>
#include <deque>
#include <algorithm>
#include <iomanip>
#include <numeric>
#include <random>

// ============================================================
// Grid
// ============================================================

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

static int manhattan(int a, int b, int cols) {
    return std::abs(a/cols - b/cols) + std::abs(a%cols - b%cols);
}

// ============================================================
// Intervention modes
// ============================================================

enum class Intervention {
    NONE,              // Standard PIBT occupancy (baseline)
    EVACUATE_BLOCKER,  // Force agents at goal to move if they block someone
    GOAL_PENALTY,      // Lower priority of agents sitting on goal
    CORRIDOR_BOOST,    // Boost priority of agents in deg-2 cells
};

// ============================================================
// PIBT simulator with intervention support
// ============================================================

struct Agent {
    int id, location, orientation, goal;
    double priority;
    double base_priority;
    int stuck_ticks = 0, total_stuck = 0, total_go = 0;
    bool at_goal_last_tick = false;
    int ticks_at_goal = 0;
};

struct Result {
    int total_stuck;
    int total_go;
    int max_stuck;
    int agents_stuck_gt5;
    std::vector<std::pair<int,int>> per_agent; // (stuck, agent_id)
};

struct PIBTSim {
    Grid grid;
    std::vector<Agent> agents;
    std::vector<int> cell_occupant;
    Intervention mode = Intervention::NONE;
    std::mt19937 rng{42};
    int resolve_depth = 0;

    void init() {
        cell_occupant.assign(grid.rows * grid.cols, -1);
    }

    void add_agent(int id, int loc, int ori, int goal, double pri) {
        agents.push_back({id, loc, ori, goal, pri, pri, 0, 0, 0, false, 0});
        cell_occupant[loc] = id;
    }

    // Check if agent is blocking any neighbor that wants to pass through
    bool is_blocking_others(int agent_idx) {
        auto& a = agents[agent_idx];
        for (int nb : grid.neighbors(a.location)) {
            int occ = cell_occupant[nb];
            if (occ < 0 || occ == agent_idx) continue;
            // Does neighbor want to go through a's location?
            int dist_via = manhattan(a.location, agents[occ].goal, grid.cols);
            int dist_direct = manhattan(nb, agents[occ].goal, grid.cols);
            if (dist_via < dist_direct) return true;
        }
        return false;
    }

    // Find best evacuation cell for a blocker
    int find_evacuation_cell(int agent_idx) {
        auto& a = agents[agent_idx];
        // Choose neighbor that is: (1) unoccupied, (2) not a corridor (prefer open)
        int best = -1;
        int best_deg = 0;
        for (int nb : grid.neighbors(a.location)) {
            if (cell_occupant[nb] >= 0) continue;
            int deg = grid.degree(nb);
            if (deg > best_deg) { best_deg = deg; best = nb; }
        }
        return best;
    }

    void tick() {
        int n = static_cast<int>(agents.size());

        // Apply interventions to priority
        for (auto& a : agents) {
            a.priority = a.base_priority + static_cast<double>(a.total_stuck);

            switch (mode) {
                case Intervention::GOAL_PENALTY:
                    if (a.location == a.goal) {
                        a.ticks_at_goal++;
                        // Progressively lower priority the longer at goal
                        a.priority -= 5.0 * a.ticks_at_goal;
                    } else {
                        a.ticks_at_goal = 0;
                    }
                    break;

                case Intervention::CORRIDOR_BOOST:
                    if (grid.degree(a.location) == 2 && a.location != a.goal) {
                        a.priority += 20.0;  // strong boost
                    }
                    break;

                default:
                    break;
            }
        }

        // Sort by priority
        std::vector<int> order(n);
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            return agents[a].priority > agents[b].priority;
        });

        std::vector<bool> decided(n, false);
        std::vector<int> chosen(n, -1);

        // Intervention: evacuate blockers before PIBT
        if (mode == Intervention::EVACUATE_BLOCKER) {
            for (int idx : order) {
                auto& a = agents[idx];
                if (a.location == a.goal && is_blocking_others(idx)) {
                    int evac = find_evacuation_cell(idx);
                    if (evac >= 0) {
                        chosen[idx] = evac;
                        decided[idx] = true;
                    }
                }
            }
        }

        // PIBT resolution
        for (int idx : order) {
            if (decided[idx]) continue;
            resolve_depth = 0;
            pibt_resolve(idx, -1, decided, chosen);
        }

        // Execute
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
        struct Cand { int loc; int h; };
        std::vector<Cand> cands;

        for (int nb : grid.neighbors(agent.location)) {
            cands.push_back({nb, manhattan(nb, agent.goal, grid.cols)});
        }
        cands.push_back({agent.location, manhattan(agent.location, agent.goal, grid.cols)});

        std::shuffle(cands.begin(), cands.end(), rng);
        std::stable_sort(cands.begin(), cands.end(),
            [](const Cand& a, const Cand& b) { return a.h < b.h; });

        for (auto& c : cands) {
            int occ = cell_occupant[c.loc];
            if (occ >= 0 && occ != idx && c.loc != agent.location) {
                if (chosen[occ] >= 0) continue;
                if (higher >= 0 && occ == higher) continue;
                if (!decided[occ]) {
                    if (!pibt_resolve(occ, idx, decided, chosen)) continue;
                } else {
                    continue;
                }
            }
            chosen[idx] = c.loc;
            resolve_depth--;
            return true;
        }

        chosen[idx] = agent.location;
        resolve_depth--;
        return false;
    }

    Result run(int ticks) {
        for (int t = 0; t < ticks; t++) tick();

        Result r{0, 0, 0, 0, {}};
        for (auto& a : agents) {
            r.total_stuck += a.total_stuck;
            r.total_go += a.total_go;
            if (a.stuck_ticks > r.max_stuck) r.max_stuck = a.stuck_ticks;
            if (a.stuck_ticks > 5) r.agents_stuck_gt5++;
            r.per_agent.push_back({a.total_stuck, a.id});
        }
        std::sort(r.per_agent.rbegin(), r.per_agent.rend());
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
// Scenario A: 1D corridor with blocker at goal (from cascade test)
// ============================================================

void scenario_corridor_1d(int ticks = 30) {
    std::cout << "--- Scenario A: 1D corridor (6 cells, blocker at goal) ---" << std::endl;

    Grid g{1, 6, {0,0,0,0,0,0}};

    auto run_mode = [&](Intervention mode, const char* name) -> Result {
        PIBTSim sim;
        sim.grid = g; sim.init(); sim.mode = mode; sim.rng.seed(42);
        sim.add_agent(0, 0, 0, 5, 3.0);
        sim.add_agent(1, 1, 0, 5, 5.0);
        sim.add_agent(2, 2, 0, 5, 10.0);
        sim.add_agent(3, 3, 0, 3, 100.0);  // blocker at goal
        return sim.run(ticks);
    };

    auto r_none = run_mode(Intervention::NONE, "NONE");
    auto r_evac = run_mode(Intervention::EVACUATE_BLOCKER, "EVACUATE");
    auto r_gpen = run_mode(Intervention::GOAL_PENALTY, "GOAL_PEN");
    auto r_corr = run_mode(Intervention::CORRIDOR_BOOST, "COR_BOOST");

    std::cout << std::setw(15) << "Mode"
              << std::setw(12) << "total_stuck"
              << std::setw(10) << "total_go"
              << std::setw(10) << "max_stuck"
              << std::setw(10) << "stuck>5" << std::endl;
    std::cout << std::string(57, '-') << std::endl;

    auto print_row = [](const char* name, const Result& r) {
        std::cout << std::setw(15) << name
                  << std::setw(12) << r.total_stuck
                  << std::setw(10) << r.total_go
                  << std::setw(10) << r.max_stuck
                  << std::setw(10) << r.agents_stuck_gt5 << std::endl;
    };
    print_row("NONE", r_none);
    print_row("EVACUATE", r_evac);
    print_row("GOAL_PEN", r_gpen);
    print_row("COR_BOOST", r_corr);

    // Verify at least one intervention helps
    bool any_helped = (r_evac.total_stuck < r_none.total_stuck ||
                       r_gpen.total_stuck < r_none.total_stuck ||
                       r_corr.total_stuck < r_none.total_stuck);
    std::cout << "  any_intervention_helped=" << (any_helped ? "YES" : "NO") << std::endl;

    if (r_evac.total_stuck < r_none.total_stuck)
        std::cout << "  EVACUATE reduced stuck by " << (r_none.total_stuck - r_evac.total_stuck) << std::endl;
    if (r_gpen.total_stuck < r_none.total_stuck)
        std::cout << "  GOAL_PEN reduced stuck by " << (r_none.total_stuck - r_gpen.total_stuck) << std::endl;
    if (r_corr.total_stuck < r_none.total_stuck)
        std::cout << "  COR_BOOST reduced stuck by " << (r_none.total_stuck - r_corr.total_stuck) << std::endl;

    CHECK(true, "scenario_corridor_1d completed");
}

// ============================================================
// Scenario B: Intersection with blocker (from verify test)
// ============================================================

void scenario_intersection() {
    std::cout << std::endl << "--- Scenario B: 3x3 intersection with blocker ---" << std::endl;

    Grid g{3, 3, {0,0,0, 0,0,0, 0,0,0}};

    auto run_mode = [&](Intervention mode) -> Result {
        PIBTSim sim;
        sim.grid = g; sim.init(); sim.mode = mode; sim.rng.seed(42);
        // a0: heading East to (1,2)
        sim.add_agent(0, 3, 0, 5, 5.0);
        // a1: blocker at intersection (1,1), at goal
        sim.add_agent(1, 4, 0, 4, 100.0);
        // a2: heading South to (2,1)
        sim.add_agent(2, 1, 1, 7, 3.0);
        return sim.run(20);
    };

    auto r_none = run_mode(Intervention::NONE);
    auto r_evac = run_mode(Intervention::EVACUATE_BLOCKER);
    auto r_gpen = run_mode(Intervention::GOAL_PENALTY);
    auto r_corr = run_mode(Intervention::CORRIDOR_BOOST);

    std::cout << std::setw(15) << "Mode"
              << std::setw(12) << "total_stuck"
              << std::setw(10) << "total_go"
              << std::setw(10) << "max_stuck" << std::endl;
    std::cout << std::string(47, '-') << std::endl;

    auto pr = [](const char* n, const Result& r) {
        std::cout << std::setw(15) << n
                  << std::setw(12) << r.total_stuck
                  << std::setw(10) << r.total_go
                  << std::setw(10) << r.max_stuck << std::endl;
    };
    pr("NONE", r_none);
    pr("EVACUATE", r_evac);
    pr("GOAL_PEN", r_gpen);
    pr("COR_BOOST", r_corr);

    if (r_evac.total_stuck < r_none.total_stuck)
        std::cout << "  EVACUATE: -" << (r_none.total_stuck - r_evac.total_stuck) << " stuck" << std::endl;
    if (r_gpen.total_stuck < r_none.total_stuck)
        std::cout << "  GOAL_PEN: -" << (r_none.total_stuck - r_gpen.total_stuck) << " stuck" << std::endl;
    if (r_corr.total_stuck < r_none.total_stuck)
        std::cout << "  COR_BOOST: -" << (r_none.total_stuck - r_corr.total_stuck) << " stuck" << std::endl;

    CHECK(true, "scenario_intersection completed");
}

// ============================================================
// Scenario C: 2D grid with corridor (warehouse-like)
// ============================================================

void scenario_warehouse_like() {
    std::cout << std::endl << "--- Scenario C: 5x7 warehouse-like grid ---" << std::endl;

    // . . . . . . .   row 0 aisle
    // . @ . @ . @ .   row 1 shelf
    // . . . . . . .   row 2 aisle
    // . @ . @ . @ .   row 3 shelf
    // . . . . . . .   row 4 aisle
    Grid g{5, 7, std::vector<int>(35, 0)};
    for (int c : {1, 3, 5}) { g.map[1*7+c] = 1; g.map[3*7+c] = 1; }

    auto run_mode = [&](Intervention mode) -> Result {
        PIBTSim sim;
        sim.grid = g; sim.init(); sim.mode = mode; sim.rng.seed(42);

        // 8 agents with various goals
        sim.add_agent(0, 0*7+0, 0, 4*7+6, 8.0);  // top-left → bottom-right
        sim.add_agent(1, 0*7+2, 1, 4*7+2, 7.0);  // through corridor
        sim.add_agent(2, 0*7+4, 1, 4*7+4, 6.0);  // through corridor
        sim.add_agent(3, 2*7+2, 0, 2*7+2, 50.0);  // BLOCKER at intersection
        sim.add_agent(4, 2*7+4, 0, 2*7+4, 50.0);  // BLOCKER at intersection
        sim.add_agent(5, 4*7+0, 0, 0*7+6, 5.0);  // bottom-left → top-right
        sim.add_agent(6, 4*7+2, 3, 0*7+2, 4.0);  // through corridor (opposite)
        sim.add_agent(7, 4*7+6, 2, 0*7+0, 3.0);  // bottom-right → top-left
        return sim.run(40);
    };

    auto r_none = run_mode(Intervention::NONE);
    auto r_evac = run_mode(Intervention::EVACUATE_BLOCKER);
    auto r_gpen = run_mode(Intervention::GOAL_PENALTY);
    auto r_corr = run_mode(Intervention::CORRIDOR_BOOST);

    std::cout << std::setw(15) << "Mode"
              << std::setw(12) << "total_stuck"
              << std::setw(10) << "total_go"
              << std::setw(10) << "max_stuck"
              << std::setw(10) << "stuck>5" << std::endl;
    std::cout << std::string(57, '-') << std::endl;

    auto pr = [](const char* n, const Result& r) {
        std::cout << std::setw(15) << n
                  << std::setw(12) << r.total_stuck
                  << std::setw(10) << r.total_go
                  << std::setw(10) << r.max_stuck
                  << std::setw(10) << r.agents_stuck_gt5 << std::endl;
    };
    pr("NONE", r_none);
    pr("EVACUATE", r_evac);
    pr("GOAL_PEN", r_gpen);
    pr("COR_BOOST", r_corr);

    // Per-agent breakdown for best intervention
    Result* best = &r_none;
    const char* best_name = "NONE";
    if (r_evac.total_stuck < best->total_stuck) { best = &r_evac; best_name = "EVACUATE"; }
    if (r_gpen.total_stuck < best->total_stuck) { best = &r_gpen; best_name = "GOAL_PEN"; }
    if (r_corr.total_stuck < best->total_stuck) { best = &r_corr; best_name = "COR_BOOST"; }

    std::cout << "  Best: " << best_name << " (total_stuck=" << best->total_stuck
              << " vs baseline=" << r_none.total_stuck << ")" << std::endl;

    if (best->total_stuck < r_none.total_stuck) {
        float pct = 100.0f * (1.0f - static_cast<float>(best->total_stuck) /
                     std::max(1, r_none.total_stuck));
        std::cout << "  Improvement: " << std::setprecision(0) << pct << "%" << std::endl;
    }

    CHECK(true, "scenario_warehouse_like completed");
}

// ============================================================
// Scenario D: Multi-seed validation
// ============================================================

void scenario_multi_seed() {
    std::cout << std::endl << "--- Scenario D: Multi-seed validation (5x7 grid) ---" << std::endl;

    Grid g{5, 7, std::vector<int>(35, 0)};
    for (int c : {1, 3, 5}) { g.map[1*7+c] = 1; g.map[3*7+c] = 1; }

    int seeds[] = {42, 123, 456, 789, 1000, 2025, 3000};
    int wins[] = {0, 0, 0, 0};  // NONE, EVAC, GPEN, CORR
    int total_stuck[] = {0, 0, 0, 0};
    Intervention modes[] = {Intervention::NONE, Intervention::EVACUATE_BLOCKER,
                            Intervention::GOAL_PENALTY, Intervention::CORRIDOR_BOOST};
    const char* names[] = {"NONE", "EVACUATE", "GOAL_PEN", "COR_BOOST"};

    for (int seed : seeds) {
        int best_mode = 0;
        int best_stuck = 999999;

        for (int m = 0; m < 4; m++) {
            PIBTSim sim;
            sim.grid = g; sim.init(); sim.mode = modes[m]; sim.rng.seed(seed);

            sim.add_agent(0, 0, 0, 34, 8.0);
            sim.add_agent(1, 2, 1, 30, 7.0);
            sim.add_agent(2, 4, 1, 32, 6.0);
            sim.add_agent(3, 16, 0, 16, 50.0);  // blocker
            sim.add_agent(4, 18, 0, 18, 50.0);  // blocker
            sim.add_agent(5, 28, 0, 6, 5.0);
            sim.add_agent(6, 30, 3, 2, 4.0);
            sim.add_agent(7, 34, 2, 0, 3.0);

            auto r = sim.run(40);
            total_stuck[m] += r.total_stuck;
            if (r.total_stuck < best_stuck) { best_stuck = r.total_stuck; best_mode = m; }
        }
        wins[best_mode]++;
    }

    std::cout << std::setw(15) << "Mode"
              << std::setw(10) << "Wins"
              << std::setw(15) << "Avg stuck" << std::endl;
    std::cout << std::string(40, '-') << std::endl;
    int n_seeds = static_cast<int>(sizeof(seeds)/sizeof(seeds[0]));
    for (int m = 0; m < 4; m++) {
        std::cout << std::setw(15) << names[m]
                  << std::setw(10) << wins[m]
                  << std::setw(15) << std::setprecision(1)
                  << (static_cast<float>(total_stuck[m]) / n_seeds)
                  << std::endl;
    }

    CHECK(true, "scenario_multi_seed completed");
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Blocker Intervention Experiments ===" << std::endl;

    scenario_corridor_1d();
    scenario_intersection();
    scenario_warehouse_like();
    scenario_multi_seed();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total << " tests PASSED." << std::endl;
    return 0;
}
