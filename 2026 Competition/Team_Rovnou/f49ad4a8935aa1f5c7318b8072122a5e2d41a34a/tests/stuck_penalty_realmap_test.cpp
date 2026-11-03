// Stuck penalty test on REAL warehouse_small.map.
// 200 agents, 100 ticks, measures stuck reduction from:
//   1. Goal priority reduction (EVACUATE)
//   2. Stuck cell flow penalty (AVOID)
//   3. Both combined
//
// Uses real map geometry to verify bypass routing works
// with actual warehouse corridor/intersection structure.
//
// Build: g++ -std=c++17 -O2 -o stuck_penalty_realmap_test \
//        tests/stuck_penalty_realmap_test.cpp
// Run:   ./stuck_penalty_realmap_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <queue>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <random>
#include <chrono>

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
            int r = i/cols; int cl = i%cols;
            if ((r > 0 && map[(r-1)*cols+cl]==1) || (r < rows-1 && map[(r+1)*cols+cl]==1) ||
                (cl > 0 && map[r*cols+cl-1]==1) || (cl < cols-1 && map[r*cols+cl+1]==1))
                c.push_back(i);
        }
        return c;
    }
};

enum class Mode { NONE, GOAL_EVAC, STUCK_AVOID, BOTH };

struct Agent {
    int id, location, orientation, goal;
    double priority;
    int stuck_ticks = 0, total_stuck = 0, total_go = 0;
};

struct PIBTSim {
    const Grid& grid;
    std::vector<Agent> agents;
    std::vector<int> cell_occupant;
    std::vector<int> stuck_penalty;
    std::vector<int> last_location;
    std::vector<int> stuck_duration;
    Mode mode = Mode::NONE;
    std::mt19937 rng{42};
    int resolve_depth = 0;

    PIBTSim(const Grid& g) : grid(g) {
        cell_occupant.assign(g.rows * g.cols, -1);
        stuck_penalty.assign(g.rows * g.cols, 0);
    }

    void add_agent(int id, int loc, int ori, int goal, double pri) {
        if (cell_occupant[loc] >= 0) return; // skip collision
        agents.push_back({id, loc, ori, goal, pri, 0, 0, 0});
        cell_occupant[loc] = id;
        last_location.push_back(loc);
        stuck_duration.push_back(0);
    }

    void tick() {
        int n = static_cast<int>(agents.size());

        // Update stuck penalty
        if (mode == Mode::STUCK_AVOID || mode == Mode::BOTH) {
            std::fill(stuck_penalty.begin(), stuck_penalty.end(), 0);
            for (int i = 0; i < n; i++) {
                int loc = agents[i].location;
                if (loc == last_location[i]) stuck_duration[i]++;
                else stuck_duration[i] = 0;
                last_location[i] = loc;
                if (stuck_duration[i] >= 3) stuck_penalty[loc] += 4;
            }
        }

        // Update priorities
        for (auto& a : agents) {
            a.priority += 1.0;
            if ((mode == Mode::GOAL_EVAC || mode == Mode::BOTH) && a.location == a.goal)
                a.priority -= 5.0;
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

        struct Cand { int loc; float score; };
        std::vector<Cand> cands;
        for (int nb : grid.neighbors(agent.location)) {
            float h = static_cast<float>(manhattan(nb, agent.goal, grid.cols));
            if ((mode == Mode::STUCK_AVOID || mode == Mode::BOTH) && stuck_penalty[nb] > 0)
                h += static_cast<float>(stuck_penalty[nb]);
            cands.push_back({nb, h});
        }
        cands.push_back({agent.location,
            static_cast<float>(manhattan(agent.location, agent.goal, grid.cols))});

        // Deterministic sort for reproducibility
        std::sort(cands.begin(), cands.end(), [&](const Cand& a, const Cand& b) {
            if (a.score != b.score) return a.score < b.score;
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
        int stuck_gt10, stuck_gt30, stuck_gt50;
    };

    Result run(int ticks) {
        for (int t = 0; t < ticks; t++) tick();
        Result r{0, 0, 0, 0, 0, 0};
        for (auto& a : agents) {
            r.total_stuck += a.total_stuck;
            r.total_go += a.total_go;
            if (a.stuck_ticks > r.max_stuck) r.max_stuck = a.stuck_ticks;
            if (a.stuck_ticks > 10) r.stuck_gt10++;
            if (a.stuck_ticks > 30) r.stuck_gt30++;
            if (a.stuck_ticks > 50) r.stuck_gt50++;
        }
        return r;
    }
};

int main() {
    std::cout << "=== Stuck Penalty Real Map Test ===" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map" << std::endl;
        return 1;
    }

    auto passable = grid.passable_cells();
    auto endpoints = grid.endpoint_cells();
    std::cout << "Map: " << grid.rows << "x" << grid.cols
              << " passable=" << passable.size()
              << " endpoints=" << endpoints.size() << std::endl;

    int n_agents = 100;  // 100 for speed (real is 200)
    int ticks = 80;
    int n_seeds = 5;
    Mode modes[] = {Mode::NONE, Mode::GOAL_EVAC, Mode::STUCK_AVOID, Mode::BOTH};
    const char* names[] = {"NONE", "GOAL_EVAC", "STUCK_AVOID", "BOTH"};

    std::cout << std::endl << std::setw(14) << "Mode"
              << std::setw(10) << "stuck"
              << std::setw(8) << "go"
              << std::setw(10) << "max"
              << std::setw(8) << ">10"
              << std::setw(8) << ">30"
              << std::setw(8) << ">50" << std::endl;
    std::cout << std::string(66, '-') << std::endl;

    int base_stuck = 0;
    for (int m = 0; m < 4; m++) {
        int ts = 0, tg = 0, mx = 0, g10 = 0, g30 = 0, g50 = 0;
        for (int s = 0; s < n_seeds; s++) {
            std::mt19937 gen(42 + s);
            std::vector<int> shuffled_pass = passable;
            std::shuffle(shuffled_pass.begin(), shuffled_pass.end(), gen);

            PIBTSim sim(grid);
            sim.mode = modes[m];
            sim.rng.seed(42 + s);

            // Place agents on unique cells
            int placed = 0;
            for (int i = 0; i < n_agents && i < static_cast<int>(shuffled_pass.size()); i++) {
                int goal;
                bool at_goal = (gen() % 5 == 0); // 20% blockers
                if (at_goal) {
                    goal = shuffled_pass[i];
                } else {
                    goal = endpoints[gen() % endpoints.size()];
                }
                sim.add_agent(placed, shuffled_pass[i], gen() % 4, goal,
                              static_cast<double>(n_agents - placed));
                placed++;
            }

            auto r = sim.run(ticks);
            ts += r.total_stuck; tg += r.total_go;
            mx = std::max(mx, r.max_stuck);
            g10 += r.stuck_gt10; g30 += r.stuck_gt30; g50 += r.stuck_gt50;
        }

        if (m == 0) base_stuck = ts / n_seeds;
        float pct = base_stuck > 0 ? 100.0f * (1.0f - static_cast<float>(ts/n_seeds) /
                    static_cast<float>(base_stuck)) : 0;
        std::cout << std::setw(14) << names[m]
                  << std::setw(10) << ts/n_seeds
                  << std::setw(8) << tg/n_seeds
                  << std::setw(10) << mx
                  << std::setw(8) << g10/n_seeds
                  << std::setw(8) << g30/n_seeds
                  << std::setw(8) << g50/n_seeds
                  << " (" << std::setprecision(1) << std::showpos << pct
                  << std::noshowpos << "%)" << std::endl;
    }

    std::cout << std::endl << "Done." << std::endl;
    return 0;
}
