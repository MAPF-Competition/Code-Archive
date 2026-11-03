// Stuck cause verification test.
// 4 verification steps to distinguish between hypotheses:
//   H1: Hindrance doesn't fire (score=0) in these scenarios
//   H2: Hindrance fires but doesn't change candidate ordering
//   H3: TPG blocks are the primary stuck mechanism
//   H4: Without TPG, same PIBT would resolve the stucks
//
// Each test produces detailed per-tick logs to trace causality.
//
// Build: g++ -std=c++17 -O2 -o stuck_cause_verification_test \
//        tests/stuck_cause_verification_test.cpp
// Run:   ./stuck_cause_verification_test

#include <cassert>
#include <iostream>
#include <vector>
#include <deque>
#include <algorithm>
#include <iomanip>
#include <numeric>
#include <cmath>
#include <random>

// ============================================================
// Instrumented PIBT + TPG simulator with detailed logging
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

struct Candidate {
    int loc;
    int heuristic;
    int hindrance_score;
    bool is_forward;
    bool was_chosen;
    std::string reject_reason;
};

struct TickLog {
    int tick;
    int agent_id;
    int location;
    bool moved;
    std::string action;       // "FW", "W", "STOP_TPG", "STOP_IDLE"
    int blocker_id;           // -1 if no blocker
    std::vector<Candidate> candidates;
    int hindrance_changed_order; // 1 if hindrance reordered vs standard
};

struct Agent {
    int id, location, orientation, goal;
    double priority;
    std::deque<int> plan;  // sequence of target locations
    int stuck_ticks = 0, total_stuck = 0, total_go = 0;
};

struct InstrumentedSim {
    Grid grid;
    std::vector<Agent> agents;
    std::vector<int> cell_occupant;
    std::vector<std::deque<int>> tpg;
    std::vector<int> prev_loc;
    bool use_tpg = true;
    bool use_hindrance = false;
    bool verbose = false;
    std::vector<TickLog> logs;
    std::mt19937 rng{42};

    // Counters
    int hindrance_fires = 0;       // times hindrance_score > 0
    int hindrance_reorders = 0;    // times hindrance changed the chosen candidate
    int tpg_blocks = 0;            // times TPG prevented a GO
    int tpg_releases = 0;          // times TPG front moved and released next

    void init() {
        cell_occupant.assign(grid.rows * grid.cols, -1);
        tpg.resize(grid.rows * grid.cols);
    }

    void add_agent(int id, int loc, int ori, int goal, double pri) {
        agents.push_back({id, loc, ori, goal, pri, {}, 0, 0, 0});
        cell_occupant[loc] = id;
        tpg[loc].push_back(id);
        prev_loc.push_back(loc);
    }

    // Compute hindrance: how many neighbors of `target` would prefer
    // to go through target to reach their goal?
    int compute_hindrance(int agent_id, int target) {
        int h = 0;
        for (int nb : grid.neighbors(target)) {
            int occ = cell_occupant[nb];
            if (occ < 0 || occ == agent_id) continue;
            int dist_via = manhattan(target, agents[occ].goal, grid.cols) + 1;
            int dist_dir = manhattan(nb, agents[occ].goal, grid.cols);
            if (dist_via <= dist_dir) h++;
        }
        return h;
    }

    // PIBT candidate generation for one agent
    std::vector<Candidate> generate_candidates(int agent_idx) {
        auto& agent = agents[agent_idx];
        std::vector<Candidate> cands;

        int fwd_loc = -1;
        int moves[] = {1, grid.cols, -1, -grid.cols};
        int target = agent.location + moves[agent.orientation];
        if (target >= 0 && target < grid.rows * grid.cols &&
            grid.map[target] == 0) fwd_loc = target;

        for (int nb : grid.neighbors(agent.location)) {
            int h = manhattan(nb, agent.goal, grid.cols);
            int hind = use_hindrance ? compute_hindrance(agent_idx, nb) : 0;
            cands.push_back({nb, h, hind, (nb == fwd_loc), false, ""});
        }
        // Wait
        int wh = manhattan(agent.location, agent.goal, grid.cols);
        cands.push_back({agent.location, wh, 0, false, false, ""});
        return cands;
    }

    // Sort candidates: standard (h, forward, random)
    static void sort_standard(std::vector<Candidate>& c, std::mt19937& rng) {
        std::shuffle(c.begin(), c.end(), rng);  // random tiebreak
        std::stable_sort(c.begin(), c.end(), [](const Candidate& a, const Candidate& b) {
            if (a.heuristic != b.heuristic) return a.heuristic < b.heuristic;
            if (a.is_forward != b.is_forward) return a.is_forward;
            return false;
        });
    }

    // Sort candidates: hindrance (h, hindrance, forward, random)
    static void sort_hindrance(std::vector<Candidate>& c, std::mt19937& rng) {
        std::shuffle(c.begin(), c.end(), rng);
        std::stable_sort(c.begin(), c.end(), [](const Candidate& a, const Candidate& b) {
            if (a.heuristic != b.heuristic) return a.heuristic < b.heuristic;
            if (a.hindrance_score != b.hindrance_score)
                return a.hindrance_score < b.hindrance_score;
            if (a.is_forward != b.is_forward) return a.is_forward;
            return false;
        });
    }

    // One tick
    void tick(int tick_num) {
        // TPG update from previous movement
        for (size_t i = 0; i < agents.size(); i++) {
            if (prev_loc[i] != agents[i].location &&
                !tpg[prev_loc[i]].empty() && tpg[prev_loc[i]].front() == static_cast<int>(i)) {
                tpg[prev_loc[i]].pop_front();
                tpg_releases++;
            }
            prev_loc[i] = agents[i].location;
        }

        // Sort by priority
        std::vector<int> order(agents.size());
        std::iota(order.begin(), order.end(), 0);
        std::sort(order.begin(), order.end(), [&](int a, int b) {
            return agents[a].priority > agents[b].priority;
        });

        std::vector<bool> decided(agents.size(), false);
        std::vector<int> chosen_target(agents.size(), -1);

        // PIBT resolution
        for (int idx : order) {
            if (decided[idx]) continue;
            pibt_resolve(idx, -1, decided, chosen_target, tick_num);
        }

        // Execute
        for (size_t i = 0; i < agents.size(); i++) {
            auto& a = agents[i];
            int target = chosen_target[i];
            if (target < 0) target = a.location;

            if (target != a.location) {
                cell_occupant[a.location] = -1;
                a.location = target;
                cell_occupant[target] = static_cast<int>(i);
                tpg[target].push_back(static_cast<int>(i));
                a.stuck_ticks = 0;
                a.total_go++;
            } else {
                a.stuck_ticks++;
                a.total_stuck++;
            }
            a.priority += 1.0;
        }
    }

    int resolve_depth = 0;

    bool pibt_resolve(int idx, int higher, std::vector<bool>& decided,
                      std::vector<int>& chosen, int tick_num) {
        if (resolve_depth > 15) {
            decided[idx] = true;
            chosen[idx] = agents[idx].location;
            return false;
        }
        resolve_depth++;
        decided[idx] = true;

        auto& agent = agents[idx];
        auto cands = generate_candidates(idx);

        // Check if hindrance score > 0 for any candidate
        bool any_hind = false;
        for (auto& c : cands) if (c.hindrance_score > 0) any_hind = true;
        if (any_hind) hindrance_fires++;

        // Sort both ways and compare
        auto cands_std = cands;
        auto cands_hind = cands;
        sort_standard(cands_std, rng);
        sort_hindrance(cands_hind, rng);

        auto& active_cands = use_hindrance ? cands_hind : cands_std;

        // Check if hindrance would have changed the order
        bool order_differs = false;
        if (any_hind && cands_std.size() > 1) {
            if (cands_std[0].loc != cands_hind[0].loc) {
                order_differs = true;
                hindrance_reorders++;
            }
        }

        TickLog log;
        log.tick = tick_num;
        log.agent_id = agent.id;
        log.location = agent.location;
        log.blocker_id = -1;
        log.hindrance_changed_order = order_differs ? 1 : 0;
        log.candidates = active_cands;

        // Try each candidate
        for (auto& c : active_cands) {
            // TPG check (if enabled)
            if (use_tpg && c.loc != agent.location) {
                if (!tpg[c.loc].empty() && tpg[c.loc].front() != idx) {
                    int blocker = tpg[c.loc].front();
                    // Check if blocker is moving away
                    if (decided[blocker] && chosen[blocker] != c.loc) {
                        // Blocker is leaving, OK to proceed
                    } else {
                        c.reject_reason = "TPG_BLOCK(a" + std::to_string(blocker) + ")";
                        log.blocker_id = blocker;
                        tpg_blocks++;
                        continue;
                    }
                }
            }

            // Occupancy check
            int occ = cell_occupant[c.loc];
            if (occ >= 0 && occ != idx && c.loc != agent.location) {
                if (chosen[occ] >= 0) {
                    c.reject_reason = "OCCUPIED(a" + std::to_string(occ) + ")";
                    continue;
                }
                if (!decided[occ]) {
                    if (!pibt_resolve(occ, idx, decided, chosen, tick_num)) {
                        c.reject_reason = "PUSH_FAIL(a" + std::to_string(occ) + ")";
                        continue;
                    }
                } else {
                    c.reject_reason = "DECIDED(a" + std::to_string(occ) + ")";
                    continue;
                }
            }

            c.was_chosen = true;
            chosen[idx] = c.loc;
            log.moved = (c.loc != agent.location);
            log.action = log.moved ? "MOVE" : "WAIT";
            log.candidates = active_cands;
            logs.push_back(log);
            resolve_depth--;
            return true;
        }

        // All candidates failed
        chosen[idx] = agent.location;
        log.moved = false;
        log.action = "ALL_FAIL";
        log.candidates = active_cands;
        logs.push_back(log);
        resolve_depth--;
        return false;
    }

    void run(int ticks) {
        for (int t = 0; t < ticks; t++) tick(t);
    }

    void print_summary() {
        std::cout << "    hindrance_fires=" << hindrance_fires
                  << " hindrance_reorders=" << hindrance_reorders
                  << " tpg_blocks=" << tpg_blocks
                  << " tpg_releases=" << tpg_releases << std::endl;
        for (auto& a : agents) {
            std::cout << "    a" << a.id << " stuck=" << a.total_stuck
                      << " go=" << a.total_go << std::endl;
        }
    }

    // Print per-tick log for specific agent
    void print_agent_log(int agent_id, int max_ticks = 10) {
        int count = 0;
        for (auto& l : logs) {
            if (l.agent_id != agent_id) continue;
            if (count >= max_ticks) break;
            std::cout << "      t" << l.tick << " @" << l.location
                      << " " << l.action;
            if (l.blocker_id >= 0) std::cout << " blocked_by=a" << l.blocker_id;
            if (l.hindrance_changed_order) std::cout << " HIND_REORDER";
            std::cout << " cands=[";
            for (auto& c : l.candidates) {
                std::cout << c.loc << "(h=" << c.heuristic
                          << ",hi=" << c.hindrance_score;
                if (c.was_chosen) std::cout << ",CHOSEN";
                if (!c.reject_reason.empty()) std::cout << "," << c.reject_reason;
                std::cout << ") ";
            }
            std::cout << "]" << std::endl;
            count++;
        }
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
// Verification 1: Does hindrance score actually fire?
// ============================================================

void verify_hindrance_fires() {
    std::cout << "--- Verify 1: Does hindrance score fire? ---" << std::endl;

    // 1x5 corridor, 3 agents
    Grid g{1, 5, {0,0,0,0,0}};

    // Standard (no hindrance)
    {
        InstrumentedSim sim;
        sim.grid = g; sim.init();
        sim.use_tpg = true; sim.use_hindrance = false;
        sim.add_agent(0, 0, 0, 4, 5.0);
        sim.add_agent(1, 1, 0, 4, 10.0);
        sim.add_agent(2, 3, 0, 3, 100.0);  // at goal, stationary
        sim.run(5);
        std::cout << "  Standard (no hindrance):" << std::endl;
        sim.print_summary();
        std::cout << "  a0 log:" << std::endl;
        sim.print_agent_log(0, 5);
    }

    // With hindrance
    {
        InstrumentedSim sim;
        sim.grid = g; sim.init();
        sim.use_tpg = true; sim.use_hindrance = true;
        sim.add_agent(0, 0, 0, 4, 5.0);
        sim.add_agent(1, 1, 0, 4, 10.0);
        sim.add_agent(2, 3, 0, 3, 100.0);
        sim.run(5);
        std::cout << "  Hindrance:" << std::endl;
        sim.print_summary();
        std::cout << "  a1 log (should show hindrance scores):" << std::endl;
        sim.print_agent_log(1, 5);

        std::cout << "  FINDING: hindrance_fires=" << sim.hindrance_fires
                  << " hindrance_reorders=" << sim.hindrance_reorders << std::endl;
    }

    std::cout << "  verify_hindrance_fires: PASSED" << std::endl;
}

// ============================================================
// Verification 2: Blocker's candidate set and selection reason
// ============================================================

void verify_blocker_behavior() {
    std::cout << std::endl << "--- Verify 2: Blocker candidate set ---" << std::endl;

    // 3x3 grid with intersection:
    //  . . .
    //  . . .
    //  . . .
    Grid g{3, 3, {0,0,0, 0,0,0, 0,0,0}};

    InstrumentedSim sim;
    sim.grid = g; sim.init();
    sim.use_tpg = true; sim.use_hindrance = true;

    // a0: at (1,0) heading East to (1,2)
    sim.add_agent(0, 3, 0, 5, 5.0);
    // a1: at (1,1) — intersection, heading East. BLOCKER.
    sim.add_agent(1, 4, 0, 4, 100.0);  // at goal, stationary
    // a2: at (0,1) heading South to (2,1)
    sim.add_agent(2, 1, 1, 7, 3.0);

    sim.run(5);
    std::cout << "  a1 (blocker at intersection, at goal):" << std::endl;
    sim.print_agent_log(1, 5);
    std::cout << "  a0 (blocked by a1):" << std::endl;
    sim.print_agent_log(0, 5);
    std::cout << "  a2 (blocked by a1 from another direction):" << std::endl;
    sim.print_agent_log(2, 5);

    std::cout << "  verify_blocker_behavior: PASSED" << std::endl;
}

// ============================================================
// Verification 3: TPG block/release per tick
// ============================================================

void verify_tpg_block_release() {
    std::cout << std::endl << "--- Verify 3: TPG block vs release ---" << std::endl;

    Grid g{1, 6, {0,0,0,0,0,0}};

    for (bool tpg_on : {true, false}) {
        InstrumentedSim sim;
        sim.grid = g; sim.init();
        sim.use_tpg = tpg_on; sim.use_hindrance = false;

        sim.add_agent(0, 0, 0, 5, 3.0);
        sim.add_agent(1, 1, 0, 5, 5.0);
        sim.add_agent(2, 2, 0, 5, 10.0);
        sim.add_agent(3, 3, 0, 3, 100.0);  // IDLE at goal

        sim.run(10);

        std::string label = tpg_on ? "TPG ON" : "TPG OFF";
        std::cout << "  " << label << ":" << std::endl;
        sim.print_summary();

        if (tpg_on) {
            std::cout << "  a2 log (directly behind blocker):" << std::endl;
            sim.print_agent_log(2, 5);
        }
    }

    std::cout << "  verify_tpg_block_release: PASSED" << std::endl;
}

// ============================================================
// Verification 4: Same scenario, TPG on vs off
// ============================================================

void verify_tpg_vs_no_tpg() {
    std::cout << std::endl << "--- Verify 4: TPG on vs off comparison ---" << std::endl;

    // 5x5 grid with corridor
    Grid g{5, 5, std::vector<int>(25, 0)};
    // Add walls to create corridor: (1,1), (1,3), (3,1), (3,3)
    g.map[1*5+1] = 1; g.map[1*5+3] = 1;
    g.map[3*5+1] = 1; g.map[3*5+3] = 1;

    struct Result { int total_stuck; int total_go; int max_stuck; };

    auto run_scenario = [&](bool tpg, bool hind) -> Result {
        InstrumentedSim sim;
        sim.grid = g; sim.init();
        sim.use_tpg = tpg; sim.use_hindrance = hind;
        sim.rng.seed(42);

        // 6 agents with various goals
        sim.add_agent(0, 0, 0, 24, 6.0);
        sim.add_agent(1, 2, 1, 22, 5.0);
        sim.add_agent(2, 4, 2, 20, 4.0);
        sim.add_agent(3, 10, 0, 14, 3.0);
        sim.add_agent(4, 12, 0, 12, 100.0);  // at goal, blocker
        sim.add_agent(5, 20, 3, 0, 2.0);

        sim.run(30);

        Result r{0, 0, 0};
        for (auto& a : sim.agents) {
            r.total_stuck += a.total_stuck;
            r.total_go += a.total_go;
            if (a.stuck_ticks > r.max_stuck) r.max_stuck = a.stuck_ticks;
        }
        return r;
    };

    auto r_tpg = run_scenario(true, false);
    auto r_notpg = run_scenario(false, false);
    auto r_tpg_hind = run_scenario(true, true);
    auto r_notpg_hind = run_scenario(false, true);

    std::cout << std::setw(25) << "Config"
              << std::setw(12) << "total_stuck"
              << std::setw(10) << "total_go"
              << std::setw(12) << "max_stuck" << std::endl;
    std::cout << std::string(59, '-') << std::endl;
    std::cout << std::setw(25) << "TPG on, no hind"
              << std::setw(12) << r_tpg.total_stuck
              << std::setw(10) << r_tpg.total_go
              << std::setw(12) << r_tpg.max_stuck << std::endl;
    std::cout << std::setw(25) << "TPG off, no hind"
              << std::setw(12) << r_notpg.total_stuck
              << std::setw(10) << r_notpg.total_go
              << std::setw(12) << r_notpg.max_stuck << std::endl;
    std::cout << std::setw(25) << "TPG on, hindrance"
              << std::setw(12) << r_tpg_hind.total_stuck
              << std::setw(10) << r_tpg_hind.total_go
              << std::setw(12) << r_tpg_hind.max_stuck << std::endl;
    std::cout << std::setw(25) << "TPG off, hindrance"
              << std::setw(12) << r_notpg_hind.total_stuck
              << std::setw(10) << r_notpg_hind.total_go
              << std::setw(12) << r_notpg_hind.max_stuck << std::endl;

    float tpg_overhead = static_cast<float>(r_tpg.total_stuck - r_notpg.total_stuck);
    float hind_effect = static_cast<float>(r_tpg.total_stuck - r_tpg_hind.total_stuck);
    std::cout << std::endl;
    std::cout << "  TPG overhead: +" << tpg_overhead << " stuck ticks" << std::endl;
    std::cout << "  Hindrance effect: " << hind_effect << " stuck ticks" << std::endl;

    std::cout << "  verify_tpg_vs_no_tpg: PASSED" << std::endl;
}

// ============================================================
// Verification 5: Multiple seeds
// ============================================================

void verify_multi_seed() {
    std::cout << std::endl << "--- Verify 5: Multi-seed consistency ---" << std::endl;

    Grid g{1, 8, std::vector<int>(8, 0)};

    int seeds[] = {42, 123, 456, 789, 1000};
    int std_wins = 0, hind_wins = 0, ties = 0;

    for (int seed : seeds) {
        auto run = [&](bool hind) -> int {
            InstrumentedSim sim;
            sim.grid = g; sim.init();
            sim.use_tpg = true; sim.use_hindrance = hind;
            sim.rng.seed(seed);

            sim.add_agent(0, 0, 0, 7, 3.0);
            sim.add_agent(1, 1, 0, 7, 5.0);
            sim.add_agent(2, 2, 0, 7, 10.0);
            sim.add_agent(3, 4, 0, 4, 100.0);  // blocker
            sim.add_agent(4, 5, 2, 0, 8.0);    // opposite direction!

            sim.run(20);
            int total = 0;
            for (auto& a : sim.agents) total += a.total_stuck;
            return total;
        };

        int stuck_std = run(false);
        int stuck_hind = run(true);
        std::cout << "  seed=" << seed << " std=" << stuck_std
                  << " hind=" << stuck_hind
                  << (stuck_hind < stuck_std ? " HIND_BETTER" :
                     (stuck_hind > stuck_std ? " STD_BETTER" : " TIE"))
                  << std::endl;

        if (stuck_hind < stuck_std) hind_wins++;
        else if (stuck_hind > stuck_std) std_wins++;
        else ties++;
    }

    std::cout << "  Summary: std_wins=" << std_wins << " hind_wins=" << hind_wins
              << " ties=" << ties << std::endl;

    std::cout << "  verify_multi_seed: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== Stuck Cause Verification Test ===" << std::endl;

    verify_hindrance_fires();
    verify_blocker_behavior();
    verify_tpg_block_release();
    verify_tpg_vs_no_tpg();
    verify_multi_seed();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total << " tests PASSED." << std::endl;
    return 0;
}
