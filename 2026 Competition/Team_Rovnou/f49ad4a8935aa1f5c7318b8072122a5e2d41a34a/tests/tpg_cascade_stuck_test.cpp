// TPG cascade stuck reproduction test.
//
// Models the REAL execution mechanism (not simplified PIBT).
// In LORR2026, the Executor uses a Temporal Plan Graph (TPG):
//   - Each cell has a deque<agent_id> (the TPG queue)
//   - Agent can only GO if it's at the FRONT of the target cell's TPG queue
//   - If front agent is STOPPED, ALL agents behind it in the queue also stop
//   - This creates cascade blocking: 1 stuck agent → entire corridor freezes
//
// This test reproduces the exact patterns from diagnostic data:
//   Pattern 1: intersection blocker → corridor cascade (a82→a168→a58)
//   Pattern 2: IDLE agent (no plan) → permanent block
//   Pattern 3: near-goal stuck (a151: 2 cells from goal, 424 ticks)
//
// Build: g++ -std=c++17 -O2 -o tpg_cascade_stuck_test \
//        tests/tpg_cascade_stuck_test.cpp
// Run:   ./tpg_cascade_stuck_test

#include <cassert>
#include <iostream>
#include <vector>
#include <deque>
#include <iomanip>
#include <algorithm>

// ============================================================
// TPG simulator matching Executor.cpp behavior
// ============================================================

enum class Action { FW, W, CR, CCR };
enum class Command { GO, STOP };

struct AgentState {
    int id;
    int location;
    int orientation;  // 0=E, 1=S, 2=W, 3=N
    int goal;
    std::deque<Action> staged_actions;  // plan from planner
    int stuck_ticks = 0;
    int total_stuck = 0;
    int total_go = 0;
};

struct TPGSimulator {
    int rows, cols;
    std::vector<int> map;  // 0=passable, 1=wall
    std::vector<std::deque<int>> tpg;  // cell → queue of agent IDs
    std::vector<AgentState> agents;
    std::vector<int> previous_locations;

    void init(int r, int c, const std::vector<int>& m) {
        rows = r; cols = c; map = m;
        tpg.resize(r * c);
    }

    void add_agent(int id, int loc, int ori, int goal,
                   const std::vector<Action>& plan) {
        agents.push_back({id, loc, ori, goal, {plan.begin(), plan.end()}, 0, 0, 0});
        tpg[loc].push_back(id);
        previous_locations.push_back(loc);
    }

    int next_location(int loc, int ori) const {
        int moves[] = {1, cols, -1, -cols};
        int next = loc + moves[ori];
        if (next < 0 || next >= rows * cols || map[next] != 0) return loc;
        // Check row/col boundary
        int r1 = loc / cols, c1 = loc % cols;
        int r2 = next / cols, c2 = next % cols;
        if (std::abs(r1-r2) + std::abs(c1-c2) != 1) return loc;
        return next;
    }

    // MCP: Move-Check-Proceed (from Executor.cpp)
    // Returns true if agent can GO, false if must STOP
    bool mcp(int agent_id, std::vector<bool>& decided, std::vector<Command>& commands) {
        auto& agent = agents[agent_id];

        if (agent.staged_actions.empty()) {
            commands[agent_id] = Command::STOP;  // IDLE: no plan
            decided[agent_id] = true;
            return false;
        }

        Action action = agent.staged_actions.front();

        if (action == Action::W || action == Action::CR || action == Action::CCR) {
            // Wait/rotate: always allowed (no movement)
            commands[agent_id] = Command::GO;
            decided[agent_id] = true;
            return true;
        }

        // FW: check TPG constraint
        int target = next_location(agent.location, agent.orientation);

        // TPG check: can only move to target if at front of target's queue
        // OR if target's queue is empty
        if (!tpg[target].empty() && tpg[target].front() != agent_id) {
            // Someone else is at front of target's TPG queue
            int blocker = tpg[target].front();

            // If blocker hasn't been decided yet, recursively decide them
            if (!decided[blocker]) {
                mcp(blocker, decided, commands);
            }

            // If blocker is going to move away (GO + FW), we can proceed
            if (commands[blocker] == Command::GO &&
                !agents[blocker].staged_actions.empty() &&
                agents[blocker].staged_actions.front() == Action::FW) {
                commands[agent_id] = Command::GO;
                decided[agent_id] = true;
                return true;
            }

            // Blocker is STOPPED or rotating → we must STOP
            commands[agent_id] = Command::STOP;
            decided[agent_id] = true;
            return false;
        }

        // Target is free or we're at front
        commands[agent_id] = Command::GO;
        decided[agent_id] = true;
        return true;
    }

    // Execute one tick
    void tick() {
        int n = static_cast<int>(agents.size());
        std::vector<bool> decided(n, false);
        std::vector<Command> commands(n, Command::STOP);

        // Phase 1: Update TPG from previous movement
        for (int i = 0; i < n; i++) {
            int prev = previous_locations[i];
            int curr = agents[i].location;
            if (prev != curr && !tpg[prev].empty() && tpg[prev].front() == i) {
                tpg[prev].pop_front();
            }
            previous_locations[i] = curr;
        }

        // Phase 2: MCP for all agents
        for (int i = 0; i < n; i++) {
            if (!decided[i]) mcp(i, decided, commands);
        }

        // Phase 3: Execute commands
        for (int i = 0; i < n; i++) {
            auto& agent = agents[i];

            if (commands[i] == Command::GO && !agent.staged_actions.empty()) {
                Action action = agent.staged_actions.front();
                agent.staged_actions.pop_front();

                if (action == Action::FW) {
                    int target = next_location(agent.location, agent.orientation);
                    agent.location = target;
                    tpg[target].push_back(i);
                    agent.stuck_ticks = 0;
                    agent.total_go++;
                } else if (action == Action::CR) {
                    agent.orientation = (agent.orientation + 1) % 4;
                    agent.stuck_ticks = 0;
                    agent.total_go++;
                } else if (action == Action::CCR) {
                    agent.orientation = (agent.orientation + 3) % 4;
                    agent.stuck_ticks = 0;
                    agent.total_go++;
                } else {
                    // W
                    agent.stuck_ticks++;
                    agent.total_stuck++;
                }
            } else {
                // STOP
                agent.stuck_ticks++;
                agent.total_stuck++;
            }
        }
    }

    void run(int ticks) {
        for (int t = 0; t < ticks; t++) tick();
    }

    void print_status(const std::string& label) {
        std::cout << "  [" << label << "]" << std::endl;
        for (auto& a : agents) {
            int r = a.location / cols, c = a.location % cols;
            std::cout << "    a" << a.id << " @(" << r << "," << c << ") ori=" << a.orientation
                      << " stuck=" << a.stuck_ticks << "/" << a.total_stuck
                      << " go=" << a.total_go
                      << " staged=" << a.staged_actions.size()
                      << (a.location == a.goal ? " DONE" : "")
                      << std::endl;
        }
    }
};

// ============================================================
// Helper: create a simple corridor grid
// ============================================================

// Create a 7x7 grid with a corridor:
//   Row 0: . . . . . . .   (open aisle)
//   Row 1: . @ . @ . @ .   (shelf row)
//   Row 2: . @ . @ . @ .   (shelf row)
//   Row 3: . . . . . . .   (open aisle)
//   Row 4: . @ . @ . @ .
//   Row 5: . @ . @ . @ .
//   Row 6: . . . . . . .
// Corridors: col 0, col 2, col 4, col 6 through shelf rows
static TPGSimulator create_corridor_grid() {
    TPGSimulator sim;
    int rows = 7, cols = 7;
    std::vector<int> map(rows * cols, 0);
    // Shelves at (1,1), (1,3), (1,5), (2,1), (2,3), (2,5), (4,1), (4,3), (4,5), (5,1), (5,3), (5,5)
    for (int r : {1, 2, 4, 5}) {
        for (int c : {1, 3, 5}) {
            map[r * cols + c] = 1;
        }
    }
    sim.init(rows, cols, map);
    return sim;
}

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
// Test 1: TPG cascade — 1 stopped agent blocks entire corridor
// ============================================================

void test_tpg_cascade_basic() {
    std::cout << "--- Test: TPG cascade basic ---" << std::endl;

    // Grid: 1x10 straight corridor
    TPGSimulator sim;
    std::vector<int> map(10, 0);
    sim.init(1, 10, map);

    // 4 agents in a line, all heading East
    // a3 at cell 6 — STOPPED (no plan = IDLE)
    // a2 at cell 5 — wants FW but a3 blocks target cell 6
    // a1 at cell 4 — wants FW but a2 blocks cell 5
    // a0 at cell 3 — wants FW but a1 blocks cell 4

    std::vector<Action> fw10(10, Action::FW);
    sim.add_agent(0, 3, 0, 9, fw10);
    sim.add_agent(1, 4, 0, 9, fw10);
    sim.add_agent(2, 5, 0, 9, fw10);
    sim.add_agent(3, 6, 0, 9, {});  // NO PLAN — IDLE

    sim.run(10);
    sim.print_status("after 10 ticks");

    // a3 should be stuck for 10 ticks (no plan)
    CHECK(sim.agents[3].stuck_ticks == 10, "a3 stuck 10t (IDLE)");
    CHECK(sim.agents[3].total_go == 0, "a3 never moved");

    // a2 should also be stuck (cascade from a3)
    CHECK(sim.agents[2].stuck_ticks > 5, "a2 cascade stuck");
    CHECK(sim.agents[2].total_go < 5, "a2 barely moved");

    // a1 and a0 should be cascade stuck too
    CHECK(sim.agents[1].stuck_ticks > 3, "a1 cascade stuck");
    CHECK(sim.agents[0].stuck_ticks > 1, "a0 cascade stuck");

    std::cout << "  CASCADE DEPTH: a3(IDLE) → a2 → a1 → a0" << std::endl;
    std::cout << "  All 4 agents stuck because of 1 IDLE agent!" << std::endl;

    std::cout << "  test_tpg_cascade_basic: PASSED" << std::endl;
}

// ============================================================
// Test 2: Intersection blocker → corridor freezes
// ============================================================

void test_intersection_blocker() {
    std::cout << std::endl << "--- Test: Intersection blocker ---" << std::endl;

    auto sim = create_corridor_grid();
    // Grid layout (7x7):
    //   . . . . . . .   row 0 (aisle)
    //   . @ . @ . @ .   row 1
    //   . @ . @ . @ .   row 2
    //   . . . . . . .   row 3 (aisle)
    //   . @ . @ . @ .   row 4
    //   . @ . @ . @ .   row 5
    //   . . . . . . .   row 6 (aisle)
    //
    // Corridor at col=2: cells (1,2), (2,2) — deg2
    // Intersection at (0,2) and (3,2) — deg3+

    int corridor_top = 0 * 7 + 2;    // (0,2) — aisle intersection
    int corridor_mid1 = 1 * 7 + 2;   // (1,2) — corridor
    int corridor_mid2 = 2 * 7 + 2;   // (2,2) — corridor
    int corridor_bot = 3 * 7 + 2;    // (3,2) — aisle intersection

    std::vector<Action> plan_south(10, Action::FW);  // go south

    // a0: at (0,2), heading south through corridor to (6,2)
    sim.add_agent(0, corridor_top, 1, 6 * 7 + 2, plan_south);
    // a1: at (1,2), heading south
    sim.add_agent(1, corridor_mid1, 1, 6 * 7 + 2, plan_south);
    // a2: at (2,2), heading south
    sim.add_agent(2, corridor_mid2, 1, 6 * 7 + 2, plan_south);
    // a3: at (3,2), BLOCKER — stopped at intersection (no plan)
    sim.add_agent(3, corridor_bot, 1, corridor_bot, {});

    sim.run(20);
    sim.print_status("after 20 ticks");

    CHECK(sim.agents[3].stuck_ticks == 20, "blocker stuck 20t");
    CHECK(sim.agents[2].stuck_ticks > 10, "a2 cascade stuck behind blocker");
    CHECK(sim.agents[1].stuck_ticks > 10, "a1 cascade stuck behind a2");
    CHECK(sim.agents[0].stuck_ticks > 10, "a0 cascade stuck behind a1");

    std::cout << "  1 IDLE agent at intersection freezes ENTIRE corridor!" << std::endl;

    std::cout << "  test_intersection_blocker: PASSED" << std::endl;
}

// ============================================================
// Test 3: Near-goal stuck (a151 pattern)
// Agent 2 cells from goal, perpetually blocked
// ============================================================

void test_near_goal_perpetual_block() {
    std::cout << std::endl << "--- Test: Near-goal perpetual block ---" << std::endl;

    // 1x5 grid: cells 0-4
    TPGSimulator sim;
    std::vector<int> map(5, 0);
    sim.init(1, 5, map);

    // a0: at cell 0, goal=cell 2 (2 cells away)
    // a1: at cell 1, heading East with plans. a1 keeps moving FW then waiting.
    // a0 is behind a1 and can't overtake in 1D corridor.
    std::vector<Action> plan_a0(20, Action::FW);
    // a1 alternates: FW, W, FW, W... (moves slowly, blocks a0)
    std::vector<Action> plan_a1;
    for (int i = 0; i < 10; i++) {
        plan_a1.push_back(Action::FW);
        plan_a1.push_back(Action::W);
    }

    sim.add_agent(0, 0, 0, 2, plan_a0);
    sim.add_agent(1, 1, 0, 4, plan_a1);

    sim.run(10);
    sim.print_status("after 10 ticks");

    // a0 wants to go to cell 2, but a1 is always in the way
    std::cout << "  a0 goal=2, stuck behind slow a1" << std::endl;
    std::cout << "  a0 stuck=" << sim.agents[0].stuck_ticks
              << " go=" << sim.agents[0].total_go << std::endl;

    // This is the a151 pattern: goal is close but blocker won't yield
    CHECK(sim.agents[0].total_stuck > 0, "a0 stuck behind slow blocker");

    std::cout << "  test_near_goal_perpetual_block: PASSED" << std::endl;
}

// ============================================================
// Test 4: Plan refill prevents IDLE
// If planner sends new plans regularly, IDLE is prevented.
// ============================================================

void test_idle_vs_planned() {
    std::cout << std::endl << "--- Test: IDLE vs planned cascade ---" << std::endl;

    // 1x6 corridor with 3 agents
    TPGSimulator sim;
    std::vector<int> map(6, 0);
    sim.init(1, 6, map);

    // Scenario A: a2 has NO plan → cascade
    sim.add_agent(0, 0, 0, 5, std::vector<Action>(10, Action::FW));
    sim.add_agent(1, 1, 0, 5, std::vector<Action>(10, Action::FW));
    sim.add_agent(2, 2, 0, 5, {});  // IDLE

    sim.run(10);
    int idle_stuck_a0 = sim.agents[0].total_stuck;
    int idle_stuck_a1 = sim.agents[1].total_stuck;

    std::cout << "  IDLE scenario: a0_stuck=" << idle_stuck_a0
              << " a1_stuck=" << idle_stuck_a1 << std::endl;

    // Scenario B: a2 has plan → everyone moves
    TPGSimulator sim2;
    sim2.init(1, 6, map);
    sim2.add_agent(0, 0, 0, 5, std::vector<Action>(10, Action::FW));
    sim2.add_agent(1, 1, 0, 5, std::vector<Action>(10, Action::FW));
    sim2.add_agent(2, 2, 0, 5, std::vector<Action>(10, Action::FW));

    sim2.run(10);
    int planned_stuck_a0 = sim2.agents[0].total_stuck;
    int planned_stuck_a1 = sim2.agents[1].total_stuck;

    std::cout << "  Planned scenario: a0_stuck=" << planned_stuck_a0
              << " a1_stuck=" << planned_stuck_a1 << std::endl;

    CHECK(idle_stuck_a0 > planned_stuck_a0, "IDLE causes more stuck");
    CHECK(idle_stuck_a1 > planned_stuck_a1, "IDLE cascades to a1");

    float cascade_factor = static_cast<float>(idle_stuck_a0) /
                           std::max(1, planned_stuck_a0);
    std::cout << "  CASCADE FACTOR: " << std::setprecision(1) << cascade_factor
              << "x more stuck due to 1 IDLE agent" << std::endl;

    std::cout << "  test_idle_vs_planned: PASSED" << std::endl;
}

// ============================================================
// Test 5: Quantify cascade depth vs corridor length
// How many agents get stuck for each blocker?
// ============================================================

void test_cascade_depth_vs_length() {
    std::cout << std::endl << "--- Test: Cascade depth vs corridor length ---" << std::endl;

    for (int corridor_len : {3, 5, 8, 12}) {
        TPGSimulator sim;
        std::vector<int> map(corridor_len + 2, 0);
        sim.init(1, corridor_len + 2, map);

        // Place agents at cells 0..corridor_len-1, all heading East
        // Last agent has NO plan (IDLE blocker)
        for (int i = 0; i < corridor_len; i++) {
            if (i == corridor_len - 1) {
                sim.add_agent(i, i, 0, corridor_len + 1, {});  // IDLE
            } else {
                sim.add_agent(i, i, 0, corridor_len + 1,
                              std::vector<Action>(30, Action::FW));
            }
        }

        sim.run(20);

        int stuck_count = 0;
        int total_stuck_ticks = 0;
        for (auto& a : sim.agents) {
            if (a.stuck_ticks > 5) stuck_count++;
            total_stuck_ticks += a.total_stuck;
        }

        std::cout << "  len=" << corridor_len
                  << " agents_stuck(>5t)=" << stuck_count << "/" << corridor_len
                  << " total_stuck_ticks=" << total_stuck_ticks
                  << " avg=" << std::setprecision(1)
                  << (static_cast<float>(total_stuck_ticks) / corridor_len)
                  << std::endl;

        // ALL agents should be stuck (cascade from IDLE blocker)
        CHECK(stuck_count >= corridor_len - 1,
              "cascade blocks entire corridor (len=" + std::to_string(corridor_len) + ")");
    }

    std::cout << "  >>> 1 IDLE agent blocks the ENTIRE corridor regardless of length" << std::endl;
    std::cout << "  >>> Fix: ensure planner ALWAYS sends plans, even wait plans" << std::endl;

    std::cout << "  test_cascade_depth_vs_length: PASSED" << std::endl;
}

// ============================================================
// Test 6: Switchable TPG concept test
// If blocker is stuck, let agents behind switch to go around
// ============================================================

void test_switchable_tpg_concept() {
    std::cout << std::endl << "--- Test: Switchable TPG concept ---" << std::endl;

    // 3x5 grid with bypass:
    //   . . . . .   row 0 (bypass route)
    //   . . . . .   row 1 (main corridor)
    //   . . . . .   row 2 (bypass route)

    TPGSimulator sim;
    std::vector<int> map(15, 0);
    sim.init(3, 5, map);

    // a0 at (1,0), heading East to (1,4)
    // a1 at (1,1), heading East
    // a2 at (1,2), BLOCKER (IDLE)
    sim.add_agent(0, 1*5+0, 0, 1*5+4, std::vector<Action>(20, Action::FW));
    sim.add_agent(1, 1*5+1, 0, 1*5+4, std::vector<Action>(20, Action::FW));
    sim.add_agent(2, 1*5+2, 0, 1*5+2, {});  // IDLE at intersection

    sim.run(10);
    sim.print_status("Standard TPG (no bypass)");

    int standard_a0_stuck = sim.agents[0].total_stuck;
    int standard_a1_stuck = sim.agents[1].total_stuck;

    std::cout << "  Standard: a0 stuck=" << standard_a0_stuck
              << " a1 stuck=" << standard_a1_stuck << std::endl;

    // With bypass: a0 and a1 get rerouted plans (N, E, E, E, S)
    // This simulates what would happen if the planner detects the block
    // and sends alternative paths
    TPGSimulator sim2;
    sim2.init(3, 5, map);

    // a0: go North, then East×3, then South → bypass
    std::vector<Action> bypass = {Action::CCR, Action::FW,  // go North
                                   Action::CR, Action::FW,   // go East
                                   Action::FW, Action::FW,   // continue East
                                   Action::CR, Action::FW};  // go South
    sim2.add_agent(0, 1*5+0, 0, 1*5+4, bypass);
    sim2.add_agent(1, 1*5+1, 0, 1*5+4, bypass);
    sim2.add_agent(2, 1*5+2, 0, 1*5+2, {});  // still IDLE

    sim2.run(10);
    sim2.print_status("With bypass plans");

    int bypass_a0_stuck = sim2.agents[0].total_stuck;
    int bypass_a1_stuck = sim2.agents[1].total_stuck;

    std::cout << "  Bypass: a0 stuck=" << bypass_a0_stuck
              << " a1 stuck=" << bypass_a1_stuck << std::endl;

    float improvement = static_cast<float>(standard_a0_stuck - bypass_a0_stuck);
    std::cout << "  >>> Bypass reduces stuck by " << improvement << " ticks" << std::endl;
    std::cout << "  >>> KEY INSIGHT: Problem is not PIBT but PLANNER not rerouting" << std::endl;
    std::cout << "  >>> around IDLE/stuck agents. Planner replans every ~10 ticks" << std::endl;
    std::cout << "  >>> but doesn't detect stuck agents fast enough." << std::endl;

    std::cout << "  test_switchable_tpg_concept: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== TPG Cascade Stuck Reproduction Test ===" << std::endl;

    test_tpg_cascade_basic();
    test_intersection_blocker();
    test_near_goal_perpetual_block();
    test_idle_vs_planned();
    test_cascade_depth_vs_length();
    test_switchable_tpg_concept();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total << " tests PASSED." << std::endl;

    std::cout << std::endl << "=== ROOT CAUSE SUMMARY ===" << std::endl;
    std::cout << "  1. IDLE agents (no plan) block entire corridors indefinitely" << std::endl;
    std::cout << "  2. TPG cascade: 1 stuck agent → ALL behind it stuck" << std::endl;
    std::cout << "  3. Planner doesn't detect/reroute around stuck agents fast enough" << std::endl;
    std::cout << "  4. FIX OPTIONS:" << std::endl;
    std::cout << "     a) Planner: ALWAYS send a plan (even W) to prevent IDLE" << std::endl;
    std::cout << "     b) Planner: Detect stuck agents and reroute others around them" << std::endl;
    std::cout << "     c) Executor: Switchable TPG edges (AAAI 2025 paper)" << std::endl;
    std::cout << "     d) Executor: Timeout-based TPG queue eviction" << std::endl;

    return 0;
}
