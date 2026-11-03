// Unit test for delay-aware (loc,ori) LaCAM: frozen (delayed / non-pushable)
// agents (src/dp_fork/lacam_search.h + lacam_node.h + lacam_pibt.h).
//
// The 2026 axis is stochastic delays: a delayed agent cannot execute its
// action and holds its exact (loc,ori). The core must (1) never plan a frozen
// agent to move, even toward its goal, and (2) route the other agents AROUND
// it (priority inheritance must not push a frozen body). These are correctness
// invariants -- a frozen agent that "moves" in the plan is an invalid action.
//
// Framework-independent: `g++ -std=c++17 -O2 tests/lacam_delay_test.cpp`.
#include <cassert>
#include <iostream>
#include <set>
#include <vector>

#include "../src/dp_fork/lacam_search.h"

using namespace DPFork::Lacam;

namespace {

bool legal_transition(const Grid& g, const State& a, const State& b) {
    if (a == b) return true;
    if (a.loc == b.loc &&
        (b.ori == rotate_cw(a.ori) || b.ori == rotate_ccw(a.ori)))
        return true;
    if (b.ori == a.ori && b.loc == g.forward_cell(a.loc, a.ori)) return true;
    return false;
}

bool transitions_and_collisions_ok(const Grid& g, const Config& starts,
                                   const Solution& sol) {
    if (sol.empty()) return false;
    const int N = static_cast<int>(starts.size());
    for (int i = 0; i < N; ++i)
        if (sol.front()[i] != starts[i]) return false;
    for (size_t t = 1; t < sol.size(); ++t) {
        std::set<int> cells;
        for (int i = 0; i < N; ++i) {
            if (!legal_transition(g, sol[t - 1][i], sol[t][i])) return false;
            if (!cells.insert(sol[t][i].loc).second) return false;
        }
        for (int i = 0; i < N; ++i)
            for (int j = i + 1; j < N; ++j)
                if (sol[t - 1][i].loc == sol[t][j].loc &&
                    sol[t - 1][j].loc == sol[t][i].loc &&
                    sol[t - 1][i].loc != sol[t][i].loc)
                    return false;
    }
    return true;
}

// A frozen agent must hold its EXACT (loc,ori) in every configuration.
bool agent_never_moves(const Solution& sol, int i, const State& s0) {
    for (const auto& C : sol)
        if (C[i] != s0) return false;
    return true;
}

void test_frozen_stays_put_even_with_far_goal() {
    // 5x5 open. Agent 0 is frozen but its goal is the opposite corner: it must
    // NOT move toward it. Agent 1 is free and reaches its goal.
    Grid g = Grid::open(5, 5);
    Config starts = {State{12, 0}, State{0, 0}};  // agent0 center, agent1 corner
    std::vector<int> goals = {24, 24};            // both "want" the far corner
    std::vector<uint8_t> frozen = {1, 0};         // agent0 frozen
    LacamSearch s(g, goals, /*seed=*/4, /*pcfg=*/{}, frozen);
    auto r = s.solve_windowed(starts, /*window=*/10, /*max=*/500000);
    assert(!r.plan.empty());
    assert(transitions_and_collisions_ok(g, starts, r.plan));
    assert(agent_never_moves(r.plan, 0, starts[0]));  // frozen never moves
    std::cout << "  frozen agent holds (loc,ori) despite a far goal: OK\n";
}

void test_free_agent_detours_around_frozen() {
    // 2x3 open grid (rows=2, cols=3): row0 = 0,1,2 ; row1 = 3,4,5.
    // Frozen agent F sits at cell 1, blocking the direct row-0 path. Mover M
    // must detour through row 1 to reach cell 2.
    Grid g = Grid::open(2, 3);
    Config starts = {State{0, 0}, State{1, 0}};  // M at 0 facing East, F at 1
    std::vector<int> goals = {2, 1};             // M->2 ; F stays at 1
    std::vector<uint8_t> frozen = {0, 1};        // agent1 (F) frozen
    LacamSearch s(g, goals, /*seed=*/9, /*pcfg=*/{}, frozen);
    auto r = s.solve_windowed(starts, /*window=*/12, /*max=*/2000000);
    assert(!r.plan.empty());
    assert(transitions_and_collisions_ok(g, starts, r.plan));
    assert(agent_never_moves(r.plan, 1, starts[1]));     // F never moves
    assert(r.plan.back()[0].loc == 2);                   // M reached its goal
    // M must have used row 1 (cells 3,4,5) at some point -- it detoured.
    bool used_row1 = false;
    for (const auto& C : r.plan)
        if (C[0].loc >= 3) used_row1 = true;
    assert(used_row1);
    std::cout << "  free agent detours around a frozen body to its goal: OK\n";
}

void test_corridor_frozen_blocks_then_holds() {
    // 1x4 corridor (cells 0,1,2,3). Agent at 0 wants 3 but a frozen agent sits
    // at 2: there is NO way around in a 1-wide corridor, so the mover can only
    // advance to cell 1 and must WAIT -- and the frozen agent stays at 2. The
    // plan must remain valid (no illegal push through the frozen body).
    Grid g = Grid::open(1, 4);
    Config starts = {State{0, 0}, State{2, 0}};
    std::vector<int> goals = {3, 2};
    std::vector<uint8_t> frozen = {0, 1};  // agent1 frozen at cell 2
    LacamSearch s(g, goals, /*seed=*/2, /*pcfg=*/{}, frozen);
    auto r = s.solve_windowed(starts, /*window=*/6, /*max=*/500000);
    assert(!r.plan.empty());
    assert(transitions_and_collisions_ok(g, starts, r.plan));
    assert(agent_never_moves(r.plan, 1, starts[1]));  // frozen body holds
    // mover can reach at most cell 1 (blocked by the frozen body at 2).
    for (const auto& C : r.plan) assert(C[0].loc <= 1);
    std::cout << "  1-wide corridor: mover blocked by frozen body, plan valid: OK\n";
}

}  // namespace

int main() {
    test_frozen_stays_put_even_with_far_goal();
    test_free_agent_detours_around_frozen();
    test_corridor_frozen_blocks_then_holds();
    std::cout << "lacam_delay (frozen agents: non-pushable + routed around): OK\n";
    return 0;
}
