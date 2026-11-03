// Unit test for the LaCAM(loc,ori) high-level search (src/dp_fork/lacam_search.h
// + lacam_node.h + lacam_pibt.h). Demonstrates that the systematic config-space
// search solves instances (position swaps, head-on corridors) where one-shot
// greedy PIBT livelocks, and that every solution it returns is collision-free
// and action-legal under the (loc,ori) model.
//
// Framework-independent: `g++ -std=c++17 -O2 tests/lacam_search_test.cpp`.
#include <cassert>
#include <iostream>
#include <set>
#include <vector>

#include "../src/dp_fork/lacam_search.h"

using namespace DPFork::Lacam;

namespace {

// A single agent's transition is legal iff it is wait / rotate-CW / rotate-CCW
// / forward-one-cell-in-heading.
bool legal_transition(const Grid& g, const State& a, const State& b) {
    if (a == b) return true;  // wait
    if (a.loc == b.loc &&
        (b.ori == rotate_cw(a.ori) || b.ori == rotate_ccw(a.ori)))
        return true;  // rotation
    if (b.ori == a.ori && b.loc == g.forward_cell(a.loc, a.ori))
        return true;  // forward
    return false;
}

// Validate transitions + collisions of a (possibly partial) plan: starts
// match, every per-agent transition is action-legal, and no vertex/swap
// collision occurs at any step. Does NOT require reaching goals.
bool transitions_and_collisions_ok(const Grid& g, const Config& starts,
                                   const Solution& sol) {
    if (sol.empty()) return false;
    const int N = static_cast<int>(starts.size());
    if ((int)sol.front().size() != N) return false;
    for (int i = 0; i < N; ++i)
        if (sol.front()[i] != starts[i]) return false;

    for (size_t t = 1; t < sol.size(); ++t) {
        const Config& prev = sol[t - 1];
        const Config& cur = sol[t];
        std::set<int> cells;
        for (int i = 0; i < N; ++i) {
            if (!legal_transition(g, prev[i], cur[i])) return false;
            if (!cells.insert(cur[i].loc).second) return false;  // vertex
        }
        for (int i = 0; i < N; ++i)
            for (int j = i + 1; j < N; ++j)
                if (prev[i].loc == cur[j].loc && prev[j].loc == cur[i].loc &&
                    prev[i].loc != cur[i].loc)
                    return false;  // swap
    }
    return true;
}

// Full-solution validity = transitions/collisions ok AND every agent rests on
// its goal cell at the end.
bool valid_solution(const Grid& g, const Config& starts,
                    const std::vector<int>& goals, const Solution& sol) {
    if (!transitions_and_collisions_ok(g, starts, sol)) return false;
    for (size_t i = 0; i < goals.size(); ++i)
        if (sol.back()[i].loc != goals[i]) return false;
    return true;
}

void test_single_agent_corridor_turn() {
    // 3x3 open. Agent at cell0 facing North must reach cell8 (row2,col2):
    // it has to rotate (no straight path in its initial heading) and turn.
    Grid g = Grid::open(3, 3);
    Config starts = {State{0, 3}};        // cell0, North
    std::vector<int> goals = {8};         // row2,col2
    LacamSearch s(g, goals, /*seed=*/1);
    auto r = s.solve(starts, /*max_expansions=*/100000);
    assert(r.solved);
    assert(valid_solution(g, starts, goals, r.solution));
    std::cout << "  single agent (corridor + turn): solved in " << r.expansions
              << " expansions, makespan " << (r.solution.size() - 1) << "\n";
}

void test_two_agent_swap() {
    // 3x3 open. Agent0 cell0->cell2, Agent1 cell2->cell0 (a head-on swap along
    // row 0). One-shot PIBT can livelock; LaCAM detours one agent through row 1.
    Grid g = Grid::open(3, 3);
    Config starts = {State{0, 0}, State{2, 2}};  // facing toward each other
    std::vector<int> goals = {2, 0};
    LacamSearch s(g, goals, /*seed=*/7);
    auto r = s.solve(starts, /*max_expansions=*/200000);
    assert(r.solved);
    assert(valid_solution(g, starts, goals, r.solution));
    std::cout << "  two-agent swap: solved in " << r.expansions
              << " expansions, makespan " << (r.solution.size() - 1) << "\n";
}

void test_three_agent_rotation_box() {
    // 3x3 open, 3 agents that must rotate around the perimeter to their goals.
    Grid g = Grid::open(3, 3);
    Config starts = {State{0, 0}, State{2, 0}, State{8, 2}};
    std::vector<int> goals = {2, 0, 6};
    LacamSearch s(g, goals, /*seed=*/3);
    auto r = s.solve(starts, /*max_expansions=*/500000);
    assert(r.solved);
    assert(valid_solution(g, starts, goals, r.solution));
    std::cout << "  three-agent rotation: solved in " << r.expansions
              << " expansions, makespan " << (r.solution.size() - 1) << "\n";
}

void test_corridor_pocket_pass() {
    // A 1x5 corridor with a one-cell pocket at the middle so two agents heading
    // opposite ways can pass -- the canonical LaCAM-needs-backtracking case.
    //   cells: 0 1 2 3 4 (row1), pocket cell at (row0,col2).
    // Build a 2x5 grid and wall everything except the corridor + pocket.
    Grid g = Grid::open(2, 5);
    // row0 = cells 0..4, row1 = cells 5..9. Keep row1 as the corridor (5..9),
    // and only cell 2 of row0 as the pocket; wall the rest of row0.
    for (int c = 0; c < 5; ++c)
        if (c != 2) g.set_wall(c);  // wall row0 except the pocket (cell2)
    Config starts = {State{5, 0}, State{9, 2}};  // ends of the corridor
    std::vector<int> goals = {9, 5};             // swap ends
    LacamSearch s(g, goals, /*seed=*/11);
    auto r = s.solve(starts, /*max_expansions=*/500000);
    assert(r.solved);
    assert(valid_solution(g, starts, goals, r.solution));
    std::cout << "  corridor pocket pass: solved in " << r.expansions
              << " expansions, makespan " << (r.solution.size() - 1) << "\n";
}

void test_anytime_improves_cost() {
    // LaCAM* anytime must return a solution no worse than basic LaCAM and
    // still valid. On the 3-agent and swap cases the rewrite/pruning typically
    // shortens the first feasible (greedy) plan.
    struct Case {
        Grid grid;
        Config starts;
        std::vector<int> goals;
        uint32_t seed;
    };
    std::vector<Case> cases = {
        {Grid::open(3, 3), {State{0, 0}, State{2, 2}}, {2, 0}, 7},
        {Grid::open(3, 3),
         {State{0, 0}, State{2, 0}, State{8, 2}},
         {2, 0, 6},
         3},
    };
    for (auto& c : cases) {
        LacamSearch basic(c.grid, c.goals, c.seed);
        auto rb = basic.solve(c.starts, 500000, /*anytime=*/false);
        LacamSearch any(c.grid, c.goals, c.seed);
        auto ra = any.solve(c.starts, 500000, /*anytime=*/true);
        assert(rb.solved && ra.solved);
        assert(valid_solution(c.grid, c.starts, c.goals, ra.solution));
        assert(ra.cost <= rb.cost);  // anytime never worse than first-found
    }
    std::cout << "  anytime (LaCAM* rewrite) <= basic cost, still valid: OK\n";
}

void test_windowed_progress() {
    // 5x5 open, 3 agents crossing. A short window makes partial progress; a
    // long window reaches all goals. The committed plan is always a legal,
    // collision-free partial plan starting at `starts`.
    Grid g = Grid::open(5, 5);
    Config starts = {State{0, 0}, State{4, 2}, State{24, 3}};
    std::vector<int> goals = {24, 20, 0};

    LacamSearch s(g, goals, /*seed=*/5);
    const int window = 4;
    auto r = s.solve_windowed(starts, window, /*max_expansions=*/300000);
    assert(!r.plan.empty());
    assert((int)r.plan.size() <= window + 1);  // horizon-bounded
    assert(r.best_h <= r.init_h);              // made progress (or held)
    assert(r.best_h < r.init_h);               // strictly closer in this setup
    assert(transitions_and_collisions_ok(g, starts, r.plan));

    LacamSearch fast(g, goals, /*seed=*/5);
    auto rfast = fast.solve_windowed(starts, window, /*max_expansions=*/300000,
                                     /*budget_us=*/0, nullptr,
                                     /*stop_at_first_full_depth=*/true);
    assert(rfast.first_full_depth_exp > 0);
    assert(rfast.expansions == rfast.first_full_depth_exp);
    assert((int)rfast.plan.size() == window + 1);
    assert(transitions_and_collisions_ok(g, starts, rfast.plan));

    LacamSearch s2(g, goals, /*seed=*/5);
    auto rfull = s2.solve_windowed(starts, /*window=*/200, /*max=*/2000000);
    assert(rfull.all_reached && rfull.best_h == 0);
    assert(transitions_and_collisions_ok(g, starts, rfull.plan));
    std::cout << "  windowed (horizon " << window << "): h " << r.init_h
              << "->" << r.best_h << " in " << r.expansions
              << " exp; full-window reaches all goals\n";
}

void test_windowed_hint_reaches_pibt() {
    Grid g = Grid::open(1, 3);
    Config starts = {State{1, 0}};
    std::vector<int> goals = {2};
    Solution hint = {starts, {State{2, 0}}};

    LacamSearch s(g, goals, /*seed=*/9);
    auto r = s.solve_windowed(starts, /*window=*/1, /*max_expansions=*/2,
                              /*budget_us=*/0, &hint);
    assert(!r.plan.empty());
    assert(r.plan.size() == 2);
    assert((r.plan[1][0] == State{2, 0}));
    assert(r.first_full_depth_exp == 1);
    assert(r.first_full_depth_us >= 0);
    assert(r.hint_hits > 0);
    assert(r.hint_checks > 0);
    assert(transitions_and_collisions_ok(g, starts, r.plan));
    std::cout << "  windowed warm hint reaches PIBT: OK\n";
}

}  // namespace

int main() {
    test_single_agent_corridor_turn();
    test_two_agent_swap();
    test_three_agent_rotation_box();
    test_corridor_pocket_pass();
    test_anytime_improves_cost();
    test_windowed_progress();
    test_windowed_hint_reaches_pibt();
    std::cout << "lacam_search (config-space search solves PIBT-hard cases): OK\n";
    return 0;
}
