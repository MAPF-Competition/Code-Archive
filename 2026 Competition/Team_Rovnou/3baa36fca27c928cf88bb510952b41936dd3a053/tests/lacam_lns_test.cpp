// Unit test for the anytime windowed LNS improvement loop
// (src/dp_fork/lacam_lns.h) -- the missing fundamental: keep destroying +
// repairing a congested neighbourhood until the budget, never accepting a
// worse windowed solution. Verifies: a valid PIBT-rollout init, that improve()
// is monotone (best cost <= init cost) and always returns a collision/action-
// legal plan, and the ANYTIME property (more iterations -> no-worse, usually
// strictly-better cost on a congested instance).
//
// Framework-independent: `g++ -std=c++17 -O2 tests/lacam_lns_test.cpp`.
#include <algorithm>
#include <cassert>
#include <iostream>
#include <set>
#include <vector>

#include "../src/dp_fork/lacam_lns.h"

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

bool valid_plan(const Grid& g, const Config& starts, const Plan& plan) {
    if (plan.empty()) return false;
    const int N = static_cast<int>(starts.size());
    for (int i = 0; i < N; ++i)
        if (plan.front()[i] != starts[i]) return false;
    for (size_t t = 1; t < plan.size(); ++t) {
        std::set<int> cells;
        for (int i = 0; i < N; ++i) {
            if (!legal_transition(g, plan[t - 1][i], plan[t][i])) return false;
            if (!cells.insert(plan[t][i].loc).second) return false;  // vertex
        }
        for (int i = 0; i < N; ++i)
            for (int j = i + 1; j < N; ++j)
                if (plan[t - 1][i].loc == plan[t][j].loc &&
                    plan[t - 1][j].loc == plan[t][i].loc &&
                    plan[t - 1][i].loc != plan[t][i].loc)
                    return false;  // swap
    }
    return true;
}

double active_no_cell_progress_ratio(const Plan& plan,
                                     const std::vector<int>& goals) {
    long long total = 0;
    long long held_cell = 0;
    for (size_t t = 1; t < plan.size(); ++t) {
        for (size_t i = 0; i < plan[t].size(); ++i) {
            if (plan[t - 1][i].loc == goals[i]) continue;
            ++total;
            if (plan[t][i].loc == plan[t - 1][i].loc) ++held_cell;
        }
    }
    return total == 0 ? 1.0 : static_cast<double>(held_cell) / total;
}

int final_goal_hits(const Plan& plan, const std::vector<int>& goals) {
    int hits = 0;
    if (plan.empty()) return hits;
    const Config& last = plan.back();
    for (size_t i = 0; i < goals.size(); ++i)
        if (last[i].loc == goals[i]) ++hits;
    return hits;
}

void test_init_valid_and_improve_no_worse() {
    Grid g = Grid::open(8, 8);
    // 16 agents crossing the grid -- congested enough that the greedy PIBT init
    // is sub-optimal and the LNS can improve it.
    Config starts;
    std::vector<int> goals;
    for (int i = 0; i < 16; ++i) {
        starts.push_back(State{i, 0});                 // top two rows
        goals.push_back(63 - i);                       // opposite corner region
    }
    std::vector<uint8_t> frozen(16, 0);
    LnsConfig cfg;
    cfg.neighbor_size = 6;
    WindowedLns lns(g, goals, g.make_self_heuristic(), frozen, /*seed=*/3, cfg);

    const int window = 8;
    Plan init = lns.init_plan(starts, window);
    assert((int)init.size() == window + 1);
    assert(valid_plan(g, starts, init));

    auto r = lns.improve(init, window, /*budget_us=*/20000);
    assert(valid_plan(g, starts, r.plan));
    assert(r.best_cost <= r.init_cost);  // monotone: never worse
    std::cout << "  init valid + improve no-worse: cost " << r.init_cost << "->"
              << r.best_cost << " in " << r.iters << " iters ("
              << r.accepts << " accepts)\n";
}

void test_anytime_more_budget_no_worse() {
    // The anytime guarantee: a larger budget never yields a worse plan and, on
    // a congested instance, typically improves it further.
    Grid g = Grid::open(8, 8);
    Config starts;
    std::vector<int> goals;
    for (int i = 0; i < 20; ++i) {
        starts.push_back(State{i, 0});
        goals.push_back(63 - i);
    }
    std::vector<uint8_t> frozen(20, 0);
    LnsConfig cfg;
    cfg.neighbor_size = 8;

    auto run = [&](long long budget) {
        WindowedLns lns(g, goals, g.make_self_heuristic(), frozen, /*seed=*/7, cfg);
        Plan init = lns.init_plan(starts, 10);
        return lns.improve(init, 10, budget);
    };
    auto small = run(2000);
    auto large = run(40000);
    assert(valid_plan(g, starts, small.plan));
    assert(valid_plan(g, starts, large.plan));
    assert(large.best_cost <= small.best_cost);          // more budget no-worse
    assert(small.best_cost <= small.init_cost);
    assert(large.iters >= small.iters);
    std::cout << "  anytime: budget 2ms cost=" << small.best_cost << " ("
              << small.iters << " it) <= 40ms cost=" << large.best_cost << " ("
              << large.iters << " it)  [init " << large.init_cost << "]\n";
    assert(large.best_cost < large.init_cost);  // congested -> real improvement
}

void test_frozen_never_moves_under_lns() {
    Grid g = Grid::open(6, 6);
    Config starts = {State{0, 0}, State{14, 0}, State{35, 2}};
    std::vector<int> goals = {35, 0, 0};
    std::vector<uint8_t> frozen = {0, 1, 0};  // agent 1 frozen
    WindowedLns lns(g, goals, g.make_self_heuristic(), frozen, /*seed=*/5);
    Plan init = lns.init_plan(starts, 8);
    auto r = lns.improve(init, 8, 10000);
    assert(valid_plan(g, starts, r.plan));
    for (const auto& C : r.plan) assert(C[1] == starts[1]);  // frozen held
    std::cout << "  frozen agent held across LNS: OK\n";
}

void test_step_stuck_priority_unblocks_corridor_probe() {
    Grid g = Grid::open(5, 5);
    for (int c = 0; c < 5; ++c) {
        if (c != 2) g.set_wall(c);       // pocket for corridor 1
        g.set_wall(10 + c);              // separator row
        if (c != 2) g.set_wall(15 + c);  // pocket for corridor 2
    }
    // Two independent copies of the rollout-layer version of
    // lacam_search_test.cpp's 2x5 corridor+pocket pass: four agents total.
    Config starts = {State{5, 0}, State{9, 2}, State{20, 0}, State{24, 2}};
    std::vector<int> goals = {9, 5, 24, 20};
    std::vector<uint8_t> frozen(4, 0);

    auto run = [&](LnsPriorityMode mode) {
        LnsConfig cfg;
        cfg.pibt.deferred_vacate = true;
        cfg.pibt.swap = false;
        cfg.priority_mode = mode;
        WindowedLns lns(g, goals, g.make_self_heuristic(), frozen, /*seed=*/11, cfg);
        return lns.init_plan(starts, 20);
    };

    Plan static_init = run(LnsPriorityMode::Static);
    assert(valid_plan(g, starts, static_init));
    const double static_held = active_no_cell_progress_ratio(static_init, goals);
    const int static_hits = final_goal_hits(static_init, goals);
    assert(static_held >= 0.80);
    assert(static_hits == 0);

    Plan init = run(LnsPriorityMode::StepStuckBoost);
    assert((int)init.size() == 21);
    assert(valid_plan(g, starts, init));
    const double held = active_no_cell_progress_ratio(init, goals);
    const int hits = final_goal_hits(init, goals);
    std::cout << "  F4 corridor probe: active held-cell ratio "
              << static_held << "->" << held << " final_goal_hits "
              << static_hits << "->" << hits << "/4\n";
    assert(held <= 0.40);
    assert(hits == 4);
}

void test_cell_heuristic_blocked_agent_settles_after_alignment() {
    Grid g = Grid::open(1, 4);
    Config starts = {
        State{0, 3},  // active agent starts facing north; goal lies east
        State{1, 0},  // frozen blocker makes FW unavailable after alignment
    };
    std::vector<int> goals = {3, 1};
    std::vector<uint8_t> frozen = {0, 1};
    LnsConfig cfg;
    cfg.pibt.swap = false;
    cfg.priority_mode = LnsPriorityMode::StepStuckBoost;
    WindowedLns lns(g, goals, g.make_self_heuristic(), frozen, /*seed=*/17, cfg);
    lns.set_agent_cell_heuristic([&](int agent, int loc) -> int {
        return std::abs(goals[static_cast<size_t>(agent)] - loc);
    });

    Plan init = lns.init_plan(starts, 8);
    assert(valid_plan(g, starts, init));
    int rotations = 0;
    bool aligned = starts[0].ori == 0;
    for (size_t t = 1; t < init.size(); ++t) {
        const Action a = action_of(init[t - 1][0], init[t][0]);
        if (aligned) assert(a == W);
        if (a == CR || a == CCR) ++rotations;
        if (init[t][0].ori == 0) aligned = true;
    }
    assert(rotations <= 2);
    assert(init.back()[0].loc == starts[0].loc);
    assert(init.back()[0].ori == 0);
    std::cout << "  cell-h blocked agent settles after alignment: rotations="
              << rotations << "\n";
}

}  // namespace

int main() {
    test_init_valid_and_improve_no_worse();
    test_anytime_more_budget_no_worse();
    test_frozen_never_moves_under_lns();
    test_step_stuck_priority_unblocks_corridor_probe();
    test_cell_heuristic_blocked_agent_settles_after_alignment();
    std::cout << "lacam_lns (anytime destroy-repair improvement loop): OK\n";
    return 0;
}
