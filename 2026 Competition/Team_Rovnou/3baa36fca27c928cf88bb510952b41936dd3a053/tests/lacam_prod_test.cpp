// Unit test for the production binding (src/dp_fork/lacam_prod.h): converting a
// real SharedEnvironment into the LaCAM(loc,ori) core's Grid / Config / goals,
// and solving with the OrientH-backed cost-to-go. Compiled by make
// test-standalone with -I inc -I default_planner + boost (SharedEnvironment
// dependency). With OrientH/DistOracle tables not built, the heuristic degrades
// to Manhattan -- still a valid guide, so the search must still solve.
//
// NOTE: the framework defines a global `Grid` and `State`; the LaCAM core
// defines DPFork::Lacam::{Grid,State}. We alias the core namespace as `L` and
// qualify every core type to avoid the (deliberate) name collision.
#include <cassert>
#include <iostream>
#include <set>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/lacam_prod.h"
#include "../src/dp_fork/lacam_search.h"

namespace L = DPFork::Lacam;

namespace {

bool legal_transition(const L::Grid& g, const L::State& a, const L::State& b) {
    if (a == b) return true;
    if (a.loc == b.loc &&
        (b.ori == L::rotate_cw(a.ori) || b.ori == L::rotate_ccw(a.ori)))
        return true;
    if (b.ori == a.ori && b.loc == g.forward_cell(a.loc, a.ori)) return true;
    return false;
}

bool valid(const L::Grid& g, const L::Config& starts,
           const std::vector<int>& goals, const L::Solution& sol) {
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
    for (int i = 0; i < N; ++i)
        if (sol.back()[i].loc != goals[i]) return false;
    return true;
}

void test_grid_and_conversion() {
    SharedEnvironment env;
    env.rows = 3;
    env.cols = 3;
    env.map.assign(9, 0);
    env.map[4] = 1;  // wall at the centre cell
    env.num_of_agents = 2;
    env.curr_states = {State(0, 0, 0), State(2, 0, 2)};
    env.goal_locations = {{{8, 0}}, {{6, 0}}};

    L::Grid g = L::grid_from_env(&env);
    assert(g.rows == 3 && g.cols == 3);
    assert(g.is_free(0) && !g.is_free(4));  // wall mapped through
    assert(g.forward_cell(1, 1) == -1);     // south from cell1 into wall(4)

    L::Config starts = L::starts_from_env(&env);
    assert((starts[0] == L::State{0, 0}) && (starts[1] == L::State{2, 2}));
    auto goals = L::goals_from_env(&env);
    assert(goals[0] == 8 && goals[1] == 6);
    std::cout << "  env -> grid/starts/goals conversion (incl. wall): OK\n";
}

void test_solve_with_orient_heuristic() {
    // 3x3 open, a two-agent head-on swap, solved through the production binding
    // with the OrientH-backed cost-to-go (Manhattan fallback here).
    SharedEnvironment env;
    env.rows = 3;
    env.cols = 3;
    env.map.assign(9, 0);
    env.num_of_agents = 2;
    env.curr_states = {State(0, 0, 0), State(2, 0, 2)};
    env.goal_locations = {{{2, 0}}, {{0, 0}}};

    L::Grid g = L::grid_from_env(&env);
    L::Config starts = L::starts_from_env(&env);
    auto goals = L::goals_from_env(&env);
    L::LacamSearch s(g, goals, /*seed=*/1, /*pcfg=*/{}, /*frozen=*/{},
                     L::orient_cost_to_go(&env));
    auto r = s.solve(starts, /*max_expansions=*/200000, /*anytime=*/false);
    assert(r.solved);
    assert(valid(g, starts, goals, r.solution));
    std::cout << "  solve via SharedEnvironment + OrientH cost-to-go: OK ("
              << r.expansions << " exp)\n";
}

}  // namespace

int main() {
    test_grid_and_conversion();
    test_solve_with_orient_heuristic();
    std::cout << "lacam_prod (SharedEnvironment binding): OK\n";
    return 0;
}
