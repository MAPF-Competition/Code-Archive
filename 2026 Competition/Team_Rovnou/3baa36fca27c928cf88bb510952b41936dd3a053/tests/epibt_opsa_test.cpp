// Safety/determinism unit test for the OP-ASSIGNMENT anytime SA in epibt_core.h
// (run_round_opsa, behind LORR_EPIBT_OPSA, default OFF) — the iron
// coordination-bound lever (project_iron_coordination_bound). The SA seeds with
// the greedy EPIBT round, then to the deadline picks one random robot, frees it,
// and re-selects its op through the existing priority-inheritance cascade
// (select(), which shoves displaced lower-priority agents), Metropolis-accepting
// the weighted_progress delta to escape the joint WWW freeze.
//
// run_round_opsa shipped WITHOUT a unit test. This pins the CORRECTNESS contracts
// (throughput VALUE is an iron-6000 dense A/B question, NOT unit-testable):
//   (1) R3 gate: LORR_EPIBT_OPSA default OFF (eval box sets no env).
//   (3) SAFETY: with OPSA engaged, the emitted plan is uniform-length and
//       vertex/swap-conflict-free at every tick — NEVER an invalid action (the
//       property whose violation made EXEC_CHAIN -74.8%; an SA that reroutes jam
//       chains via the inheritance cascade must preserve it).
//   (4) determinism (R5): bit-identical re-plans (fresh + reused core) — the SA
//       is seeded (Restarts::seed_for), so engaging it must stay reproducible.
//
// Env-arm pattern (the gate is a cached getenv, so arms run as separate procs,
// like meter_test): no arg / "off" -> OPSA off; "on" (with LORR_EPIBT_OPSA=on)
// -> OPSA engaged. Compiled by `make test-standalone` with -I inc -I
// default_planner + boost.
#include <cassert>
#include <cstdio>
#include <cstring>
#include <queue>
#include <string>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/epibt_core.h"

namespace EPIBT = DPFork::EPIBT;
namespace detail = DPFork::EPIBT::detail;

// get_h stand-in (heuristics.cpp not linked) — exact BFS cell distance.
namespace DefaultPlanner {
int get_h(SharedEnvironment* env, int source, int target) {
    if (source == target) return 0;
    const int cells = static_cast<int>(env->map.size());
    if (source < 0 || source >= cells || target < 0 || target >= cells ||
        env->map[source] != 0 || env->map[target] != 0)
        return MAX_TIMESTEP;
    std::vector<int> dist(cells, -1);
    std::queue<int> q;
    dist[source] = 0;
    q.push(source);
    while (!q.empty()) {
        const int c = q.front();
        q.pop();
        if (c == target) return dist[c];
        const int col = c % env->cols;
        const int nbr[4] = {col == env->cols - 1 ? -1 : c + 1, c + env->cols,
                            col == 0 ? -1 : c - 1, c - env->cols};
        for (int o = 0; o < 4; ++o) {
            const int nx = nbr[o];
            if (nx < 0 || nx >= cells || env->map[nx] != 0 || dist[nx] >= 0)
                continue;
            dist[nx] = dist[c] + 1;
            q.push(nx);
        }
    }
    return MAX_TIMESTEP;
}
}  // namespace DefaultPlanner

namespace DPFork {
int get_gp_h(TrajLNS&, int, int) {
    assert(false);  // OPSA tests never arm a guide path
    return 0;
}
}  // namespace DPFork

namespace {

SharedEnvironment make_env(const std::vector<std::string>& art) {
    SharedEnvironment env;
    env.rows = static_cast<int>(art.size());
    env.cols = static_cast<int>(art[0].size());
    env.map.assign(static_cast<std::size_t>(env.rows) * env.cols, 1);
    for (int r = 0; r < env.rows; ++r)
        for (int c = 0; c < env.cols; ++c)
            env.map[r * env.cols + c] = art[r][c] == '.' ? 0 : 1;
    env.num_of_agents = 0;
    return env;
}

void add_agent(SharedEnvironment& env, int r, int c, int ori, int gr, int gc) {
    State s;
    s.location = r * env.cols + c;
    s.orientation = ori;
    s.timestep = 0;
    env.start_states.push_back(s);
    env.goal_locations.push_back({{gr * env.cols + gc, 0}});
    env.num_of_agents = static_cast<int>(env.start_states.size());
}

std::vector<int> dummy_goals_of(const SharedEnvironment& env) {
    std::vector<int> dg;
    for (const State& s : env.start_states) dg.push_back(s.location);
    return dg;
}

int sim_forward(const SharedEnvironment& env, int loc, int ori) {
    const int cells = static_cast<int>(env.map.size());
    const int col = loc % env.cols;
    int nx = -1;
    switch (ori) {
        case 0: nx = col == env.cols - 1 ? -1 : loc + 1; break;
        case 1: nx = loc + env.cols; break;
        case 2: nx = col == 0 ? -1 : loc - 1; break;
        default: nx = loc - env.cols; break;
    }
    if (nx < 0 || nx >= cells || env.map[nx] != 0) return -1;
    return nx;
}

// Uniform length + every FW legal + vertex/swap conflict-free at every tick.
void check_plan_safe(const SharedEnvironment& env,
                     const std::vector<std::vector<Action>>& actions) {
    const int n = env.num_of_agents;
    assert(static_cast<int>(actions.size()) == n);
    const std::size_t steps = actions.empty() ? 0 : actions[0].size();
    for (int k = 0; k < n; ++k) assert(actions[k].size() == steps);
    std::vector<int> loc(n), ori(n);
    for (int k = 0; k < n; ++k) {
        loc[k] = env.start_states[k].location;
        ori[k] = env.start_states[k].orientation;
    }
    for (std::size_t t = 0; t < steps; ++t) {
        const std::vector<int> prev = loc;
        for (int k = 0; k < n; ++k) {
            switch (actions[k][t]) {
                case Action::FW: {
                    const int nx = sim_forward(env, loc[k], ori[k]);
                    assert(nx >= 0);
                    loc[k] = nx;
                    break;
                }
                case Action::CR: ori[k] = (ori[k] + 1) & 3; break;
                case Action::CCR: ori[k] = (ori[k] + 3) & 3; break;
                case Action::W: break;
                default: assert(false);
            }
        }
        for (int i = 0; i < n; ++i)
            for (int j = i + 1; j < n; ++j) {
                assert(loc[i] != loc[j]);
                assert(!(loc[i] == prev[j] && loc[j] == prev[i]));
            }
    }
}

std::vector<std::vector<Action>> run_plan(EPIBT::Core& core,
                                          SharedEnvironment& env, int tl,
                                          int num_steps) {
    std::vector<std::vector<Action>> a(env.num_of_agents);
    core.plan(tl, a, &env, num_steps, dummy_goals_of(env), nullptr);
    return a;
}

// Congested 4x6 box with crossing demands so the greedy round leaves a
// non-trivial joint assignment for the SA to perturb (and a real chance to
// emit a conflict if the cascade rollback were buggy).
SharedEnvironment make_jam_env() {
    SharedEnvironment env = make_env({"......", "......", "......", "......"});
    add_agent(env, 1, 5, 2, 1, 0);
    add_agent(env, 1, 0, 0, 1, 5);
    add_agent(env, 2, 5, 2, 2, 0);
    add_agent(env, 2, 0, 0, 2, 5);
    add_agent(env, 0, 2, 1, 3, 2);
    add_agent(env, 3, 3, 3, 0, 3);
    return env;
}

void test_gate(const char* arm) {
    if (std::strcmp(arm, "on") == 0)
        assert(EPIBT::opsa_enabled());
    else
        assert(!EPIBT::opsa_enabled());  // unset/off: R3 default OFF
    std::printf("  gate arm=%s opsa_enabled=%d: OK\n", arm,
                EPIBT::opsa_enabled() ? 1 : 0);
}

// Under whatever the env arm set (OPSA on engages run_round_opsa), the emitted
// plan must be conflict-free + uniform, and bit-identical across replays.
void test_safe_and_deterministic(const char* arm) {
    SharedEnvironment env = make_jam_env();
    EPIBT::Core c1, c2;
    const auto r1 = run_plan(c1, env, 200, 6);
    check_plan_safe(env, r1);                              // never invalid
    const auto r2 = run_plan(c2, env, 200, 6);
    assert(r2 == r1);                                      // fresh core identical
    assert(run_plan(c1, env, 200, 6) == r1);               // reused core identical
    std::printf("  arm=%s: conflict-free + deterministic: OK\n", arm);
}

}  // namespace

int main(int argc, char** argv) {
    const char* arm = argc > 1 ? argv[1] : "unset";
    test_gate(arm);
    test_safe_and_deterministic(arm);
    std::printf("epibt_opsa test passed (arm=%s)\n", arm);
    return 0;
}
