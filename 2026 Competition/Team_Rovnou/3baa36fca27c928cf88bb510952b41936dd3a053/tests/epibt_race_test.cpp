// RF3/RF4 EPIBT race wrapper tests.
#include <cassert>
#include <iostream>
#include <queue>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "SharedEnv.h"
#include "../src/dp_fork/epibt_core.h"
#include "../src/dp_fork/epibt_race.h"

namespace EPIBT = DPFork::EPIBT;
namespace Race = DPFork::EpibtRace;

namespace DefaultPlanner {
int get_h(SharedEnvironment* env, int source, int target) {
    if (source == target) return 0;
    const int cells = static_cast<int>(env->map.size());
    std::vector<int> dist(static_cast<std::size_t>(cells), -1);
    std::queue<int> q;
    dist[static_cast<std::size_t>(source)] = 0;
    q.push(source);
    while (!q.empty()) {
        const int c = q.front();
        q.pop();
        const int col = c % env->cols;
        const int nbr[4] = {col + 1 < env->cols ? c + 1 : -1,
                            c + env->cols,
                            col > 0 ? c - 1 : -1,
                            c - env->cols};
        for (int nx : nbr) {
            if (nx < 0 || nx >= cells || env->map[nx] != 0 ||
                dist[static_cast<std::size_t>(nx)] >= 0) {
                continue;
            }
            dist[static_cast<std::size_t>(nx)] = dist[static_cast<std::size_t>(c)] + 1;
            q.push(nx);
        }
    }
    return MAX_TIMESTEP;
}
}  // namespace DefaultPlanner

namespace DPFork {
int get_gp_h(TrajLNS&, int, int) {
    assert(false && "race unit test does not pass TrajLNS");
    return MAX_TIMESTEP;
}
}  // namespace DPFork

namespace {

SharedEnvironment make_env() {
    SharedEnvironment env;
    env.rows = 3;
    env.cols = 5;
    env.map.assign(15, 0);
    env.num_of_agents = 2;
    State a;
    a.location = 5;
    a.orientation = 0;
    State b;
    b.location = 9;
    b.orientation = 2;
    env.start_states = {a, b};
    env.curr_states = env.start_states;
    env.goal_locations = {{{9, 0}}, {{5, 0}}};
    return env;
}

std::vector<int> dummy_goals(const SharedEnvironment& env) {
    std::vector<int> out;
    for (const State& state : env.start_states) out.push_back(state.location);
    return out;
}

std::vector<std::vector<Action>> direct_plan(SharedEnvironment& env) {
    EPIBT::Core core;
    std::vector<std::vector<Action>> actions(env.num_of_agents);
    core.plan(100, actions, &env, 6, dummy_goals(env));
    return actions;
}

void reset_dist_oracle_state_for_test() {
    DPFork::DistOracle::State& state = DPFork::DistOracle::st();
    state.rows = 0;
    state.cols = 0;
    state.cells = 0;
    state.walkable = 0;
    state.widx.clear();
    state.wcell.clear();
    state.lm.clear();
    state.goal_tables.clear();
    state.lru.clear();
    state.lru_pos.clear();
    state.budget_tables = 0;
    state.ready = false;
    state.ap = nullptr;
    state.ap_len = 0;
    state.pending.clear();
    state.gpu_batch = 0;
    state.step_build_ms = 0.0;
    state.step_build_cap_ms = 0;
    state.alt_subset_cache.clear();
    state.altq = DPFork::DistOracle::AltQStats{};
    state.last_init_ms = 0;
}

void test_k1_matches_direct_epibt() {
    SharedEnvironment env_a = make_env();
    SharedEnvironment env_b = make_env();
    const std::vector<std::vector<Action>> direct = direct_plan(env_a);

    Race::PlanRequest request;
    request.time_limit_ms = 100;
    request.num_steps = 6;
    request.k = 1;
    request.parallel = false;
    request.dummy_goals = dummy_goals(env_b);
    request.score = [](const std::vector<std::vector<Action>>&) {
        return 0LL;
    };

    const Race::PlanResult raced = Race::plan(&env_b, request);
    assert(raced.workers == 1);
    assert(raced.best_index == 0);
    assert(raced.actions == direct);
}

void test_shared_hash_and_memory_estimate() {
    SharedEnvironment env = make_env();
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heuristics;
    DefaultPlanner::Neighbors neighbors;
    DefaultPlanner::TrajLNS lns(&env, heuristics, neighbors);
    lns.tasks = {9, 5};
    lns.trajs = {{5, 6, 7, 8, 9}, {9, 8, 7, 6, 5}};
    lns.soc = 10;

    Race::SharedRO shared;
    shared.env = &env;
    shared.lns = &lns;
    shared.dummy_goals = dummy_goals(env);
    shared.num_steps = 6;
    const std::uint64_t before = Race::shared_hash(shared);
    const std::uint64_t after = Race::shared_hash(shared);
    assert(before == after);
    lns.trajs[0] = {5, 10, 11, 12, 9};
    assert(Race::shared_hash(shared) != before);

    const Race::MemoryEstimate est =
        Race::estimate_memory(env.map.size(), /*layers=*/7, env.num_of_agents, 3);
    assert(est.shared_bytes > 0);
    assert(est.worker_bytes >= env.map.size() * 7 * 8);
    assert(est.total_bytes == est.shared_bytes + est.worker_bytes * 3);
}

void test_sequential_budget_is_shared_not_multiplied() {
    assert(Race::sequential_slice_budget_ms(100, 4) == 25);
    assert(Race::sequential_slice_budget_ms(99, 4) == 25);
    assert(Race::sequential_slice_budget_ms(0, 4) == 0);
    assert(Race::sequential_slice_budget_ms(12, 0) == 0);
}

void test_parallel_safety_rejects_dist_oracle_lru() {
    reset_dist_oracle_state_for_test();
    DPFork::DistOracle::State& state = DPFork::DistOracle::st();
    state.ready = true;
    state.walkable = 10;
    state.budget_tables = 8;
    state.ap = nullptr;

    assert(Race::dist_oracle_lru_mutates_for_epibt(/*agents=*/2));
    assert(!Race::parallel_safety(/*agents=*/2).safe);
    assert(std::string(Race::parallel_safety(/*agents=*/2).reason) ==
           "dist_oracle_lru");

    const uint16_t dummy_ap[1] = {0};
    state.ap = dummy_ap;
    assert(!Race::dist_oracle_lru_mutates_for_epibt(/*agents=*/2));
    assert(Race::parallel_safety(/*agents=*/2).safe);
    reset_dist_oracle_state_for_test();
}

}  // namespace

int main() {
    test_k1_matches_direct_epibt();
    test_shared_hash_and_memory_estimate();
    test_sequential_budget_is_shared_not_multiplied();
    test_parallel_safety_rejects_dist_oracle_lru();
    std::cout << "epibt_race_test: all checks passed\n";
    return 0;
}
