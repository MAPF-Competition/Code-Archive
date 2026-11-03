// Characterization tests for opt-in multi-start Frank-Wolfe.
//
// H2 competes whole FW equilibria, then selects by the FW-native congestion
// objective instead of any PIBT/restart block score.
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "SharedEnv.h"
#include "TrajLNS.h"
#include "heuristics.h"
#include "../src/dp_fork/flow.h"

namespace {

SharedEnvironment make_direct_with_detours_env() {
    SharedEnvironment env;
    env.rows = 3;
    env.cols = 5;
    env.map = {
        0, 0, 0, 0, 0,
        0, 0, 0, 0, 0,
        0, 0, 0, 0, 0,
    };
    env.num_of_agents = 2;
    env.curr_states = {State(5, 0, 0), State(9, 2, 0)};
    env.start_states = env.curr_states;
    env.system_states = env.curr_states;
    env.goal_locations = {{{9, 0}}, {{5, 0}}};
    return env;
}

DefaultPlanner::TrajLNS make_lns(
        SharedEnvironment& env,
        std::unordered_map<int, DefaultPlanner::HeuristicTable>& heuristics,
        DefaultPlanner::Neighbors& neighbors) {
    DefaultPlanner::init_neighbor(&env);
    neighbors = DefaultPlanner::global_neighbors;
    for (const auto& goals : env.goal_locations) {
        const int goal = goals.front().first;
        heuristics.emplace(goal, DefaultPlanner::HeuristicTable());
        DefaultPlanner::init_heuristic(heuristics[goal], &env, goal);
    }
    DefaultPlanner::TrajLNS lns(&env, heuristics, neighbors);
    lns.init_mem();
    for (int i = 0; i < env.num_of_agents; ++i) {
        lns.tasks[i] = env.goal_locations[i].front().first;
    }
    return lns;
}

void seed_two_middle_paths(DefaultPlanner::TrajLNS& lns) {
    lns.trajs[0] = {5, 6, 7, 8, 9};
    lns.trajs[1] = {9, 8, 7, 6, 5};
    DPFork::add_traj(lns, 0);
    DPFork::add_traj(lns, 1);
    DPFork::update_dist_2_path(lns, 0);
    DPFork::update_dist_2_path(lns, 1);
}

void test_flow_sumsq() {
    std::vector<DefaultPlanner::Int4> flow(2, DefaultPlanner::Int4{{0, 0, 0, 0}});
    flow[0].d[0] = 2;
    flow[0].d[1] = 1;
    flow[1].d[3] = 3;
    assert(DPFork::flow_sumsq(flow) == 14);
}

void test_multistart_gate_default_off() {
    assert(!DPFork::fw_multistart_enabled());
    assert(DPFork::fw_multistart_count() == 1);
}

void test_multistart_gate_on() {
    assert(DPFork::fw_multistart_enabled());
    assert(DPFork::fw_multistart_count() == 3);
}

void test_multistart_fw_runs() {
    setenv("LORR_FW_MULTISTART", "on", 1);
    setenv("LORR_FW_MULTISTART_N", "2", 1);
    setenv("LORR_FW_REPLAN_CAP", "2", 1);
    setenv("LORR_FW_JACOBI_BATCH", "1", 1);
    setenv("LORR_FW_JACOBI_T", "1", 1);

    SharedEnvironment env = make_direct_with_detours_env();
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heuristics;
    DefaultPlanner::Neighbors neighbors;
    DefaultPlanner::TrajLNS lns = make_lns(env, heuristics, neighbors);
    seed_two_middle_paths(lns);
    const unsigned long long before = DPFork::flow_sumsq(lns.flow);

    const TimePoint deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    std::unordered_set<int> updated;
    DPFork::frank_wolfe(lns, updated, deadline);

    assert(!updated.empty());
    assert(DPFork::flow_sumsq(lns.flow) != before);
}

}  // namespace

int main(int argc, char** argv) {
    const std::string mode = argc > 1 ? argv[1] : "run";
    test_flow_sumsq();
    if (mode == "gate_default") {
        test_multistart_gate_default_off();
    } else if (mode == "gate_on") {
        test_multistart_gate_on();
    } else {
        test_multistart_fw_runs();
    }
    std::printf("fw_multistart_test: OK\n");
    return 0;
}
