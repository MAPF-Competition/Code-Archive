// Contract test for the opt-in parallel Frank-Wolfe batch.
//
// Sequential FW is Gauss-Seidel: each replan writes flow before the next agent
// searches. LORR_FW_JACOBI may speculate from a frozen flow snapshot, but it
// must validate and commit in the original order so its final trajectories and
// flow remain byte-identical to sequential Gauss-Seidel.
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <sstream>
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

SharedEnvironment make_disjoint_corridors_env() {
    SharedEnvironment env;
    env.rows = 3;
    env.cols = 5;
    env.map = {
        0, 0, 0, 0, 0,
        1, 1, 1, 1, 1,
        0, 0, 0, 0, 0,
    };
    env.num_of_agents = 2;
    env.curr_states = {State(0, 0, 0), State(14, 2, 0)};
    env.start_states = env.curr_states;
    env.system_states = env.curr_states;
    env.goal_locations = {{{4, 0}}, {{10, 0}}};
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

void seed_disjoint_paths(DefaultPlanner::TrajLNS& lns) {
    lns.trajs[0] = {0, 1, 2, 3, 4};
    lns.trajs[1] = {14, 13, 12, 11, 10};
    for (int agent = 0; agent < 2; ++agent) {
        DPFork::add_traj(lns, agent);
        DPFork::update_dist_2_path(lns, agent);
    }
}

bool metric_less(const DefaultPlanner::FW_Metric& left,
                 const DefaultPlanner::FW_Metric& right) {
    if (left.deviation != right.deviation)
        return left.deviation > right.deviation;
    if (left.last_replan_t != right.last_replan_t)
        return left.last_replan_t < right.last_replan_t;
    return left.rand > right.rand;
}

void run_sequential_reference(DefaultPlanner::TrajLNS& lns,
                              const TimePoint& deadline) {
    DPFork::update_fw_metrics(lns, &deadline, lns.env->num_of_agents);
    std::vector<DefaultPlanner::FW_Metric> order = lns.fw_metrics;
    order.resize(static_cast<std::size_t>(lns.env->num_of_agents));
    std::sort(order.begin(), order.end(), metric_less);
    for (const DefaultPlanner::FW_Metric& metric : order) {
        const int agent = metric.id;
        if (lns.traj_dists[agent].empty() || lns.trajs[agent].empty()) continue;
        const std::vector<int> old_traj = lns.trajs[agent];
        DPFork::remove_traj(lns, agent);
        if (!DPFork::update_traj(lns, agent, &deadline)) {
            lns.trajs[agent] = old_traj;
            DPFork::add_traj(lns, agent);
            break;
        }
    }
}

bool same_flow(const std::vector<DefaultPlanner::Int4>& left,
               const std::vector<DefaultPlanner::Int4>& right) {
    if (left.size() != right.size()) return false;
    for (std::size_t cell = 0; cell < left.size(); ++cell) {
        for (int direction = 0; direction < 4; ++direction) {
            if (left[cell].d[direction] != right[cell].d[direction]) return false;
        }
    }
    return true;
}

void configure_test_env() {
    setenv("LORR_FW_JACOBI", "on", 1);
    setenv("LORR_FW_JACOBI_T", "2", 1);
    setenv("LORR_FW_JACOBI_BATCH", "2", 1);
    setenv("LORR_FW_REPLAN_CAP", "2", 1);
    setenv("LORR_FW_LOG", "on", 1);
    std::srand(0);

    assert(DPFork::fw_jacobi_enabled());
    assert(DPFork::fw_jacobi_threads_for(2) == 2);
    assert(DPFork::fw_jacobi_batch_size(2) == 2);
}

std::string run_parallel(DefaultPlanner::TrajLNS& lns) {
    const TimePoint deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    std::unordered_set<int> updated;
    std::srand(0);
    std::ostringstream log;
    std::streambuf* old_log = std::cerr.rdbuf(log.rdbuf());
    DPFork::frank_wolfe(lns, updated, deadline);
    std::cerr.rdbuf(old_log);
    return log.str();
}

void assert_same_state(const DefaultPlanner::TrajLNS& reference,
                       const DefaultPlanner::TrajLNS& parallel) {
    assert(reference.trajs == parallel.trajs);
    assert(same_flow(reference.flow, parallel.flow));
    assert(reference.goal_nodes.size() == parallel.goal_nodes.size());
    for (std::size_t i = 0; i < reference.goal_nodes.size(); ++i) {
        assert(reference.goal_nodes[i].id == parallel.goal_nodes[i].id);
        assert(reference.goal_nodes[i].g == parallel.goal_nodes[i].g);
        assert(reference.goal_nodes[i].op_flow == parallel.goal_nodes[i].op_flow);
        assert(reference.goal_nodes[i].all_vertex_flow ==
               parallel.goal_nodes[i].all_vertex_flow);
    }
}

void verify_conflicting_paths() {
    SharedEnvironment reference_env = make_direct_with_detours_env();
    std::unordered_map<int, DefaultPlanner::HeuristicTable> reference_heuristics;
    DefaultPlanner::Neighbors reference_neighbors;
    DefaultPlanner::TrajLNS reference = make_lns(
        reference_env, reference_heuristics, reference_neighbors);
    seed_two_middle_paths(reference);
    const TimePoint reference_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    std::srand(0);
    run_sequential_reference(reference, reference_deadline);

    SharedEnvironment parallel_env = make_direct_with_detours_env();
    std::unordered_map<int, DefaultPlanner::HeuristicTable> parallel_heuristics;
    DefaultPlanner::Neighbors parallel_neighbors;
    DefaultPlanner::TrajLNS parallel = make_lns(
        parallel_env, parallel_heuristics, parallel_neighbors);
    seed_two_middle_paths(parallel);
    const std::string log = run_parallel(parallel);

    // Both searches initially read the same middle corridor. The first commit
    // therefore invalidates the second speculative result; a serial rerun is
    // required to recover the Gauss-Seidel result.
    assert_same_state(reference, parallel);
    assert(log.find("workers=2") != std::string::npos);
    assert(log.find("batch_size=2") != std::string::npos);
    assert(log.find("parallel_committed=1") != std::string::npos);
    assert(log.find("serial_reruns=1") != std::string::npos);
}

void verify_disjoint_paths() {
    SharedEnvironment disjoint_reference_env = make_disjoint_corridors_env();
    std::unordered_map<int, DefaultPlanner::HeuristicTable> disjoint_reference_h;
    DefaultPlanner::Neighbors disjoint_reference_neighbors;
    DefaultPlanner::TrajLNS disjoint_reference = make_lns(
        disjoint_reference_env, disjoint_reference_h,
        disjoint_reference_neighbors);
    seed_disjoint_paths(disjoint_reference);
    const TimePoint disjoint_reference_deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    std::srand(0);
    run_sequential_reference(disjoint_reference, disjoint_reference_deadline);

    SharedEnvironment disjoint_parallel_env = make_disjoint_corridors_env();
    std::unordered_map<int, DefaultPlanner::HeuristicTable> disjoint_parallel_h;
    DefaultPlanner::Neighbors disjoint_parallel_neighbors;
    DefaultPlanner::TrajLNS disjoint_parallel = make_lns(
        disjoint_parallel_env, disjoint_parallel_h, disjoint_parallel_neighbors);
    seed_disjoint_paths(disjoint_parallel);
    const std::string log = run_parallel(disjoint_parallel);

    assert_same_state(disjoint_reference, disjoint_parallel);
    assert(log.find("workers=2") != std::string::npos);
    assert(log.find("batch_size=2") != std::string::npos);
    assert(log.find("parallel_committed=2") != std::string::npos);
    assert(log.find("serial_reruns=0") != std::string::npos);
}

}  // namespace

int main() {
    configure_test_env();
    verify_conflicting_paths();
    verify_disjoint_paths();

    std::printf("fw_jacobi_test: ok\n");
    return 0;
}
