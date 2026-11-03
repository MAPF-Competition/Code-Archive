// Regression test for the guide_par heuristic-map pre-warm race fix.
//
// The parallel guide workers call astar with lns.heuristics[goal]. If missing
// goal entries are created inside workers, distinct-goal insertions can race on
// the shared unordered_map bucket array. The builder must therefore create the
// required goal entries single-threaded before the parallel phase starts.
#include <cassert>
#include <chrono>
#include <cstdio>
#include <unordered_map>
#include <vector>

#include "SharedEnv.h"
#include "TrajLNS.h"
#include "../src/dp_fork/parallel_guide.h"

namespace {

SharedEnvironment make_env(int agents) {
    SharedEnvironment env;
    env.rows = 8;
    env.cols = 8;
    env.map.assign(static_cast<std::size_t>(env.rows * env.cols), 0);
    env.num_of_agents = agents;
    return env;
}

void test_astar_quantum_aborts_without_replacing_trajectory() {
    SharedEnvironment env = make_env(1);
    DefaultPlanner::init_neighbor(&env);
    DefaultPlanner::Neighbors neighbors = DefaultPlanner::global_neighbors;
    std::vector<DPFork::Int4> flow(env.map.size());
    DefaultPlanner::HeuristicTable heuristic;
    DefaultPlanner::MemoryPool memory(static_cast<int>(env.map.size()));
    DefaultPlanner::Traj trajectory = {7, 15, 23};
    const DefaultPlanner::Traj previous_trajectory = trajectory;
    const guide_astar_quantum::Control control(1);
    std::optional<guide_astar_quantum::AttemptReceipt> receipt;
    const TimePoint deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(1);

    const DefaultPlanner::s_node node = DPFork::astar(
        &env, flow, heuristic, trajectory, memory, 0, 63, &neighbors,
        &deadline, nullptr, -1, -1, nullptr, &control, &receipt);

    assert(node.id == -1);
    assert(trajectory == previous_trajectory);
    assert(receipt.has_value());
    assert(receipt->outcome ==
           guide_astar_quantum::AttemptOutcome::quantum_aborted);
    assert(receipt->expanded == 1);
}

}  // namespace

int main() {
    test_astar_quantum_aborts_without_replacing_trajectory();

    constexpr int kAgents = 16;
    SharedEnvironment env = make_env(kAgents);
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heuristics;
    DefaultPlanner::Neighbors neighbors;
    DefaultPlanner::TrajLNS lns(&env, heuristics, neighbors);

    std::vector<bool> require(kAgents, true);
    for (int i = 0; i < kAgents; ++i) {
        lns.tasks[i] = i;
    }

    const TimePoint expired =
        std::chrono::steady_clock::now() - std::chrono::seconds(1);
    const int built = DPFork::parallel_update_guide_paths(
        lns, require, expired, nullptr);

    assert(built == 0);
    assert(heuristics.size() == static_cast<std::size_t>(kAgents));
    for (int goal = 0; goal < kAgents; ++goal) {
        assert(heuristics.find(goal) != heuristics.end());
    }

    std::printf("parallel_guide_prewarm_test: OK\n");
    return 0;
}
