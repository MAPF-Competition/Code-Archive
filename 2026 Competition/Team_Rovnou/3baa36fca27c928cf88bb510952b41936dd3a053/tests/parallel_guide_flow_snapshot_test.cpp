// Characterization tests for the guide-path parallel batch builder.
//
// The production regression on iron_mini was not "PIBT picked a worse local
// successor"; logs showed rank=1/hgap=0. The failing layer was guide-path
// supply: parallel batches searched agents against one stale flow snapshot,
// then applied all flow updates after the batch. The sequential loop
// applies flow after every agent, so later opposite-direction agents can route
// around the newly reserved corridor.

#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <unordered_map>
#include <vector>

#include "SharedEnv.h"
#include "TrajLNS.h"
#include "heuristics.h"
#include "../src/dp_fork/flow.h"
#include "../src/dp_fork/parallel_guide.h"

namespace {

SharedEnvironment make_direct_with_detours_env() {
    // A short direct corridor and two longer detours connect the side portals:
    //
    //   0 1 2 3 4
    //   5 6 7 8 9
    //  10 11 12 13 14
    //
    // Agents start at 5 and 9 with swapped goals. The empty-flow shortest path
    // is the middle corridor. If the second search sees the first one's middle
    // flow, the opposite-direction flow penalty makes a longer detour cheaper.
    // If both searches see the same empty snapshot, both choose the middle.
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

enum class Corridor {
    Top,
    Middle,
    Bottom,
    Unknown,
};

Corridor corridor_of(const std::vector<int>& traj) {
    bool top = false;
    bool bottom = false;
    for (int loc : traj) {
        const int row = loc / 5;
        if (row == 0) top = true;
        if (row == 2) bottom = true;
    }
    if (!top && !bottom) return Corridor::Middle;
    if (top == bottom) return Corridor::Unknown;
    return top ? Corridor::Top : Corridor::Bottom;
}

bool same_corridor(const DefaultPlanner::TrajLNS& lns) {
    const Corridor a = corridor_of(lns.trajs[0]);
    const Corridor b = corridor_of(lns.trajs[1]);
    assert(a != Corridor::Unknown);
    assert(b != Corridor::Unknown);
    return a == b;
}

std::vector<std::vector<int>> traj_snapshot(
        const DefaultPlanner::TrajLNS& lns) {
    return lns.trajs;
}

DefaultPlanner::TrajLNS run_sequential(SharedEnvironment& env) {
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heuristics;
    DefaultPlanner::Neighbors neighbors;
    DefaultPlanner::TrajLNS lns = make_lns(env, heuristics, neighbors);
    const TimePoint deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    for (int i = 0; i < env.num_of_agents; ++i) {
        assert(DPFork::update_traj(lns, i, &deadline));
    }
    return lns;
}

DefaultPlanner::TrajLNS run_deferred_batch(SharedEnvironment& env) {
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heuristics;
    DefaultPlanner::Neighbors neighbors;
    DefaultPlanner::TrajLNS lns = make_lns(env, heuristics, neighbors);
    const std::vector<bool> require(env.num_of_agents, true);
    const std::vector<int> order = {0, 1};
    const TimePoint deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    const int built = DPFork::parallel_update_guide_paths(
        lns, require, deadline, &order);
    assert(built == env.num_of_agents);
    return lns;
}

}  // namespace

int main() {
    // Force the batch path to compute both agents before any flow is applied.
    // Two workers exercise the production multi-thread path while keeping the
    // batch small enough for a deterministic characterization test.
    setenv("LORR_GUIDE_PAR_T", "2", 1);
    setenv("LORR_GUIDE_PAR_BATCH", "2", 1);
    std::srand(0);
    SharedEnvironment seq_env = make_direct_with_detours_env();
    DefaultPlanner::TrajLNS seq = run_sequential(seq_env);
    assert(corridor_of(seq.trajs[0]) == Corridor::Middle);
    assert(corridor_of(seq.trajs[1]) != Corridor::Middle);
    assert(!same_corridor(seq));

    std::srand(0);
    SharedEnvironment batch_env = make_direct_with_detours_env();
    DefaultPlanner::TrajLNS batch = run_deferred_batch(batch_env);
    assert(corridor_of(batch.trajs[0]) == Corridor::Middle);
    assert(corridor_of(batch.trajs[1]) == Corridor::Middle);
    assert(same_corridor(batch));

    const std::vector<std::vector<int>> expected = traj_snapshot(batch);
    for (unsigned seed = 1; seed <= 16; ++seed) {
        std::srand(seed);
        SharedEnvironment repeat_env = make_direct_with_detours_env();
        DefaultPlanner::TrajLNS repeat = run_deferred_batch(repeat_env);
        assert(traj_snapshot(repeat) == expected);
    }

    std::printf("parallel_guide_flow_snapshot_test: ok\n");
    return 0;
}
