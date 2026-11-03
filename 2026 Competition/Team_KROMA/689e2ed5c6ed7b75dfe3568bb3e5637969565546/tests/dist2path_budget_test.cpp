#include <chrono>
#include <iostream>
#include <vector>

#include "SharedEnv.h"
#include "heuristics.h"
#include "pibt.h"
#include "rng.h"

namespace DefaultPlanner {
PlannerRNG rng;
}

namespace {
int failures = 0;

void check(bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << message << std::endl;
        failures++;
    }
}
} // namespace

int main()
{
    SharedEnvironment env;
    env.rows = 1;
    env.cols = 64;
    env.map_name = "unit-line.map";
    env.map.assign(env.rows * env.cols, 0);

    DefaultPlanner::init_neighbor(&env);
    const auto typical_start = std::chrono::steady_clock::now();
    DefaultPlanner::begin_dist2path_episode(
        &env, typical_start + std::chrono::milliseconds(90));
    check(DefaultPlanner::get_dist2path_deadline() >
              typical_start + std::chrono::milliseconds(50),
          "expected default d2p reserve to preserve most of a typical 90ms planner budget");

    DefaultPlanner::begin_dist2path_episode(&env, TimePoint::max());

    DefaultPlanner::Traj path = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
    DefaultPlanner::Dist2Path dp;
    DefaultPlanner::init_dist_2_path(dp, &env, path);

    std::pair<int, int> source_to_path;
    check(DefaultPlanner::try_get_source_2_path(
              dp, &env, 4, &DefaultPlanner::global_neighbors, source_to_path),
          "expected d2p lookup to succeed before the budget is exhausted");
    check(dp.progress == 4, "expected lookup on path prefix edge to advance progress to 4");

    const int progress_before_reset = dp.progress;
    DefaultPlanner::reset_dist_2_path_cache(dp, &env, path);

    check(dp.progress == progress_before_reset,
          "expected d2p cache reset to preserve path progress");
    check(dp.dist2path.find(path[progress_before_reset]) != dp.dist2path.end(),
          "expected reset cache to seed from current progress");
    check(dp.dist2path.find(path[0]) == dp.dist2path.end(),
          "expected reset cache not to reseed stale path prefix");

    int dist = -1;
    DefaultPlanner::set_dist2path_deadline(
        std::chrono::steady_clock::now() - std::chrono::milliseconds(1));
    check(!DefaultPlanner::try_get_dist_2_path(
              dp, &env, env.cols - 1, &DefaultPlanner::global_neighbors, dist),
          "expected expired d2p deadline to force caller fallback");

    SharedEnvironment blocked_env;
    blocked_env.rows = 1;
    blocked_env.cols = 3;
    blocked_env.num_of_agents = 1;
    blocked_env.map_name = "blocked-line.map";
    blocked_env.map = {0, 1, 0};
    DefaultPlanner::init_neighbor(&blocked_env);
    DefaultPlanner::TrajLNS lns(
        &blocked_env, DefaultPlanner::global_heuristictable, DefaultPlanner::global_neighbors);
    lns.tasks[0] = 2;
    lns.trajs[0] = {0};
    DefaultPlanner::begin_dist2path_episode(&blocked_env, TimePoint::max());
    DefaultPlanner::init_dist_2_path(lns.traj_dists[0], &blocked_env, lns.trajs[0]);
    check(DefaultPlanner::get_gp_h(lns, 0, 2) == MAX_TIMESTEP,
          "expected completed unreachable d2p lookup to keep MAX_TIMESTEP instead of task fallback");

    if (failures != 0) return 1;
    std::cout << "dist2path_budget test passed" << std::endl;
    return 0;
}
