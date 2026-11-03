#include "planner.h"
#include "const.h"
#include "lacam.h"
#include "default_planner/heuristics.h"
#include <chrono>
#include <algorithm>

namespace MyPlanner
{
    static LaCAM* lacam = nullptr;

    void initialize(int preprocess_time_limit, SharedEnvironment* env)
    {
        DefaultPlanner::init_heuristics(env);
        DefaultPlanner::init_neighbor(env);
        if (lacam) delete lacam;
        lacam = new LaCAM(env);
    }

    void plan(int time_limit, std::vector<std::vector<Action>>& actions,
              SharedEnvironment* env, int num_steps)
    {
        int limit = time_limit - std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - env->plan_start_time).count()
            - PLANNER_TIMELIMIT_TOLERANCE;

        if (limit < 1) limit = 1;

        lacam->plan(limit, actions, num_steps);
    }
}
