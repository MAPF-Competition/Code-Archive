#include "TaskScheduler.h"

// Use our custom scheduler with Hungarian algorithm + spatial-bucket sorted greedy
#include "../my_planner/my_scheduler.h"
#include "const.h"

void TaskScheduler::initialize(int preprocess_time_limit)
{
    // Give scheduler half of preprocessing time
    int limit = preprocess_time_limit/2;
    MyScheduler::initialize(limit, env);
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    // Adaptive time: spatial-bucket greedy is fast for all sizes,
    // but Hungarian (used for ≤400 agents) needs more time for the cost matrix.
    // The planner's anytime Frank-Wolfe benefits from every extra millisecond.
    int n = env->num_of_agents;
    int limit;
    if (n <= 200) {
        limit = time_limit / 5;      // tiny maps: scheduler trivial
    } else if (n <= 500) {
        limit = time_limit / 4;      // small-medium: Hungarian may run
    } else {
        limit = time_limit / 4;      // large: spatial greedy is fast, give planner 3/4
    }
    MyScheduler::plan(limit, proposed_schedule, env);
}
