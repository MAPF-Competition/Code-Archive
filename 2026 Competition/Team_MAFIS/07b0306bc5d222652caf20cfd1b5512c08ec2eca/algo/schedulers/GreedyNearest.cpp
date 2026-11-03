#include "GreedyNearest.h"
#include "scheduler.h"
#include "const.h"

void GreedyNearest::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    int limit = preprocess_time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);
}

void GreedyNearest::plan(SharedEnvironment* env, int time_limit,
                          std::vector<int>& proposed_schedule)
{
    int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
}
