#include "TaskScheduler.h"

#include "default_planner/scheduler.h"

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit/2;
    DefaultPlanner::schedule_initialize(limit, env);
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    int limit = time_limit/2;
    DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
}
