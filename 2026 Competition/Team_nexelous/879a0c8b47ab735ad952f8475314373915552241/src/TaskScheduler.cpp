#include "TaskScheduler.h"

#include "my_planner/scheduler.h"
#include "my_planner/const.h"

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit/2 - MyPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    MyPlanner::schedule_initialize(limit, env);
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    int limit = time_limit/2 - MyPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    MyPlanner::schedule_plan(limit, proposed_schedule, env);
}
