#include "TaskScheduler.h"

#include "const.h"
#include "evaluation_map_switches.h"
#include "iron_sillm_runtime.h"
#include "lite_map_runtime.h"
#include "map_strategy.h"
#include "scheduler.h"
#include "lorr24_scheduler_adapter.h"

/**
 * Initializes the task scheduler with a given time limit for preprocessing.
 * 
 * This function prepares the task scheduler by allocating up to half of the given preprocessing time limit 
 * and adjust for a specified tolerance to account for potential timing errors. 
 * It ensures that initialization does not exceed the allocated time.
 * 
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 *
 */
void TaskScheduler::initialize(int preprocess_time_limit)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    if (DefaultPlanner::is_city_map(env))
    {
        LiteMapRuntime::initialize_scheduler(limit, env);
        return;
    }
    if (DefaultPlanner::is_warehouse_map(env) ||
        DefaultPlanner::is_orz_map(env))
    {
        DefaultPlanner::schedule_initialize(limit, env);
        return;
    }
    if (DefaultPlanner::is_iron_map(env))
    {
        IronSILLMRuntime::initialize_scheduler(limit, env);
        return;
    }

    LORR24SchedulerAdapter::initialize_runtime(env, limit);
}

/**
 * Plans a task schedule within a specified time limit.
 * 
 * This function schedules tasks by calling shedule_plan function in default planner with half of the given time limit,
 * adjusted for timing error tolerance. The planned schedule is output to the provided schedule vector.
 * 
 * @param time_limit The total time limit allocated for scheduling (in milliseconds).
 * @param proposed_schedule A reference to a vector that will be populated with the proposed schedule (next task id for each agent).
 */

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    if (DefaultPlanner::is_city_map(env))
    {
        LiteMapRuntime::plan_schedule(limit, proposed_schedule, env);
        return;
    }
    if (DefaultPlanner::is_warehouse_map(env) ||
        DefaultPlanner::is_orz_map(env))
    {
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
        return;
    }
    if (DefaultPlanner::is_iron_map(env))
    {
        IronSILLMRuntime::plan_schedule(limit, proposed_schedule, env);
        return;
    }

    LORR24SchedulerAdapter::plan_schedule(env, limit, proposed_schedule);
}
