#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include "sched_sota/sota_scheduler.h"

#include <cstdlib>
#include <string>

namespace {
// Default behavior uses the SOTA scheduler. Set SCHED_SOTA=default to force the
// exact upstream default scheduler everywhere (used for local A/B benchmarking).
inline bool use_default_scheduler()
{
    const char* m = std::getenv("SCHED_SOTA");
    return m != nullptr && std::string(m) == "default";
}
}  // namespace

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
    if (use_default_scheduler())
        DefaultPlanner::schedule_initialize(limit, env);
    else
        sched_sota::initialize(limit, env);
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
    if (use_default_scheduler())
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
    else
        sched_sota::plan(limit, proposed_schedule, env);
}
