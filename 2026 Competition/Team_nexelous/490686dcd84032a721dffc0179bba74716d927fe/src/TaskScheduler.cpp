#include "TaskScheduler.h"

#include "adaptive_scheduler.h"
#include "heap_scheduler.h"
#include "my_scheduler.h"
#include "congestion_scheduler.h"
#include "scheduler.h"
#include "const.h"

#define SCHEDULER_ADAPTIVE

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
#if defined(SCHEDULER_ADAPTIVE)
    AdaptiveScheduler::schedule_initialize(limit, env);
#elif defined(SCHEDULER_HEAP)
    HeapScheduler::schedule_initialize(limit, env);
#elif defined(SCHEDULER_HUNGARIAN)
    MyScheduler::schedule_initialize(limit, env);
#elif defined(SCHEDULER_CONGESTION)
    CongestionScheduler::schedule_initialize(limit, env);
#else
    DefaultPlanner::schedule_initialize(limit, env);
#endif
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
#if defined(SCHEDULER_ADAPTIVE)
    AdaptiveScheduler::schedule_plan(limit, proposed_schedule, env);
#elif defined(SCHEDULER_HEAP)
    HeapScheduler::schedule_plan(limit, proposed_schedule, env);
#elif defined(SCHEDULER_HUNGARIAN)
    MyScheduler::schedule_plan(limit, proposed_schedule, env);
#elif defined(SCHEDULER_CONGESTION)
    CongestionScheduler::schedule_plan(limit, proposed_schedule, env);
#else
    DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
#endif
}
