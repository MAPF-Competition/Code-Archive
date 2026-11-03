#include "TaskScheduler.h"
#include "../my_planner/my_scheduler.h"
#include "const.h"

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit/2;
    MyScheduler::initialize(limit, env);
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    // Minimize scheduler time — planner's anytime FW is the #1 lever
    int n = env->num_of_agents;
    int limit;
    if (n <= 200) {
        limit = time_limit / 15;     // tiny: Hungarian instant
    } else if (n <= 1000) {
        limit = time_limit / 8;      // medium: still fast
    } else {
        limit = time_limit / 5;      // large: spatial greedy needs time
    }
    MyScheduler::plan(limit, proposed_schedule, env);
}
