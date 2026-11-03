#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include <cstdlib>

#include "maze/scheduler.hpp"
#include "maze/planner.hpp"
#include "room/scheduler.hpp"
#include "room/planner.hpp"
#include "warehouse/scheduler.hpp"
#include "warehouse/planner.hpp"
#include "iron/scheduler.hpp"
#include "iron/planner.hpp"
#include "game/scheduler.hpp"
#include "game/planner.hpp"
#include "random/scheduler.hpp"
#include "random/planner.hpp"
#include "city/scheduler.hpp"
#include "city/planner.hpp"

static inline bool use_maze_sched(SharedEnvironment* env) {
    return maze::handles(env) && !getenv("MAZE_SCHED_OFF");
}

static inline bool use_room_sched(SharedEnvironment* env) {
    return room::handles(env) && !getenv("ROOM_SCHED_OFF");
}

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
    if (use_maze_sched(env))
        maze::schedule_initialize(limit, env);
    else if (use_room_sched(env))
        room::schedule_initialize(limit, env);
    else if (warehouse::handles(env))
        warehouse::schedule_initialize(limit, env);
    else if (iron::handles(env))
        iron::schedule_initialize(preprocess_time_limit*4/5 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE, env);
    else if (game::handles(env))
        game::schedule_initialize(preprocess_time_limit*4/5 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE, env);
    else if (random_map::handles(env))
        random_map::schedule_initialize(preprocess_time_limit*4/5 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE, env);
    else if (city_map::handles(env))
        city_map::schedule_initialize(limit, env);
    else
        DefaultPlanner::schedule_initialize(limit, env);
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
    if (use_maze_sched(env))
        maze::schedule_plan(limit, proposed_schedule, env);
    else if (use_room_sched(env))
        room::schedule_plan(limit, proposed_schedule, env);
    else if (warehouse::handles(env))
        warehouse::schedule_plan(limit, proposed_schedule, env);
    else if (iron::handles(env))
        iron::schedule_plan(limit, proposed_schedule, env);
    else if (game::handles(env))
        game::schedule_plan(limit, proposed_schedule, env);
    else if (random_map::handles(env))
        random_map::schedule_plan(limit, proposed_schedule, env);
    else if (city_map::handles(env))
        city_map::schedule_plan(limit, proposed_schedule, env);
    else
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
}
