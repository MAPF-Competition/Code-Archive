#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"

#include <bridge/shared_env_bridge.hpp>
#include <algorithm>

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
    const int clamped_limit = std::max(0, limit);

    // Тест отключён → ничего не инициализируем. Default scheduler строит
    // heuristic table в schedule_initialize, на iron это секунды preprocess'а.
    // С dummy scheduler роботам никогда не будут назначены задачи (всегда -1),
    // и они будут стоять. См. также plan() ниже.
    if (straple::is_test_disabled(env)) {
        return;
    }

    if (straple::use_straple_scheduler(env)) {
        straple::init_from_shared_env(env, clamped_limit);
    } else {
        DefaultPlanner::schedule_initialize(clamped_limit, env);
    }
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
    const int clamped_limit = std::max(0, limit);

    // Тест отключён → dummy расписание: -1 для каждого агента (т.е. ни одной
    // задачи никому не назначено). Это легально для LoRR (см.
    // task_manager.update_tasks: agent с -1 — свободен).
    if (straple::is_test_disabled(env)) {
        if (static_cast<int>(proposed_schedule.size()) != env->num_of_agents) {
            proposed_schedule.assign(static_cast<size_t>(env->num_of_agents), -1);
        } else {
            for (int i = 0; i < env->num_of_agents; i++) {
                proposed_schedule[static_cast<size_t>(i)] = -1;
            }
        }
        return;
    }

    if (straple::use_straple_scheduler(env)) {
        straple::schedule_from_shared_env(clamped_limit, proposed_schedule, env);
    } else {
        DefaultPlanner::schedule_plan(clamped_limit, proposed_schedule, env);
    }
}
