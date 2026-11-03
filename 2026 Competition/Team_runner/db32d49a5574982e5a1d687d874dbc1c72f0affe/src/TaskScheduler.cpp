#include "TaskScheduler.h"

#include <algorithm>
#include <chrono>

#include "custom_scheduler/settings.h"
#include "default_planner/const.h"
#include "default_planner/scheduler.h"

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
#ifdef ENABLE_DEFAULT_SCHEDULER
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);
#else
    my_scheduler.initialize();
#endif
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
    if (proposed_schedule.size() != static_cast<size_t>(env->num_of_agents))
    {
        proposed_schedule.assign(env->num_of_agents, -1);
    }

#ifdef ENABLE_DEFAULT_SCHEDULER
    //give at most half of the entry time_limit to scheduler;
    //-SCHEDULER_TIMELIMIT_TOLERANCE for timing error tolerance
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
#else
    const bool full_stack_ablation = CustomScheduler::get_ablation_mode() == CustomScheduler::AblationMode::FULL_STACK;
    const int effective_limit = std::max(0, time_limit - CustomScheduler::SCHEDULER_TIMELIMIT_TOLERANCE);
    const TimePoint planner_deadline = env->plan_start_time + milliseconds(effective_limit);
    const auto phase_budget = std::chrono::milliseconds(
        CustomScheduler::SCHEDULER_REBUILD_DP_TIME +
        CustomScheduler::SCHEDULER_LAZY_SOLVE_TIME +
        CustomScheduler::SCHEDULER_LNS_SOLVE_TIME);
    const TimePoint phase_budget_deadline = std::chrono::steady_clock::now() + phase_budget;
    const TimePoint end_time = full_stack_ablation ?
        std::min(planner_deadline, phase_budget_deadline) :
        phase_budget_deadline;

    const std::vector<int> schedule_snapshot = proposed_schedule;
    std::vector<int> next_schedule = proposed_schedule;
    if (next_schedule.size() != static_cast<size_t>(env->num_of_agents))
    {
        next_schedule.assign(env->num_of_agents, -1);
    }
    for (int agent_id = 0; agent_id < env->num_of_agents; ++agent_id)
    {
        if (agent_id < static_cast<int>(env->curr_task_schedule.size()))
        {
            next_schedule[agent_id] = env->curr_task_schedule[agent_id];
        }
    }

    if (full_stack_ablation &&
        (effective_limit == 0 ||
        planner_deadline <= std::chrono::steady_clock::now() ||
        end_time <= std::chrono::steady_clock::now()))
    {
        my_scheduler.record_budget_short_circuit(
            CustomScheduler::SchedulerBudgetMode::FAST_RETURN,
            CustomScheduler::SchedulerBudgetReason::PLANNER_DEADLINE,
            0);
    }
    else
    {
        my_scheduler.plan(end_time, next_schedule);
    }

    for (int agent_id = 0; agent_id < env->num_of_agents; ++agent_id)
    {
        if (proposed_schedule[agent_id] == schedule_snapshot[agent_id])
        {
            proposed_schedule[agent_id] = next_schedule[agent_id];
        }
    }
#endif
}
