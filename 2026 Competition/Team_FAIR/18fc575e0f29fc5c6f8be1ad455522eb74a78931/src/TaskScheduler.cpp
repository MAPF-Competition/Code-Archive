#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"

#include <chrono>
#include <limits>
#include <unordered_set>
#include <vector>

namespace
{

std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

bool task_finished(const Task& task)
{
    return task.idx_next_loc >= static_cast<int>(task.locations.size());
}

int estimate_task_distance(SharedEnvironment* env, int agent_id, int task_id)
{
    int dist = 0;
    int current = env->curr_states.at(agent_id).location;
    const Task& task = env->task_pool.at(task_id);

    for (int idx = task.idx_next_loc; idx < static_cast<int>(task.locations.size()); idx++)
    {
        const int next = task.locations[idx];
        dist += DefaultPlanner::get_h(env, current, next);
        current = next;
    }

    return dist;
}

} // namespace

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
    free_agents.clear();
    free_tasks.clear();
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
    // Give at most half of the entry budget to scheduling and leave the rest
    // for the default planner. This mirrors the start-kit wrapper policy.
    const int limit = std::max(0, time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    const TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

    if (proposed_schedule.size() != static_cast<size_t>(env->num_of_agents))
    {
        proposed_schedule.assign(env->num_of_agents, -1);
    }

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    std::unordered_set<int> reserved_tasks;
    reserved_tasks.reserve(proposed_schedule.size() + env->curr_task_schedule.size());
    for (int task_id : proposed_schedule)
    {
        if (task_id != -1)
        {
            reserved_tasks.insert(task_id);
        }
    }
    for (int task_id : env->curr_task_schedule)
    {
        if (task_id != -1)
        {
            reserved_tasks.insert(task_id);
        }
    }

    std::vector<int> free_agents;
    free_agents.reserve(::free_agents.size());
    for (auto it = ::free_agents.begin(); it != ::free_agents.end();)
    {
        const int agent_id = *it;
        if (agent_id < 0 || agent_id >= env->num_of_agents ||
            env->curr_task_schedule[agent_id] != -1 || proposed_schedule[agent_id] != -1)
        {
            it = ::free_agents.erase(it);
            continue;
        }
        free_agents.push_back(agent_id);
        ++it;
    }

    std::vector<int> available_tasks;
    available_tasks.reserve(::free_tasks.size());
    for (auto it = ::free_tasks.begin(); it != ::free_tasks.end();)
    {
        const int task_id = *it;
        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end())
        {
            it = ::free_tasks.erase(it);
            continue;
        }
        const Task& task = task_it->second;
        if (task_finished(task) || task.idx_next_loc > 0 ||
            task.agent_assigned != -1 || reserved_tasks.find(task_id) != reserved_tasks.end())
        {
            it = ::free_tasks.erase(it);
            continue;
        }
        available_tasks.push_back(task_id);
        ++it;
    }

    for (int agent_id : free_agents)
    {
        if (std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        int best_task = -1;
        int best_dist = std::numeric_limits<int>::max();
        int checked = 0;

        for (int task_id : available_tasks)
        {
            if (reserved_tasks.find(task_id) != reserved_tasks.end())
            {
                continue;
            }
            if (checked % 10 == 0 && std::chrono::steady_clock::now() > endtime)
            {
                break;
            }

            const int dist = estimate_task_distance(env, agent_id, task_id);
            if (dist < best_dist)
            {
                best_dist = dist;
                best_task = task_id;
            }
            checked++;
        }

        if (best_task == -1)
        {
            continue;
        }

        proposed_schedule[agent_id] = best_task;
        reserved_tasks.insert(best_task);
        ::free_tasks.erase(best_task);
        ::free_agents.erase(agent_id);
    }
}
