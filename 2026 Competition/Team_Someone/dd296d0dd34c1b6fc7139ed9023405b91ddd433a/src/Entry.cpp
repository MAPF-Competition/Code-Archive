#include "Entry.h"
#include "Tasks.h"
#include "utils.h"
#include "heuristics.h"
#include <unordered_set>

namespace {
bool task_exists_in_snapshot(const SharedEnvironment* env, int task_id)
{
    return env != nullptr && task_id >= 0 && env->task_pool.find(task_id) != env->task_pool.end();
}

bool agent_is_free_in_snapshot(const SharedEnvironment* env, int agent_id)
{
    if (env == nullptr || agent_id < 0 || agent_id >= env->num_of_agents)
    {
        return true;
    }
    if (agent_id >= static_cast<int>(env->curr_task_schedule.size()))
    {
        return true;
    }
    const int task_id = env->curr_task_schedule[agent_id];
    if (!task_exists_in_snapshot(env, task_id))
    {
        return true;
    }
    const Task& task = env->task_pool.at(task_id);
    return task.idx_next_loc < 0 || task.idx_next_loc >= static_cast<int>(task.locations.size());
}

void sanitize_schedule_for_snapshot(const SharedEnvironment* env, std::vector<int>& schedule)
{
    if (env == nullptr)
    {
        schedule.clear();
        return;
    }

    if (static_cast<int>(schedule.size()) != env->num_of_agents)
    {
        schedule.resize(env->num_of_agents, -1);
    }

    std::unordered_set<int> reserved_tasks;

    // Busy agents must keep their snapshot task; they cannot be rescheduled safely
    // while a planner thread is running against that snapshot.
    for (int agent = 0; agent < env->num_of_agents; ++agent)
    {
        if (!agent_is_free_in_snapshot(env, agent))
        {
            const int task_id = env->curr_task_schedule[agent];
            schedule[agent] = task_exists_in_snapshot(env, task_id) ? task_id : -1;
            if (schedule[agent] >= 0)
            {
                reserved_tasks.insert(schedule[agent]);
            }
        }
    }

    for (int agent = 0; agent < env->num_of_agents; ++agent)
    {
        if (!agent_is_free_in_snapshot(env, agent))
        {
            continue;
        }

        const int task_id = schedule[agent];
        if (!task_exists_in_snapshot(env, task_id) || reserved_tasks.find(task_id) != reserved_tasks.end())
        {
            schedule[agent] = -1;
            continue;
        }
        reserved_tasks.insert(task_id);
    }
}

void publish_schedule_async_safe(const SharedEnvironment* env,
                                 const std::vector<int>& working_schedule,
                                 std::vector<int>& proposed_schedule)
{
    if (env == nullptr)
    {
        proposed_schedule = working_schedule;
        return;
    }

    if (static_cast<int>(proposed_schedule.size()) != env->num_of_agents)
    {
        proposed_schedule.assign(env->num_of_agents, -1);
    }

    // Only publish assignments for agents that were free in the planning snapshot.
    // For busy agents, keep the live shared value because the main thread may have
    // already observed task completion and reset them to -1 while planning was running.
    for (int agent = 0; agent < env->num_of_agents; ++agent)
    {
        if (agent_is_free_in_snapshot(env, agent))
        {
            proposed_schedule[agent] = working_schedule[agent];
        }
    }
}
}

// The initialize function will be called by competition system at the preprocessing stage.
// Implement the initialize functions of the planner and scheduler to load or compute auxiliary data.
// Note that, this function runs untill preprocess_time_limit (in milliseconds) is reached.
// This is an offline step, after it completes then evaluation begins.
void Entry::initialize(int preprocess_time_limit)
{
    scheduler->initialize(preprocess_time_limit);
    planner->initialize(preprocess_time_limit);
}

//The compute function will be called by competition system on each timestep.
//It computes:
//  1. a schedule that specifies which agent complete which task.
//  2. a next action that specifies how each agent should move in the next timestep.
//NB: the parameter time_limit is specified in milliseconds.
void Entry::compute(int time_limit, Plan & plan, std::vector<int> & proposed_schedule)
{
    std::vector<int> working_schedule = env->curr_task_schedule;
    if (static_cast<int>(working_schedule.size()) != env->num_of_agents)
    {
        working_schedule.assign(env->num_of_agents, -1);
    }

    // Compute scheduling against a private copy of the snapshot schedule. This avoids
    // publishing partial or stale assignments while the planner thread is still running.
    scheduler->plan(time_limit, working_schedule);
    sanitize_schedule_for_snapshot(env, working_schedule);

    // Then update the first unfinished errand/location of tasks for planner reference.
    update_goal_locations(working_schedule);

    // Call the planner to compute the actions.
    planner->plan(time_limit, plan);

    publish_schedule_async_safe(env, working_schedule, proposed_schedule);
}

// Set the next goal locations for each agent based on the proposed schedule
void Entry::update_goal_locations(std::vector<int> & proposed_schedule)
{
    if (static_cast<int>(env->goal_locations.size()) != env->num_of_agents)
    {
        env->goal_locations.resize(env->num_of_agents);
    }

    // Record the proposed schedule so that we can tell the planner.
    env->curr_task_schedule = proposed_schedule;

    // The first unfinished errand/location of each task is the next goal for the assigned agent.
    for (size_t i = 0; i < proposed_schedule.size(); i++)
    {
        env->goal_locations[i].clear();
        int t_id = proposed_schedule[i];
        if (t_id < 0)
        {
            continue;
        }

        auto task_it = env->task_pool.find(t_id);
        if (task_it == env->task_pool.end())
        {
            env->curr_task_schedule[i] = -1;
            continue;
        }

        const Task& task = task_it->second;
        if (task.idx_next_loc < 0 || task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            env->curr_task_schedule[i] = -1;
            continue;
        }

        env->goal_locations[i].push_back({task.locations.at(task.idx_next_loc), task.t_revealed});
    }
    return;
}
