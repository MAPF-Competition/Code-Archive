#include "Entry.h"
#include "Tasks.h"
#include "utils.h"
#include "heuristics.h"

#include <Objects/Basic/time.hpp>
#include <Objects/Environment/environment.hpp>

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
    // Debug: log current shared env before scheduling for early timesteps
    if (env && env->curr_timestep <= 25) {
        std::ostringstream oss;
        oss << "[DEBUG] timestep=" << env->curr_timestep << " curr_task_schedule:";
        for (auto &t: env->curr_task_schedule) oss << t << ",";
        oss << " task_pool(open tasks: id->agent_assigned,idx_next_loc):";
        for (const auto &kv: env->task_pool) {
            oss << "[" << kv.first << ":" << kv.second.agent_assigned << "," << kv.second.idx_next_loc << "]";
        }
        std::cerr << oss.str() << std::endl;
    }

    //call the task scheduler to assign tasks to agents
    scheduler->plan(time_limit,proposed_schedule);

    //then update the first unfinished errand/location of tasks for planner reference
    update_goal_locations(proposed_schedule);
    
    //call the planner to compute the actions
    planner->plan(time_limit,plan);

}

// Set the next goal locations for each agent based on the proposed schedule
void Entry::update_goal_locations(std::vector<int> & proposed_schedule)
{
    if (!env)
    {
        return;
    }

    std::vector<int> sanitized_schedule = proposed_schedule;

    // Drop stale task ids before committing them to the shared environment.
    // The planner can return after a task has already finished, so we must
    // validate against the current authoritative task pool here.
    for (size_t i = 0; i < sanitized_schedule.size(); i++)
    {
        const int t_id = sanitized_schedule[i];
        if (t_id == -1)
        {
            continue;
        }

        const auto task_it = env->task_pool.find(t_id);
        if (task_it == env->task_pool.end())
        {
            sanitized_schedule[i] = -1;
            continue;
        }

        const auto &task = task_it->second;
        if (task.idx_next_loc < 0 || task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            sanitized_schedule[i] = -1;
            continue;
        }

        if (task.agent_assigned != -1 && task.agent_assigned != static_cast<int>(i))
        {
            sanitized_schedule[i] = -1;
            continue;
        }
    }

    // Record the sanitized schedule so the planner sees the latest accepted assignments.
    env->curr_task_schedule = sanitized_schedule;

    // The first unfinished errand/location of each task is the next goal for the assigned agent.
    for (size_t i = 0; i < sanitized_schedule.size(); i++)
    {
        env->goal_locations[i].clear();
        int t_id = sanitized_schedule[i];
        if (t_id == -1)
            continue;

        const auto task_it = env->task_pool.find(t_id);
        if (task_it == env->task_pool.end())
        {
            continue;
        }

        const auto &task = task_it->second;
        const int i_loc = task.idx_next_loc;
        if (i_loc < 0 || i_loc >= static_cast<int>(task.locations.size()))
        {
            continue;
        }

        env->goal_locations[i].push_back({task.locations.at(i_loc), task.t_revealed});
    }
    return;
}