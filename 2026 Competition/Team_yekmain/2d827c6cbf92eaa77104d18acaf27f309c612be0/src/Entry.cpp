#include "Entry.h"
#include "Tasks.h"
#include "utils.h"
#include "heuristics.h"
#include "runtime.h"

#include <algorithm>

// The initialize function will be called by competition system at the preprocessing stage.
// Implement the initialize functions of the planner and scheduler to load or compute auxiliary data.
// Note that, this function runs untill preprocess_time_limit (in milliseconds) is reached.
// This is an offline step, after it completes then evaluation begins.
void Entry::initialize(int preprocess_time_limit)
{
    DefaultPlanner::initialize_runtime(env);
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
    DefaultPlanner::initialize_runtime(env);
    RuntimeStats& stats = DefaultPlanner::get_runtime_stats(env);

    //call the task scheduler to assign tasks to agents
    auto scheduler_start = std::chrono::steady_clock::now();
    scheduler->plan(time_limit,proposed_schedule);
    auto scheduler_end = std::chrono::steady_clock::now();
    stats.last_scheduler_ms = static_cast<int>(std::chrono::duration_cast<milliseconds>(scheduler_end - scheduler_start).count());
    stats.total_scheduler_ms += stats.last_scheduler_ms;
    stats.scheduler_calls++;

    //then update the first unfinished errand/location of tasks for planner reference
    update_goal_locations(proposed_schedule);

    stats.last_assigned_tasks = static_cast<int>(std::count_if(proposed_schedule.begin(), proposed_schedule.end(), [](int task_id) {
        return task_id != -1;
    }));
    if (stats.last_assigned_tasks == 0 && !env->task_pool.empty())
    {
        stats.repeated_zero_assignment_episodes++;
    }
    if (stats.executor_ticks > 0 && stats.last_moving_agents == 0 && stats.last_assigned_tasks > 0)
    {
        stats.deadlock_episodes++;
    }

    //call the planner to compute the actions
    auto planner_start = std::chrono::steady_clock::now();
    planner->plan(time_limit,plan);
    auto planner_end = std::chrono::steady_clock::now();
    stats.last_planner_ms = static_cast<int>(std::chrono::duration_cast<milliseconds>(planner_end - planner_start).count());
    stats.total_planner_ms += stats.last_planner_ms;
    stats.planner_calls++;

    if (DefaultPlanner::profiling_enabled(env))
    {
        std::cout << "[Profile][Episode] t=" << env->curr_timestep
                  << " assigned=" << stats.last_assigned_tasks
                  << " scheduler_ms=" << stats.last_scheduler_ms
                  << " planner_ms=" << stats.last_planner_ms
                  << " waits_last_tick=" << stats.last_waiting_agents
                  << " movers_last_tick=" << stats.last_moving_agents
                  << " zero_assign_episodes=" << stats.repeated_zero_assignment_episodes
                  << std::endl;
    }

}

// Set the next goal locations for each agent based on the proposed schedule
void Entry::update_goal_locations(std::vector<int> & proposed_schedule)
{
    // record the proposed schedule so that we can tell the planner
    env->curr_task_schedule = proposed_schedule;

    // The first unfinished errand/location of each task is the next goal for the assigned agent.
    for (size_t i = 0; i < proposed_schedule.size(); i++)
    {
        env->goal_locations[i].clear();
        int t_id = proposed_schedule[i];
        if (t_id == -1)
            continue;

        auto task_it = env->task_pool.find(t_id);
        if (task_it == env->task_pool.end())
            continue;

        int i_loc = task_it->second.idx_next_loc;
        env->goal_locations[i].push_back({task_it->second.locations.at(i_loc), task_it->second.t_revealed});
    }
    return;
}
