#include "Entry.h"
#include "Tasks.h"
#include "utils.h"
#include "heuristics.h"
#include "map_strategy.h"

namespace {

int wait_plan_horizon(const SharedEnvironment* env)
{
    if (env == nullptr || env->action_time <= 0 || env->max_counter <= 0)
        return 1;
    return std::max(1, env->min_planner_communication_time /
                           (env->action_time * env->max_counter) + 1);
}

void fill_wait_only_plan(SharedEnvironment* env,
                         Plan& plan,
                         std::vector<int>& proposed_schedule)
{
    proposed_schedule.assign(env->num_of_agents, -1);
    env->curr_task_schedule = proposed_schedule;
    env->goal_locations.assign(env->num_of_agents, {});
    plan.actions.assign(
        env->num_of_agents,
        std::vector<Action>(wait_plan_horizon(env), Action::W));
}

void sanitize_proposed_schedule(SharedEnvironment* env,
                                std::vector<int>& proposed_schedule)
{
    if (env == nullptr)
        return;

    proposed_schedule.resize(env->num_of_agents, -1);
    std::unordered_map<int, int> chosen_task_to_agent;

    for (int agent = 0; agent < env->num_of_agents; ++agent)
    {
        const int current_task =
            agent < static_cast<int>(env->curr_task_schedule.size())
                ? env->curr_task_schedule[agent]
                : -1;
        if (current_task < 0)
            continue;

        const auto current_it = env->task_pool.find(current_task);
        if (current_it == env->task_pool.end() ||
            current_it->second.t_completed >= 0 ||
            current_it->second.idx_next_loc <= 0 ||
            current_it->second.idx_next_loc >=
                static_cast<int>(current_it->second.locations.size()))
        {
            continue;
        }

        proposed_schedule[agent] = current_task;
        chosen_task_to_agent[current_task] = agent;
    }

    for (int agent = 0; agent < env->num_of_agents; ++agent)
    {
        const int current_task =
            agent < static_cast<int>(env->curr_task_schedule.size())
                ? env->curr_task_schedule[agent]
                : -1;
        const auto current_it = env->task_pool.find(current_task);
        const bool current_task_opened =
            current_task >= 0 &&
            current_it != env->task_pool.end() &&
            current_it->second.t_completed < 0 &&
            current_it->second.idx_next_loc > 0 &&
            current_it->second.idx_next_loc <
                static_cast<int>(current_it->second.locations.size());
        if (current_task_opened)
            continue;

        const int task_id = proposed_schedule[agent];
        if (task_id < 0)
            continue;

        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() ||
            task_it->second.t_completed >= 0 ||
            task_it->second.idx_next_loc < 0 ||
            task_it->second.idx_next_loc >=
                static_cast<int>(task_it->second.locations.size()))
        {
            proposed_schedule[agent] = -1;
            continue;
        }

        if (task_it->second.idx_next_loc > 0 &&
            task_it->second.agent_assigned != agent)
        {
            proposed_schedule[agent] = -1;
            continue;
        }

        const auto chosen_it = chosen_task_to_agent.find(task_id);
        if (chosen_it != chosen_task_to_agent.end() &&
            chosen_it->second != agent)
        {
            proposed_schedule[agent] = -1;
            continue;
        }

        chosen_task_to_agent[task_id] = agent;
    }
}

} // namespace

// The initialize function will be called by competition system at the preprocessing stage.
// Implement the initialize functions of the planner and scheduler to load or compute auxiliary data.
// Note that, this function runs untill preprocess_time_limit (in milliseconds) is reached.
// This is an offline step, after it completes then evaluation begins.
void Entry::initialize(int preprocess_time_limit)
{
    if (!DefaultPlanner::is_map_enabled_for_evaluation(env))
        return;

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
    if (!DefaultPlanner::is_map_enabled_for_evaluation(env))
    {
        fill_wait_only_plan(env, plan, proposed_schedule);
        return;
    }

    //call the task scheduler to assign tasks to agents
    scheduler->plan(time_limit,proposed_schedule);
    sanitize_proposed_schedule(env, proposed_schedule);

    //then update the first unfinished errand/location of tasks for planner reference
    update_goal_locations(proposed_schedule);
    
    //call the planner to compute the actions
    planner->plan(time_limit,plan);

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

        const auto task_it = env->task_pool.find(t_id);
        if (task_it == env->task_pool.end())
        {
            proposed_schedule[i] = -1;
            continue;
        }

        const Task& task = task_it->second;
        const int i_loc = task.idx_next_loc;
        if (i_loc < 0 || i_loc >= static_cast<int>(task.locations.size()))
        {
            proposed_schedule[i] = -1;
            continue;
        }

        env->goal_locations[i].push_back({task.locations[i_loc], task.t_revealed});
    }
    return;
}
