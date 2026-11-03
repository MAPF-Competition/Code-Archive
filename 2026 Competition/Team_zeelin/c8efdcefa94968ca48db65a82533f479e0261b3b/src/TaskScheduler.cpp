#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include "heuristics.h"

// Load balancing penalty: each agent already assigned to a task in this
// planning call adds this much to the makespan, spreading agents across
// different tasks/areas to reduce congestion.
static const int LOAD_PENALTY = 10;

// Persistent free agents/tasks across planning calls (same semantics as
// the default planner's internal free_agents/free_tasks).
static std::unordered_set<int> sched_free_agents;
static std::unordered_set<int> sched_free_tasks;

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
    DefaultPlanner::schedule_initialize(limit, env);
}

/**
 * Plans a task schedule within a specified time limit.
 *
 * Uses a greedy heuristic with load balancing: each free agent picks the task
 * with minimum (makespan + load_penalty). This spreads agents across tasks
 * rather than having many swarm the same nearby task.
 *
 * @param time_limit The total time limit allocated for scheduling (in milliseconds).
 * @param proposed_schedule A reference to a vector that will be populated with the proposed schedule (next task id for each agent).
 */
void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    // Accumulate newly free agents and newly revealed tasks (persistent across calls)
    sched_free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    sched_free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // Recover abandoned tasks: tasks assigned to agents who never opened them
    // (idx_next_loc == 0). These were erased from sched_free_tasks on assignment
    // but the agent was later reassigned, making the task permanently invisible.
    for (auto & kv : env->task_pool)
    {
        int t_id = kv.first;
        if (sched_free_tasks.count(t_id))
            continue; // still in free pool

        Task & task = kv.second;
        if (task.idx_next_loc > 0)
            continue; // already opened by an agent, can't be reassigned

        if (task.agent_assigned == -1)
            continue; // not assigned to anyone

        // Check if the assigned agent still has this task in their schedule
        int agent = task.agent_assigned;
        if (agent >= 0 && agent < (int)env->curr_task_schedule.size()
            && env->curr_task_schedule[agent] == t_id)
            continue; // still actively assigned

        // Task was assigned, agent never opened it, and agent is no longer assigned to it.
        // Re-add to free pool so other agents can pick it up.
        sched_free_tasks.insert(t_id);
    }

    // Track how many agents have been assigned to each task in this planning call
    std::unordered_map<int, int> task_load;

    int min_task_i, min_task_makespan, dist, c_loc, count, adjusted;

    // Iterate over free agents, assigning each the best available task
    auto it = sched_free_agents.begin();
    while (it != sched_free_agents.end())
    {
        if (std::chrono::steady_clock::now() > endtime)
            break;

        int i = *it;
        assert(env->curr_task_schedule[i] == -1);

        min_task_i = -1;
        min_task_makespan = INT_MAX;
        count = 0;

        for (int t_id : sched_free_tasks)
        {
            if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime)
                break;

            dist = 0;
            c_loc = env->curr_states.at(i).location;
            for (int loc : env->task_pool[t_id].locations) {
                dist += DefaultPlanner::get_h(env, c_loc, loc);
                c_loc = loc;
            }

            // Apply load balancing penalty
            int load = task_load.count(t_id) ? task_load[t_id] : 0;
            adjusted = dist + load * LOAD_PENALTY;

            if (adjusted < min_task_makespan) {
                min_task_i = t_id;
                min_task_makespan = adjusted;
            }
            count++;
        }

        if (min_task_i != -1) {
            proposed_schedule[i] = min_task_i;
            task_load[min_task_i]++;
            it = sched_free_agents.erase(it);
            sched_free_tasks.erase(min_task_i);
        } else {
            proposed_schedule[i] = -1;
            it++;
        }
    }
}
