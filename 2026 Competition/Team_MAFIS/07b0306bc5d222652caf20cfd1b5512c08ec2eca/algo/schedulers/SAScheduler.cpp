#include "SAScheduler.h"
#include "heuristics.h"
#include "const.h"
#include <algorithm>
#include <cmath>
#include <climits>

void SAScheduler::initialize(SharedEnvironment* env, int preprocess_time_limit)
{
    DefaultPlanner::init_heuristics(env);
}

int SAScheduler::compute_assignment_cost(SharedEnvironment* env, int agent, int task)
{
    if (task == -1) return INT_MAX;
    auto it = env->task_pool.find(task);
    if (it == env->task_pool.end()) return INT_MAX;
    int dist = 0;
    int c_loc = env->curr_states[agent].location;
    for (int loc : it->second.locations)
    {
        dist += DefaultPlanner::get_h(env, c_loc, loc);
        c_loc = loc;
    }
    return dist;
}

void SAScheduler::plan(SharedEnvironment* env, int time_limit,
                        std::vector<int>& proposed_schedule)
{
    int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    TimePoint endtime = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(std::max(1, limit));

    // --- Track free agents and free tasks independently ---
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // Work on a local copy: proposed_schedule is read/written by main thread concurrently
    // We snapshot the current state, compute on local_schedule, and write back at the end.
    // For non-free agents, their assignments are managed by the main thread — don't touch them.
    std::vector<int> local_schedule(proposed_schedule.size(), -1);

    // --- Phase 1: Greedy nearest assignment ---
    std::vector<int> newly_assigned;

    auto it = free_agents.begin();
    while (it != free_agents.end())
    {
        if (std::chrono::steady_clock::now() > endtime)
            break;

        int agent = *it;
        int best_task = -1;
        int best_cost = INT_MAX;
        int count = 0;

        for (int tid : free_tasks)
        {
            if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime)
                break;

            auto pit = env->task_pool.find(tid);
            if (pit == env->task_pool.end()) continue;

            int dist = 0;
            int c_loc = env->curr_states[agent].location;
            for (int loc : pit->second.locations)
            {
                dist += DefaultPlanner::get_h(env, c_loc, loc);
                c_loc = loc;
            }
            if (dist < best_cost)
            {
                best_task = tid;
                best_cost = dist;
            }
            count++;
        }

        if (best_task != -1)
        {
            local_schedule[agent] = best_task;
            newly_assigned.push_back(agent);
            it = free_agents.erase(it);
            free_tasks.erase(best_task);
        }
        else
        {
            it++;
        }
    }

    // --- Phase 2: SA swap refinement on newly assigned agents (local only) ---
    if (newly_assigned.size() >= 2)
    {
        TimePoint sa_end = std::chrono::steady_clock::now() +
                           std::chrono::milliseconds(std::max(1, limit / 2));

        std::uniform_int_distribution<int> idx_dist(0, newly_assigned.size() - 1);
        std::uniform_real_distribution<double> uniform(0.0, 1.0);
        double temp = 50.0;
        const double alpha = 0.995;

        while (std::chrono::steady_clock::now() < sa_end)
        {
            int i1 = idx_dist(rng);
            int i2 = idx_dist(rng);
            if (i1 == i2) continue;

            int a1 = newly_assigned[i1];
            int a2 = newly_assigned[i2];
            int t1 = local_schedule[a1];
            int t2 = local_schedule[a2];
            if (t1 == -1 || t2 == -1) continue;

            int old_cost = compute_assignment_cost(env, a1, t1) +
                           compute_assignment_cost(env, a2, t2);
            int new_cost = compute_assignment_cost(env, a1, t2) +
                           compute_assignment_cost(env, a2, t1);
            int delta = new_cost - old_cost;

            if (delta < 0 || (temp > 0.001 && uniform(rng) < std::exp(-delta / temp)))
            {
                local_schedule[a1] = t2;
                local_schedule[a2] = t1;
            }

            temp *= alpha;
        }
    }

    // --- Write results: only for agents we assigned (newly_assigned) ---
    // Validate and commit. Other entries in proposed_schedule are untouched.
    for (int a : newly_assigned)
    {
        int tid = local_schedule[a];
        if (tid != -1 && env->task_pool.find(tid) != env->task_pool.end())
            proposed_schedule[a] = tid;
    }

    // Clear proposed_schedule for free agents that didn't get assigned
    for (int a : free_agents)
        proposed_schedule[a] = -1;
}
