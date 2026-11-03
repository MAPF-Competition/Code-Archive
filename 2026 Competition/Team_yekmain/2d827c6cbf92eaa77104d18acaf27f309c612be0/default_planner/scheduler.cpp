// Optimized scheduler with spatial bucketing and task age priority.
//
// Keeps persistent sets of free agents and free tasks across timesteps.
// Uses a spatial grid index to avoid O(agents x tasks) brute-force matching.
// Prefers older tasks (waiting longest) to prevent starvation.

#include "scheduler.h"
#include "runtime.h"
#include <algorithm>
#include <climits>

namespace DefaultPlanner{

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    mt.seed(0);
    return;
}

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule,  SharedEnvironment* env)
{
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    // Update persistent free sets with newly available agents and tasks
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty())
        return;

    const RuntimeConfig& cfg = get_runtime_config(env);

    // --- Spatial bucketing for fast task lookup ---
    const int bucket_size = std::max(4, cfg.scheduler_bucket_size);
    const int candidate_limit = std::max(4, cfg.scheduler_candidate_limit);
    const int grid_cols = (env->cols + bucket_size - 1) / bucket_size;
    const int grid_rows = (env->rows + bucket_size - 1) / bucket_size;
    const int grid_total = grid_rows * grid_cols;

    // Build spatial index: bucket -> list of task_ids
    // Use first errand location as the task's spatial position
    std::vector<std::vector<int>> task_buckets(grid_total);
    for (int t_id : free_tasks)
    {
        auto pool_it = env->task_pool.find(t_id);
        if (pool_it == env->task_pool.end() || pool_it->second.locations.empty())
            continue;
        int loc = pool_it->second.locations[0];
        int br = (loc / env->cols) / bucket_size;
        int bc = (loc % env->cols) / bucket_size;
        int bucket_idx = br * grid_cols + bc;
        if (bucket_idx >= 0 && bucket_idx < grid_total)
            task_buckets[bucket_idx].push_back(t_id);
    }

    // Collect free agents into a vector for ordered processing
    std::vector<int> agent_list(free_agents.begin(), free_agents.end());

    // Track which tasks have been assigned this round
    std::unordered_set<int> assigned_tasks;

    for (int agent_idx = 0; agent_idx < (int)agent_list.size(); agent_idx++)
    {
        if (std::chrono::steady_clock::now() > endtime)
            break;

        int i = agent_list[agent_idx];
        if (env->curr_task_schedule[i] != -1)
            continue;

        int agent_loc = env->curr_states[i].location;
        int ar = (agent_loc / env->cols) / bucket_size;
        int ac = (agent_loc % env->cols) / bucket_size;

        int best_task = -1;
        int best_score = INT_MAX;
        int max_ring = std::max(grid_rows, grid_cols);
        int candidates_seen = 0;

        for (int ring = 0; ring <= max_ring; ring++)
        {
            // Early termination: if we found a candidate and the ring distance
            // exceeds twice the best distance, no closer task exists
            if (best_task != -1 && ring * bucket_size > best_score * 2)
                break;

            // Scan all buckets at Manhattan ring distance
            for (int dr = -ring; dr <= ring; dr++)
            {
                for (int dc = -ring; dc <= ring; dc++)
                {
                    if (std::abs(dr) + std::abs(dc) != ring)
                        continue;
                    int br = ar + dr;
                    int bc = ac + dc;
                    if (br < 0 || bc < 0 || br >= grid_rows || bc >= grid_cols)
                        continue;

                    int bucket_idx = br * grid_cols + bc;
                    for (int t_id : task_buckets[bucket_idx])
                    {
                        if (assigned_tasks.count(t_id))
                            continue;

                        auto pool_it = env->task_pool.find(t_id);
                        if (pool_it == env->task_pool.end())
                            continue;

                        // Compute makespan: sum of heuristic distances through all errands
                        int dist = 0;
                        int c_loc = agent_loc;
                        for (int loc : pool_it->second.locations)
                        {
                            dist += DefaultPlanner::get_h(env, c_loc, loc);
                            c_loc = loc;
                        }

                        // Task age bonus: prefer tasks that have been waiting longer
                        int age = std::max(0, env->curr_timestep - pool_it->second.t_revealed);
                        int age_bonus = age / 50;
                        int score = dist - std::min(age_bonus * 2, dist / 3);
                        candidates_seen++;

                        if (score < best_score)
                        {
                            best_score = score;
                            best_task = t_id;
                        }
                    }
                }
            }

            // Candidate limit is a soft stop: finish the current ring before exiting.
            if (best_task != -1 && candidates_seen >= candidate_limit)
                break;

            // Timeout check per ring
            if (ring % 3 == 0 && std::chrono::steady_clock::now() > endtime)
                break;
        }

        // Assign the best task found
        if (best_task != -1)
        {
            proposed_schedule[i] = best_task;
            free_agents.erase(i);
            free_tasks.erase(best_task);
            assigned_tasks.insert(best_task);
        }
        else
        {
            proposed_schedule[i] = -1;
        }
    }
    return;
}
}
