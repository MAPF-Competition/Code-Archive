#include "scheduler.h"
#include <algorithm>
#include <vector>

namespace DefaultPlanner{

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

const int GRID_K = 20;
std::vector<int> task_grid[GRID_K][GRID_K];

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    mt.seed(0);
}

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule,  SharedEnvironment* env)
{
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty()) return;

    std::vector<int> agents_to_assign(free_agents.begin(), free_agents.end());
    // Sort agents by ID to ensure a fixed, consistent priority order every tick.
    // This avoids the quality degradation seen with random shuffling on dense maps.
    std::sort(agents_to_assign.begin(), agents_to_assign.end());

    // Adaptive search: for scenarios where exhaustive search is fast, use it for maximum quality.
    // Only use the grid-based approximation for truly massive scenarios to avoid timeouts.
    bool use_grid = (free_agents.size() * free_tasks.size() > 5000000);

    if (!use_grid) {
        // Exhaustive greedy search (original baseline logic)
        for (int i : agents_to_assign) {
            if (std::chrono::steady_clock::now() > endtime) break;
            if (free_tasks.empty()) break;
            int min_task_i = -1;
            int min_task_makespan = INT_MAX;
            int count = 0;
            for (int t_id : free_tasks) {
                if (count % 20 == 0 && std::chrono::steady_clock::now() > endtime) break;
                int dist = 0;
                int c_loc = env->curr_states.at(i).location;
                for (int loc : env->task_pool.at(t_id).locations) {
                    dist += DefaultPlanner::get_h(env, c_loc, loc);
                    c_loc = loc;
                }
                if (dist < min_task_makespan) {
                    min_task_i = t_id;
                    min_task_makespan = dist;
                }
                count++;
            }
            if (min_task_i != -1) {
                proposed_schedule[i] = min_task_i;
                free_agents.erase(i);
                free_tasks.erase(min_task_i);
            }
        }
        return;
    }

    // Build spatial grid for tasks (re-building only if use_grid is true)
    for (int i = 0; i < GRID_K; i++)
        for (int j = 0; j < GRID_K; j++)
            task_grid[i][j].clear();

    for (int t_id : free_tasks) {
        int loc = env->task_pool.at(t_id).locations[0];
        int r = std::min(GRID_K - 1, (loc / env->cols) * GRID_K / env->rows);
        int c = std::min(GRID_K - 1, (loc % env->cols) * GRID_K / env->cols);
        task_grid[r][c].push_back(t_id);
    }

    for (int i : agents_to_assign)
    {
        if (std::chrono::steady_clock::now() > endtime) break;
        if (free_tasks.empty()) break;

        int agent_loc = env->curr_states.at(i).location;
        int ar = std::min(GRID_K - 1, (agent_loc / env->cols) * GRID_K / env->rows);
        int ac = std::min(GRID_K - 1, (agent_loc % env->cols) * GRID_K / env->cols);

        int best_t_id = -1;
        int min_dist = INT_MAX;

        // Spiral search in the grid
        for (int d = 0; d < GRID_K; d++) {
            // Safety timeout check inside spiral loops
            if (std::chrono::steady_clock::now() > endtime) break;

            for (int dr = -d; dr <= d; dr++) {
                for (int dc = -d; dc <= d; dc++) {
                    if (std::abs(dr) != d && std::abs(dc) != d) continue;
                    int r = ar + dr;
                    int c = ac + dc;
                    if (r >= 0 && r < GRID_K && c >= 0 && c < GRID_K) {
                        for (auto it = task_grid[r][c].begin(); it != task_grid[r][c].end(); ) {
                            int t_id = *it;
                            // Verify task is still free
                            if (free_tasks.find(t_id) == free_tasks.end()) {
                                it = task_grid[r][c].erase(it);
                                continue;
                            }
                            
                            int dist = 0;
                            int cur_l = agent_loc;
                            for (int l : env->task_pool.at(t_id).locations) {
                                dist += DefaultPlanner::get_h(env, cur_l, l);
                                cur_l = l;
                            }
                            if (dist < min_dist) {
                                min_dist = dist;
                                best_t_id = t_id;
                            }
                            ++it;
                        }
                    }
                }
            }
            if (best_t_id != -1) break;
        }

        if (best_t_id != -1) {
            proposed_schedule[i] = best_t_id;
            free_agents.erase(i);
            free_tasks.erase(best_t_id);
        }
    }
}
}
