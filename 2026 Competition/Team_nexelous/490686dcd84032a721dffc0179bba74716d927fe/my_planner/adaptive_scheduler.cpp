#include "adaptive_scheduler.h"
#include "preprocess.h"

#include <algorithm>
#include <climits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace AdaptiveScheduler {

struct AgentTask {
    int task_id = -1;
    int min_task_dist = 0;
    int assign_moment = 0;
    int jam_when_assign = 0;
};
static std::vector<AgentTask> agent_task;
static double jam_coefficient = 0.0;
static int num_task_finished = 0;
static double total_min_span = 0.0;
static double total_real_duration = 0.0;
static double total_jam = 0.0;

static std::unordered_set<int> free_agents;
static std::unordered_set<int> free_tasks;

static const int REGION_SIZE = 12;

int jam_count(SharedEnvironment* env, int loc) {
    int px = loc % env->cols;
    int py = loc / env->cols;
    int rx = px / REGION_SIZE;
    int ry = py / REGION_SIZE;
    int count = 0;
    for (int j = 0; j < env->num_of_agents; ++j) {
        int oloc = env->curr_states[j].location;
        int ox = oloc % env->cols;
        int oy = oloc / env->cols;
        if (ox / REGION_SIZE == rx && oy / REGION_SIZE == ry)
            count++;
    }
    return count;
}

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env) {
    Preprocess::init_distance_table(preprocess_time_limit, env);
    agent_task.resize(env->num_of_agents);
    jam_coefficient = 0.0;
    num_task_finished = 0;
    total_min_span = 0.0;
    total_real_duration = 0.0;
    total_jam = 0.0;
}

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule,
                   SharedEnvironment* env) {
    TimePoint endtime =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    // Adaptive γ update from completed tasks
    for (int a : env->new_freeagents) {
        if (agent_task[a].task_id != -1) {
            num_task_finished++;
            total_min_span += agent_task[a].min_task_dist;
            total_real_duration += env->curr_timestep - agent_task[a].assign_moment;
            total_jam += agent_task[a].jam_when_assign;
        }
        agent_task[a].task_id = -1;
    }
    if (num_task_finished > 0 && total_jam > 0)
        jam_coefficient = (total_real_duration - total_min_span) / total_jam;

    // Accumulate free agents/tasks (same as default scheduler)
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty())
        return;

    // Simple greedy with congestion-aware cost
    auto it = free_agents.begin();
    while (it != free_agents.end()) {
        if (std::chrono::steady_clock::now() > endtime) break;

        int a = *it;
        int best_t = -1;
        int best_cost = INT_MAX;
        int start_loc = env->curr_states[a].location;
        int best_dist = 0;
        int best_jam = 0;

        for (int t_id : free_tasks) {
            int dist = 0;
            int c_loc = start_loc;
            for (int loc : env->task_pool[t_id].locations) {
                dist += Preprocess::get_distance(env, c_loc, loc);
                c_loc = loc;
            }
            int jam = jam_count(env, env->task_pool[t_id].locations[0]);
            int cost = dist + static_cast<int>(jam * jam_coefficient);

            if (cost < best_cost) {
                best_cost = cost;
                best_t = t_id;
                best_dist = dist;
                best_jam = jam;
            }
        }

            if (best_t != -1) {
                proposed_schedule[a] = best_t;
                free_agents.erase(it++);
                free_tasks.erase(best_t);

                agent_task[a].task_id = best_t;
                agent_task[a].min_task_dist = best_dist;
                agent_task[a].assign_moment = env->curr_timestep;
                agent_task[a].jam_when_assign = best_jam;
            } else {
                proposed_schedule[a] = -1;
                ++it;
            }
        }
    }

} // namespace AdaptiveScheduler
