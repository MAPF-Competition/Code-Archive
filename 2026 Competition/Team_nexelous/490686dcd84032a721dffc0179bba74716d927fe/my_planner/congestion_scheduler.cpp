#include "congestion_scheduler.h"
#include "preprocess.h"

#include <algorithm>
#include <climits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace CongestionScheduler {

namespace {

const int CONGESTION_WEIGHT = 1;
const int MAX_CONGESTION_PENALTY = 100;

void build_congestion_map(const SharedEnvironment* env,
                          std::unordered_map<int, int>& congestion) {
    congestion.clear();
    const int w = env->cols;
    const int h = env->rows;

    for (int a = 0; a < env->num_of_agents; ++a) {
        int loc = env->curr_states[a].location;
        congestion[loc]++;

        int r = loc / w;
        int c = loc % w;
        if (r > 0) congestion[loc - w]++;
        if (r < h - 1) congestion[loc + w]++;
        if (c > 0) congestion[loc - 1]++;
        if (c < w - 1) congestion[loc + 1]++;
    }
}

int compute_congestion_penalty(int loc, int next_loc,
                                const std::unordered_map<int, int>& congestion) {
    auto it = congestion.find(loc);
    int c = (it != congestion.end()) ? it->second : 0;
    it = congestion.find(next_loc);
    c += (it != congestion.end()) ? it->second : 0;
    int penalty = CONGESTION_WEIGHT * c * c;
    return (penalty < MAX_CONGESTION_PENALTY) ? penalty : MAX_CONGESTION_PENALTY;
}

} // anonymous namespace

std::mt19937 rng;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env) {
    rng.seed(0);
    Preprocess::init_distance_table(preprocess_time_limit, env);
}

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule,
                   SharedEnvironment* env) {
    TimePoint endtime =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    for (int a : env->new_freeagents)
        free_agents.insert(a);
    for (int t : env->new_tasks)
        free_tasks.insert(t);

    if (free_agents.empty() || free_tasks.empty())
        return;

    std::unordered_map<int, int> congestion;
    build_congestion_map(env, congestion);

    auto it = free_agents.begin();
    while (it != free_agents.end()) {
        if (std::chrono::steady_clock::now() > endtime)
            break;

        int a = *it;
        int best_t = -1;
        int best_cost = INT_MAX;
        int start_loc = env->curr_states[a].location;

        for (int t_id : free_tasks) {
            int cost = 0;
            int c_loc = start_loc;
            for (int loc : env->task_pool[t_id].locations) {
                cost += Preprocess::get_distance(env, c_loc, loc);
                cost += compute_congestion_penalty(c_loc, loc, congestion);
                c_loc = loc;
            }
            if (cost < best_cost) {
                best_cost = cost;
                best_t = t_id;
            }
        }

        if (best_t != -1) {
            proposed_schedule[a] = best_t;
            it = free_agents.erase(it);
            free_tasks.erase(best_t);
        } else {
            proposed_schedule[a] = -1;
            ++it;
        }
    }
}

} // namespace CongestionScheduler
