#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include <algorithm>
#include <chrono>
#include <climits>
#include <unordered_set>

// Priority-ordered greedy scheduler.
//
// Default iterates free_agents in arbitrary hash-set order. An agent A whose
// only close task is T might iterate last — another agent B claims T first,
// leaving A with a far task. Both suffer.
//
// Our order: process agents whose MIN task distance is small first. They get
// their close task; agents with many similar-cost options iterate later and
// don't lose much by going second.
//
// Three phases to stay robust under timeout on large maps:
//   (1) CHEAP priority: min distance-to-first-errand per agent (O(n·m) but
//       light — one get_h call per pair, not per errand).
//   (2) Sort; then for each agent in priority order, do the FULL default-style
//       greedy assignment against current free_tasks.
//   (3) Fallback: if we didn't reach some agents in phase 2 (timeout), run
//       the default algorithm on whatever's left — worst case we match default.

namespace {
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

// Cheap: distance from agent to first errand of task. Used for priority sort only.
inline int first_errand_dist(SharedEnvironment* env, int agent_id, int task_id) {
    const auto& locs = env->task_pool[task_id].locations;
    if (locs.empty()) return INT_MAX;
    return DefaultPlanner::get_h(env, env->curr_states[agent_id].location, locs[0]);
}

// Accurate: full makespan (sum over all errands in order). Used for actual assignment.
inline int makespan(SharedEnvironment* env, int agent_id, int task_id) {
    int dist = 0;
    int c_loc = env->curr_states[agent_id].location;
    for (int loc : env->task_pool[task_id].locations) {
        dist += DefaultPlanner::get_h(env, c_loc, loc);
        c_loc = loc;
    }
    return dist;
}

struct PriorityInfo {
    int best_dist;
    int regret;
    int agent_id;
};
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);
    free_agents.clear();
    free_tasks.clear();
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    using std::chrono::steady_clock;
    using std::chrono::milliseconds;
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    auto start = steady_clock::now();
    auto endtime = start + milliseconds(limit);
    // Cap priority-ordering phase to 1/4 of budget so assignment always has time.
    auto order_end = start + milliseconds(limit / 4);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty()) return;

    // Phase 1: cheap priority ordering using first-errand distance.
    std::vector<PriorityInfo> order;
    order.reserve(free_agents.size());
    for (int a : free_agents) {
        if (steady_clock::now() > order_end) break;
        int best_d = INT_MAX;
        int second_best_d = INT_MAX;
        int count = 0;
        for (int t : free_tasks) {
            if (count % 20 == 0 && steady_clock::now() > order_end) break;
            int d = first_errand_dist(env, a, t);
            if (d < best_d) {
                second_best_d = best_d;
                best_d = d;
            } else if (d < second_best_d) {
                second_best_d = d;
            }
            count++;
        }
        if (best_d != INT_MAX) {
            // Larger regret (gap to second-best) means this agent has fewer safe alternatives.
            int regret = (second_best_d == INT_MAX) ? INT_MAX / 4 : (second_best_d - best_d);
            order.push_back({best_d, regret, a});
        }
    }
    std::sort(order.begin(), order.end(),
              [](const PriorityInfo& lhs, const PriorityInfo& rhs) {
                  if (lhs.regret != rhs.regret) return lhs.regret > rhs.regret;
                  if (lhs.best_dist != rhs.best_dist) return lhs.best_dist < rhs.best_dist;
                  return lhs.agent_id < rhs.agent_id;
              });

    // Phase 2: priority-ordered default-style greedy assignment.
    for (const auto& p : order) {
        if (steady_clock::now() > endtime) break;
        int a = p.agent_id;
        if (!free_agents.count(a)) continue;  // Shouldn't happen, defensive.

        int best_t = -1, best_d = INT_MAX;
        int count = 0;
        for (int t : free_tasks) {
            if (count % 10 == 0 && steady_clock::now() > endtime) break;
            int d = makespan(env, a, t);
            if (d < best_d) { best_d = d; best_t = t; }
            count++;
        }
        if (best_t != -1) {
            proposed_schedule[a] = best_t;
            free_agents.erase(a);
            free_tasks.erase(best_t);
        } else {
            proposed_schedule[a] = -1;
        }
    }

    // Phase 3: fallback — any agents not reached in phase 2 go through
    // the default algorithm on remaining free_tasks.
    auto it = free_agents.begin();
    while (it != free_agents.end()) {
        if (steady_clock::now() > endtime) break;
        int i = *it;
        int best_t = -1, best_d = INT_MAX;
        int count = 0;
        for (int t_id : free_tasks) {
            if (count % 10 == 0 && steady_clock::now() > endtime) break;
            int d = makespan(env, i, t_id);
            if (d < best_d) { best_d = d; best_t = t_id; }
            count++;
        }
        if (best_t != -1) {
            proposed_schedule[i] = best_t;
            it = free_agents.erase(it);
            free_tasks.erase(best_t);
        } else {
            proposed_schedule[i] = -1;
            ++it;
        }
    }
}
