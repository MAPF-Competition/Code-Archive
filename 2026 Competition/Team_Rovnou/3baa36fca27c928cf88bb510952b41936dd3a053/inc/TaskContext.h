#pragma once

#include "SharedEnv.h"

#include <cstddef>
#include <vector>

namespace TaskContext {

struct TickTaskContext {
    std::vector<int> dist_to_goal;
    std::vector<int> t_revealed;
    std::vector<int> queued_goals;
    std::vector<int> task_phase;
    int task_queue_count = -1;
    int task_assigned_count = -1;
    int task_dist_sum = -1;
};

inline bool has_next_location(const Task& task) {
    return task.idx_next_loc >= 0 &&
           task.idx_next_loc < static_cast<int>(task.locations.size());
}

inline int current_goal_location(const Task& task) {
    return has_next_location(task) ? task.locations[task.idx_next_loc] : -1;
}

inline int manhattan_distance(int from, int to, int cols) {
    if (from < 0 || to < 0 || cols <= 0) return -1;
    const int fr = from / cols;
    const int fc = from % cols;
    const int tr = to / cols;
    const int tc = to % cols;
    const int dr = fr >= tr ? fr - tr : tr - fr;
    const int dc = fc >= tc ? fc - tc : tc - fc;
    return dr + dc;
}

inline void update_goal_locations_from_schedule(
        SharedEnvironment* env, const std::vector<int>& schedule) {
    if (env == nullptr) return;
    env->goal_locations.resize(schedule.size());
    for (std::size_t i = 0; i < schedule.size(); ++i) {
        env->goal_locations[i].clear();
        const int task_id = schedule[i];
        if (task_id < 0) continue;
        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end()) continue;
        const Task& task = task_it->second;
        const int goal = current_goal_location(task);
        if (goal < 0) continue;
        env->goal_locations[i].push_back({goal, task.t_revealed});
    }
}

inline int first_goal_for_agent(const SharedEnvironment* env, int agent,
                                const Task& task) {
    if (env != nullptr &&
        agent >= 0 &&
        agent < static_cast<int>(env->goal_locations.size()) &&
        !env->goal_locations[agent].empty()) {
        return env->goal_locations[agent][0].first;
    }
    return current_goal_location(task);
}

inline TickTaskContext build_tick_task_context(const SharedEnvironment* env) {
    TickTaskContext ctx;
    if (env == nullptr) return ctx;

    const int state_count = static_cast<int>(env->system_states.size());
    const int n = env->num_of_agents > 0 ? env->num_of_agents : state_count;
    ctx.dist_to_goal.assign(n, -1);
    ctx.t_revealed.assign(n, -1);
    ctx.task_phase.assign(n, -1);
    ctx.task_queue_count = 0;
    ctx.task_assigned_count = 0;
    ctx.task_dist_sum = 0;

    for (int i = 0; i < n; ++i) {
        const int task_id =
            i < static_cast<int>(env->curr_task_schedule.size())
                ? env->curr_task_schedule[i]
                : -1;
        if (task_id < 0) continue;
        const auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end()) continue;
        const Task& task = task_it->second;
        if (!has_next_location(task)) continue;

        ++ctx.task_assigned_count;
        ctx.t_revealed[i] = task.t_revealed;
        ctx.task_phase[i] = task.idx_next_loc;

        const int goal = first_goal_for_agent(env, i, task);
        if (i < state_count) {
            const int dist =
                manhattan_distance(env->system_states[i].location, goal,
                                   env->cols);
            ctx.dist_to_goal[i] = dist;
            if (dist >= 0) ctx.task_dist_sum += dist;
        }
    }

    constexpr std::size_t kQueuedGoalSampleLimit = 32;
    for (const auto& item : env->task_pool) {
        const Task& task = item.second;
        if (task.agent_assigned >= 0 || !has_next_location(task)) continue;
        ++ctx.task_queue_count;
        if (ctx.queued_goals.size() < kQueuedGoalSampleLimit) {
            ctx.queued_goals.push_back(current_goal_location(task));
        }
    }
    return ctx;
}

}  // namespace TaskContext
