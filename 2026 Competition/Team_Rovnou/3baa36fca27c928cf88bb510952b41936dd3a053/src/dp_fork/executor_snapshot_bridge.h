#pragma once

#include <algorithm>
#include <cstdint>
#include <deque>
#include <utility>
#include <vector>

#include "executor_causal_selection.h"

namespace DPFork::ExecutorCausal {

template <class ActionT>
inline std::vector<std::vector<int>> action_codes(
        const std::vector<std::vector<ActionT>>& actions) {
    std::vector<std::vector<int>> codes(actions.size());
    for (std::size_t agent = 0; agent < actions.size(); ++agent) {
        codes[agent].reserve(actions[agent].size());
        for (ActionT action : actions[agent]) {
            codes[agent].push_back(static_cast<int>(action));
        }
    }
    return codes;
}

template <class EnvironmentT, class StateT, class ActionT,
          class VisitOrderT>
inline ExecutorStage::KernelInput make_stage_input(
        const EnvironmentT* env,
        const std::vector<std::vector<ActionT>>& staged_actions,
        int window_steps,
        const std::vector<StateT>& predicted_states,
        const VisitOrderT& visit_order,
        const std::vector<int>& frozen_steps) {
    ExecutorStage::KernelInput input;
    input.cols = env->cols;
    input.window_steps = window_steps;
    input.walkable.reserve(env->map.size());
    for (int cell : env->map) input.walkable.push_back(cell == 0);
    input.system_states.reserve(env->system_states.size());
    for (const StateT& state : env->system_states) {
        input.system_states.push_back({state.location, state.orientation});
    }
    input.predicted_states.reserve(predicted_states.size());
    for (const StateT& state : predicted_states) {
        input.predicted_states.push_back({state.location, state.orientation});
    }
    for (const auto& entry : visit_order) {
        input.visit_order[entry.first] = std::deque<int>(
            entry.second.begin(), entry.second.end());
    }
    input.staged_action_codes = action_codes(staged_actions);
    input.staged_action_codes.resize(
        static_cast<std::size_t>(env->num_of_agents));
    input.plan_action_codes.resize(
        static_cast<std::size_t>(env->num_of_agents));
    input.frozen_steps = frozen_steps;
    input.frozen_steps.resize(
        static_cast<std::size_t>(env->num_of_agents), 0);
    return input;
}

template <class EnvironmentT>
inline std::vector<std::vector<int>> task_chains(
        const EnvironmentT* env) {
    std::vector<std::vector<int>> chains(
        static_cast<std::size_t>(env->num_of_agents));
    const int scheduled = static_cast<int>(env->curr_task_schedule.size());
    for (int agent = 0; agent < env->num_of_agents; ++agent) {
        if (agent >= scheduled) continue;
        const int task_id = env->curr_task_schedule[agent];
        const auto task = env->task_pool.find(task_id);
        if (task_id < 0 || task == env->task_pool.end()) continue;
        const int first = std::clamp(
            task->second.idx_next_loc, 0,
            static_cast<int>(task->second.locations.size()));
        chains[static_cast<std::size_t>(agent)].assign(
            task->second.locations.begin() + first,
            task->second.locations.end());
    }
    return chains;
}

template <class EnvironmentT, class StateT, class ActionT,
          class VisitOrderT>
inline void publish_snapshot(
        const EnvironmentT* env,
        const std::vector<std::vector<ActionT>>& staged_actions,
        int window_steps,
        const std::vector<StateT>& predicted_states,
        const VisitOrderT& visit_order,
        const std::vector<int>& frozen_steps) {
    static std::uint64_t generation = 0;
    ExecutorSnapshot snapshot;
    snapshot.generation = ++generation;
    snapshot.system_timestep = env->system_timestep;
    snapshot.stage_input = make_stage_input(
        env, staged_actions, window_steps, predicted_states,
        visit_order, frozen_steps);
    snapshot.task_chains = task_chains(env);
    snapshot.task_progress.reserve(env->curr_task_schedule.size());
    for (int task_id : env->curr_task_schedule) {
        const auto task = env->task_pool.find(task_id);
        if (task_id < 0 || task == env->task_pool.end()) continue;
        snapshot.task_progress.push_back({
            task_id, task->second.idx_next_loc,
            static_cast<int>(task->second.locations.size())});
    }
    executor_snapshot_mailbox().publish(std::move(snapshot));
}

}  // namespace DPFork::ExecutorCausal
