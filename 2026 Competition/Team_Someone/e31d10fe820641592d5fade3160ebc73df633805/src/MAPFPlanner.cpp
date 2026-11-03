#include <Entry.h>
#include <algorithm>
#include <chrono>
#include <Objects/Environment/environment.hpp>
#include <Objects/Environment/operations.hpp>
#include "utils.h"

namespace {
State rollout_high_level_state(const State& state, Action action, const SharedEnvironment* env)
{
    State next = state;
    next.timestep = state.timestep + 1;

    if (action == Action::CR)
    {
        next.orientation = (state.orientation + 1) % 4;
        return next;
    }
    if (action == Action::CCR)
    {
        next.orientation = (state.orientation + 3) % 4;
        return next;
    }
    if (action != Action::FW)
    {
        return next;
    }

    int delta = 0;
    if (state.orientation == 0) delta = 1;
    if (state.orientation == 1) delta = env->cols;
    if (state.orientation == 2) delta = -1;
    if (state.orientation == 3) delta = -env->cols;

    int next_loc = state.location + delta;
    if (next_loc >= 0 && next_loc < static_cast<int>(env->map.size()) && DefaultPlanner::validateMove(state.location, next_loc, env))
    {
        next.location = next_loc;
    }
    return next;
}

void append_chunk_actions(Plan& plan, const std::vector<Action>& first_actions, const std::vector<uint32_t>& desires, int chunk_len)
{
    if (chunk_len <= 0)
        return;

    const auto& operations = get_operations();
    for (size_t agent = 0; agent < plan.actions.size(); ++agent)
    {
        plan.actions[agent].push_back(first_actions[agent]);
        if (chunk_len == 1)
            continue;

        const uint32_t desired = agent < desires.size() ? desires[agent] : 0U;
        if (desired < operations.size() && desired != 0U)
        {
            const auto& op = operations[desired];
            for (int step = 1; step < chunk_len; ++step)
            {
                plan.actions[agent].push_back(op[step]);
            }
        }
        else
        {
            for (int step = 1; step < chunk_len; ++step)
            {
                plan.actions[agent].push_back(Action::W);
            }
        }
    }
}

void rollout_environment_chunk(SharedEnvironment* env, const Plan& plan, int from_step, int to_step)
{
    std::vector<State> rolled_states(env->num_of_agents);
    for (int step = from_step; step < to_step; ++step)
    {
        for (int agent = 0; agent < env->num_of_agents; ++agent)
        {
            rolled_states[agent] = rollout_high_level_state(env->curr_states[agent], plan.actions[agent][step], env);
        }
        env->curr_states = rolled_states;
        env->curr_timestep += 1;
    }
}
}

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    init_environment(*env);
}

void MAPFPlanner::plan(int time_limit, Plan & plan)
{
    plan.actions.clear();
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    init_environment(*env);

    plan.actions.resize(env->num_of_agents);

    const auto overall_end_time = env->plan_start_time + std::chrono::milliseconds(std::max(1, time_limit - 20));

    const int action_span_ms = std::max(1, env->action_time * std::max(1, env->max_counter));
    const int min_plan_steps = std::max(1, env->min_planner_communication_time / action_span_ms + 1);
    const int target_steps = std::max(min_plan_steps, 5);

    const std::vector<State> original_states = env->curr_states;
    const int original_timestep = env->curr_timestep;

    int produced_steps = 0;
    while (produced_steps < target_steps && std::chrono::steady_clock::now() < overall_end_time)
    {
        update_environment(*env);
        auto [first_actions, desires] = eplanner.plan(overall_end_time);

        if ((int)first_actions.size() != env->num_of_agents)
        {
            first_actions.assign(env->num_of_agents, Action::W);
            desires.assign(env->num_of_agents, 0U);
        }

        const int chunk_len = std::min(5, target_steps - produced_steps);
        append_chunk_actions(plan, first_actions, desires, chunk_len);
        rollout_environment_chunk(env, plan, produced_steps, produced_steps + chunk_len);
        produced_steps += chunk_len;
    }

    if (produced_steps < min_plan_steps)
    {
        for (int agent = 0; agent < env->num_of_agents; ++agent)
        {
            while ((int)plan.actions[agent].size() < min_plan_steps)
            {
                plan.actions[agent].push_back(Action::W);
            }
        }
        produced_steps = min_plan_steps;
    }

    if (produced_steps == 0)
    {
        for (int agent = 0; agent < env->num_of_agents; ++agent)
        {
            plan.actions[agent].push_back(Action::W);
        }
    }

    env->curr_states = original_states;
    env->curr_timestep = original_timestep;
}
