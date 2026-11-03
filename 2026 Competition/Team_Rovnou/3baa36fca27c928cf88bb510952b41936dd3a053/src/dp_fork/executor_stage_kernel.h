#pragma once

#include <algorithm>
#include <cstddef>
#include <deque>
#include <unordered_map>
#include <utility>
#include <vector>

namespace DPFork::ExecutorStage {

constexpr int kForward = 0;
constexpr int kClockwise = 1;
constexpr int kCounterClockwise = 2;
constexpr int kWait = 3;
constexpr int kNoAction = 4;

struct AgentState {
    int location = -1;
    int orientation = 0;
};

using VisitOrder = std::unordered_map<int, std::deque<int>>;

struct KernelInput {
    int cols = 0;
    std::vector<bool> walkable;
    int window_steps = 0;
    std::vector<AgentState> predicted_states;
    std::vector<AgentState> system_states;
    VisitOrder visit_order;
    std::vector<std::vector<int>> staged_action_codes;
    std::vector<std::vector<int>> plan_action_codes;
    std::vector<int> frozen_steps;
};

struct KernelResult {
    bool valid = false;
    std::vector<AgentState> predicted_states;
    VisitOrder visit_order;
    std::vector<std::vector<int>> staged_action_codes;
    std::vector<std::vector<int>> executed_locations;
    std::vector<std::vector<int>> executed_action_codes;
    std::vector<int> plan_broken;
    std::vector<int> underrun_steps;
};

// Rebase a snapshot published when the current communication window was
// installed to the boundary at which the planner's next result will be
// installed.  `predicted_states` and `visit_order` already describe that
// boundary.  The staged queue and freeze budget belong to the in-flight window
// that gets there, so replaying them would put every newly proposed action
// behind work that has already elapsed.
inline KernelInput next_install_input(
        KernelInput published,
        std::vector<AgentState> boundary_states) {
    const std::size_t agents = boundary_states.size();
    published.system_states = boundary_states;
    published.predicted_states = std::move(boundary_states);
    published.staged_action_codes.assign(agents, {});
    published.plan_action_codes.assign(agents, {});
    published.frozen_steps.assign(agents, 0);
    return published;
}

inline AgentState advance(const AgentState& state, int action, int cols) {
    AgentState next = state;
    if (action == kForward) {
        const int moves[] = {1, cols, -1, -cols};
        next.location += moves[state.orientation];
    } else if (action == kClockwise) {
        next.orientation = (state.orientation + 1) % 4;
    } else if (action == kCounterClockwise) {
        next.orientation = (state.orientation + 3) % 4;
    }
    return next;
}

inline bool is_walkable(const KernelInput& input, int location) {
    return location >= 0 &&
        location < static_cast<int>(input.walkable.size()) &&
        input.walkable[static_cast<std::size_t>(location)];
}

inline bool prepare_input(KernelInput& input) {
    const std::size_t agents = input.system_states.size();
    if (agents == 0 || input.cols <= 0 || input.window_steps <= 0 ||
        input.plan_action_codes.size() != agents ||
        input.staged_action_codes.size() != agents) {
        return false;
    }
    if (input.predicted_states.size() != agents) {
        input.predicted_states = input.system_states;
    }
    input.frozen_steps.resize(agents, 0);
    for (std::size_t agent = 0; agent < agents; ++agent) {
        if (!is_walkable(input, input.predicted_states[agent].location) ||
            input.staged_action_codes[agent].empty()) {
            input.predicted_states[agent] = input.system_states[agent];
        }
        const int location = input.system_states[agent].location;
        if (input.visit_order[location].empty()) {
            input.visit_order[location].push_back(static_cast<int>(agent));
        }
    }
    return true;
}

inline void append_plan_actions(KernelInput& input, KernelResult& result) {
    const std::size_t agents = input.system_states.size();
    std::vector<AgentState> planned_states = input.predicted_states;
    result.plan_broken.assign(agents, 0);
    result.underrun_steps.assign(agents, 0);
    const std::size_t plan_steps = input.plan_action_codes.front().size();
    const std::size_t append_steps = std::min(
        plan_steps, static_cast<std::size_t>(input.window_steps));
    for (std::size_t step = 0; step < append_steps; ++step) {
        for (std::size_t agent = 0; agent < agents; ++agent) {
            if (result.plan_broken[agent] != 0 ||
                step >= input.plan_action_codes[agent].size()) {
                continue;
            }
            const int action = input.plan_action_codes[agent][step];
            const AgentState next = advance(
                planned_states[agent], action, input.cols);
            if (action == kForward && !is_walkable(input, next.location)) {
                result.plan_broken[agent] = 1;
                continue;
            }
            planned_states[agent] = next;
            if (action == kForward) {
                input.visit_order[next.location].push_back(
                    static_cast<int>(agent));
            }
            if (action != kWait && action != kNoAction) {
                input.staged_action_codes[agent].push_back(action);
            }
        }
    }
}

inline void try_execute_agent(const KernelInput& input, std::size_t agent,
                              int step, std::vector<AgentState>& current,
                              std::vector<int>& action_index,
                              KernelResult& result) {
    if (step < input.frozen_steps[agent]) return;
    if (action_index[agent] >= static_cast<int>(
            input.staged_action_codes[agent].size())) {
        ++result.underrun_steps[agent];
        return;
    }
    const int current_location = current[agent].location;
    const auto current_order = input.visit_order.find(current_location);
    if (current_order == input.visit_order.end() ||
        current_order->second.empty() ||
        current_order->second.front() != static_cast<int>(agent)) {
        return;
    }
    const int action = input.staged_action_codes[agent][
        static_cast<std::size_t>(action_index[agent])];
    const AgentState next = advance(current[agent], action, input.cols);
    if (action == kForward) {
        const auto target_order = input.visit_order.find(next.location);
        if (target_order == input.visit_order.end() ||
            target_order->second.empty() ||
            target_order->second.front() != static_cast<int>(agent)) {
            return;
        }
    }
    current[agent] = next;
    result.executed_action_codes[agent][static_cast<std::size_t>(step)] =
        action;
    ++action_index[agent];
}

inline void record_simulation_step(
        KernelInput& input, const std::vector<AgentState>& before,
        const std::vector<AgentState>& current, int step,
        VisitOrder& next_visit_order, KernelResult& result) {
    for (std::size_t agent = 0; agent < current.size(); ++agent) {
        if (step == 0) {
            next_visit_order[before[agent].location].push_back(
                static_cast<int>(agent));
        }
        if (before[agent].location != current[agent].location) {
            auto& order = input.visit_order[before[agent].location];
            if (!order.empty() && order.front() == static_cast<int>(agent)) {
                order.pop_front();
            }
            next_visit_order[current[agent].location].push_back(
                static_cast<int>(agent));
        }
        result.executed_locations[agent].push_back(current[agent].location);
    }
}

inline void simulate_window(KernelInput& input, KernelResult& result) {
    const std::size_t agents = input.system_states.size();
    std::vector<AgentState> current = input.system_states;
    std::vector<int> action_index(agents, 0);
    VisitOrder next_visit_order;
    result.executed_locations.resize(agents);
    result.executed_action_codes.assign(
        agents, std::vector<int>(static_cast<std::size_t>(input.window_steps),
                                -1));
    for (std::size_t agent = 0; agent < agents; ++agent) {
        result.executed_locations[agent].push_back(current[agent].location);
    }
    for (int step = 0; step < input.window_steps; ++step) {
        const std::vector<AgentState> before = current;
        for (std::size_t agent = 0; agent < agents; ++agent) {
            try_execute_agent(
                input, agent, step, current, action_index, result);
        }
        record_simulation_step(
            input, before, current, step, next_visit_order, result);
    }
    for (std::size_t agent = 0; agent < agents; ++agent) {
        input.staged_action_codes[agent].resize(
            static_cast<std::size_t>(action_index[agent]));
    }
    result.predicted_states = std::move(current);
    result.visit_order = std::move(next_visit_order);
    result.staged_action_codes = std::move(input.staged_action_codes);
}

inline KernelResult stage_plan(KernelInput input) {
    KernelResult result;
    if (!prepare_input(input)) return result;
    append_plan_actions(input, result);
    simulate_window(input, result);
    result.valid = true;
    return result;
}

}  // namespace DPFork::ExecutorStage
