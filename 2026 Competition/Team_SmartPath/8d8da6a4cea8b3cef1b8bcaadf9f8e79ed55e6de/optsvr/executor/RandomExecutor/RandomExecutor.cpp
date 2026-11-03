// optsvr/executor/RandomExecutor/RandomExecutor.cpp
// 来源: IDEA/Executor_r_E.cpp
// 仅做 optsvr 类封装，保留原始 random Executor 的执行策略。
#include "RandomExecutor.h"

#include <algorithm>
#include <cassert>

namespace optsvr {

namespace {

template <typename QueueMap>
void erase_from_tpg(QueueMap& queues, int location, int agent_id)
{
    auto it = queues.find(location);
    if (it == queues.end()) return;
    auto qit = std::find(it->second.begin(), it->second.end(), agent_id);
    if (qit != it->second.end()) it->second.erase(qit);
}

} // namespace

int RandomExecutor::get_next_location(const State& state, SharedEnvironment* env)
{
    const int moves[4] = {1, env->cols, -1, -env->cols};
    return state.location + moves[state.orientation];
}

int RandomExecutor::planned_actions_to_location(
    int agent_id, int target_location,
    const std::vector<State>& states,
    const std::vector<std::vector<Action>>& staged_actions,
    const std::vector<int>& action_index,
    SharedEnvironment* env)
{
    if (states[agent_id].location == target_location) return 0;

    const int moves[4] = {1, env->cols, -1, -env->cols};
    int location = states[agent_id].location;
    int orientation = states[agent_id].orientation;
    int actions_to_target = 0;

    for (int k = action_index[agent_id];
         k < static_cast<int>(staged_actions[agent_id].size()); ++k) {
        const Action action = staged_actions[agent_id][k];
        ++actions_to_target;
        if (action == Action::FW) {
            location += moves[orientation];
            if (location == target_location) return actions_to_target;
        } else if (action == Action::CR) {
            orientation = (orientation + 1) % 4;
        } else if (action == Action::CCR) {
            orientation = (orientation + 3) % 4;
        }
    }
    return TEMPORARY_PASS_NOT_REACHED;
}

int RandomExecutor::planned_actions_to_leave_location_after_entry(
    int agent_id, int entered_location,
    const std::vector<State>& states,
    const std::vector<std::vector<Action>>& staged_actions,
    const std::vector<int>& action_index,
    SharedEnvironment* env)
{
    const int curr_action_index = action_index[agent_id];
    if (curr_action_index >= static_cast<int>(staged_actions[agent_id].size()) ||
        staged_actions[agent_id][curr_action_index] != Action::FW ||
        get_next_location(states[agent_id], env) != entered_location) {
        return TEMPORARY_PASS_NOT_REACHED;
    }

    const int moves[4] = {1, env->cols, -1, -env->cols};
    int location = entered_location;
    int orientation = states[agent_id].orientation;
    int actions_after_entry = 0;

    for (int k = curr_action_index + 1;
         k < static_cast<int>(staged_actions[agent_id].size()); ++k) {
        const Action action = staged_actions[agent_id][k];
        ++actions_after_entry;
        if (action == Action::FW) {
            location += moves[orientation];
            if (location != entered_location) return actions_after_entry;
        } else if (action == Action::CR) {
            orientation = (orientation + 1) % 4;
        } else if (action == Action::CCR) {
            orientation = (orientation + 3) % 4;
        }
    }
    return TEMPORARY_PASS_NOT_REACHED;
}

bool RandomExecutor::location_is_currently_empty(
    int location, int agent_id, const std::vector<State>& states)
{
    for (int i = 0; i < static_cast<int>(states.size()); ++i) {
        if (i != agent_id && states[i].location == location) return false;
    }
    return true;
}

bool RandomExecutor::is_valid_location(int location) const
{
    return location >= 0 &&
           location < env_->rows * env_->cols &&
           location < static_cast<int>(env_->map.size()) &&
           env_->map[location] == 0;
}

bool RandomExecutor::promote_temporary_pass_if_safe(
    int location, int agent_id,
    const std::vector<State>& states,
    const std::vector<std::vector<Action>>& staged_actions,
    const std::vector<int>& action_index)
{
    auto tpg_it = tpg_.find(location);
    if (tpg_it == tpg_.end() || tpg_it->second.empty()) return false;

    auto& visit_order = tpg_it->second;
    auto agent_visit = std::find(visit_order.begin(), visit_order.end(), agent_id);
    if (agent_visit == visit_order.end() || agent_visit == visit_order.begin()) return false;
    if (!location_is_currently_empty(location, agent_id, states)) return false;

    const int actions_to_leave = planned_actions_to_leave_location_after_entry(
        agent_id, location, states, staged_actions, action_index, env_);
    if (actions_to_leave == TEMPORARY_PASS_NOT_REACHED) return false;

    for (auto it = visit_order.begin(); it != agent_visit; ++it) {
        const int actions_away = planned_actions_to_location(
            *it, location, states, staged_actions, action_index, env_);
        if (actions_away < TEMPORARY_PASS_MIN_ACTIONS_AWAY ||
            actions_to_leave > actions_away) {
            return false;
        }
    }

    visit_order.erase(agent_visit);
    visit_order.push_front(agent_id);
    return true;
}

void RandomExecutor::initialize(Executor* exec)
{
    exec_ = exec;
    env_ = exec->env;
    const int action_duration = std::max(1, env_->action_time * env_->max_counter);
    // IDEA/Executor_r_E.cpp 原值：floor(通信时间 / 动作时间) + 4。
    window_size_ = static_cast<int>(env_->min_planner_communication_time) /
                   action_duration + 4;
    exec_->window_size = window_size_;
    previous_locations_.assign(env_->num_of_agents, -1);
    agent_illegal_action_.assign(env_->num_of_agents, false);
    predicted_states_.clear();
    tpg_.clear();
    temp_tpg_.clear();
    first_execution_ = true;
}

std::vector<State> RandomExecutor::process_new_plan(
    int /*sync_time_limit*/, Plan& plan_struct,
    std::vector<std::vector<Action>>& staged_actions)
{
    if (static_cast<int>(predicted_states_.size()) != env_->num_of_agents) {
        predicted_states_ = env_->system_states;
    }

    if (first_execution_) {
        for (int i = 0; i < env_->num_of_agents; ++i) {
            tpg_[env_->curr_states[i].location].push_back(i);
        }
        first_execution_ = false;
    }

    for (int i = 0; i < env_->num_of_agents; ++i) {
        if (agent_illegal_action_[i]) {
            staged_actions[i].clear();
            agent_illegal_action_[i] = false;
        }
        previous_locations_[i] = env_->system_states[i].location;
    }

    auto curr_states = predicted_states_;
    const int moves[4] = {1, env_->cols, -1, -env_->cols};
    const auto& plan = plan_struct.actions;

    if (!plan.empty()) {
        for (int timestep = 0;
             timestep < static_cast<int>(plan[0].size()) && timestep < window_size_;
             ++timestep) {
            for (int i = 0; i < static_cast<int>(plan.size()); ++i) {
                int new_location = curr_states[i].location;
                int new_orientation = curr_states[i].orientation;
                const Action action = plan[i][timestep];
                if (action == Action::FW) {
                    new_location += moves[curr_states[i].orientation];
                    tpg_[new_location].push_back(i);
                } else if (action == Action::CR) {
                    new_orientation = (curr_states[i].orientation + 1) % 4;
                } else if (action == Action::CCR) {
                    new_orientation = (curr_states[i].orientation + 3) % 4;
                }
                curr_states[i].location = new_location;
                curr_states[i].orientation = new_orientation;
                ++curr_states[i].timestep;
                if (action != Action::NA && action != Action::W) {
                    staged_actions[i].push_back(action);
                }
            }
        }
    }

    std::vector<int> action_index(env_->num_of_agents, 0);
    curr_states = env_->system_states;
    temp_tpg_.clear();

    for (int t = 0; t < window_size_; ++t) {
        const auto pre_states = curr_states;
        for (int i = 0; i < env_->num_of_agents; ++i) {
            if (static_cast<int>(staged_actions[i].size()) <= action_index[i]) {
                ++curr_states[i].timestep;
                continue;
            }

            const Action action = staged_actions[i][action_index[i]];
            const int curr_location = curr_states[i].location;
            int new_location = curr_location;
            int new_orientation = curr_states[i].orientation;

            auto curr_it = tpg_.find(curr_location);
            if (curr_it == tpg_.end() || curr_it->second.empty() ||
                curr_it->second.front() != i) {
                ++curr_states[i].timestep;
                continue;
            }

            if (action == Action::FW) {
                new_location += moves[new_orientation];
                auto next_it = tpg_.find(new_location);
                if (next_it == tpg_.end() || next_it->second.empty()) {
                    new_location = curr_location;
                } else if (next_it->second.front() == i ||
                           promote_temporary_pass_if_safe(
                               new_location, i, curr_states, staged_actions, action_index)) {
                    ++action_index[i];
                } else {
                    new_location = curr_location;
                }
            } else if (action == Action::CR) {
                new_orientation = (new_orientation + 1) % 4;
                ++action_index[i];
            } else if (action == Action::CCR) {
                new_orientation = (new_orientation + 3) % 4;
                ++action_index[i];
            }
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;
        }

        for (int i = 0; i < env_->num_of_agents; ++i) {
            if (t == 0) temp_tpg_[pre_states[i].location].push_back(i);
            if (pre_states[i].location != curr_states[i].location) {
                erase_from_tpg(tpg_, pre_states[i].location, i);
                temp_tpg_[curr_states[i].location].push_back(i);
            }
        }
    }

    for (int i = 0; i < env_->num_of_agents; ++i) {
        if (action_index[i] < static_cast<int>(staged_actions[i].size())) {
            staged_actions[i].resize(action_index[i]);
        }
    }
    predicted_states_ = curr_states;
    tpg_ = temp_tpg_;
    return predicted_states_;
}

void RandomExecutor::next_command(
    int /*exec_time_limit*/, std::vector<ExecutionCommand>& agent_command)
{
    for (int i = 0; i < static_cast<int>(env_->system_states.size()); ++i) {
        const int prev_location = previous_locations_[i];
        const int curr_location = env_->system_states[i].location;
        if (prev_location != curr_location) {
            erase_from_tpg(tpg_, prev_location, i);
            previous_locations_[i] = curr_location;
        }
    }
    for (int i = 0; i < static_cast<int>(env_->system_states.size()); ++i) {
        mcp(i, agent_command);
    }
}

void RandomExecutor::mcp(
    int agent_id, std::vector<ExecutionCommand>& agent_command)
{
    if (env_->staged_actions[agent_id].empty()) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return;
    }
    if (env_->staged_actions[agent_id].front() != Action::FW) {
        agent_command[agent_id] = ExecutionCommand::GO;
        return;
    }

    const int next_location = get_next_location(env_->system_states[agent_id], env_);
    if (!is_valid_location(next_location)) {
        agent_illegal_action_[agent_id] = true;
        env_->staged_actions[agent_id].clear();
        agent_command[agent_id] = ExecutionCommand::STOP;
        return;
    }

    auto tpg_it = tpg_.find(next_location);
    agent_command[agent_id] =
        (tpg_it == tpg_.end() || tpg_it->second.empty() ||
         tpg_it->second.front() == agent_id)
            ? ExecutionCommand::GO
            : ExecutionCommand::STOP;
}

} // namespace optsvr
