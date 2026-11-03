// LOOKAHEAD executor policy — без TPG-pre-reservation. См. .hpp для мотивации.

#include "executor_lookahead_policy.hpp"

#include "executor_rolling_policy.hpp"

#include <algorithm>
#include <functional>
#include <limits>
#include <numeric>


namespace straple {
namespace lookahead_executor {

namespace {

[[nodiscard]] bool chain_push_enabled() {
    static const bool cached = rolling_executor::env_bool("LORR_LOOKAHEAD_CHAIN_PUSH", true);
    return cached;
}

[[nodiscard]] int chain_push_max_depth() {
    static const int cached = std::max(1, rolling_executor::env_int("LORR_LOOKAHEAD_CHAIN_PUSH_MAX_DEPTH", 8));
    return cached;
}

[[nodiscard]] int chain_push_min_blocked() {
    static const int cached = std::max(0, rolling_executor::env_int("LORR_LOOKAHEAD_CHAIN_PUSH_MIN_BLOCKED", 0));
    return cached;
}

[[nodiscard]] bool blocked_priority_enabled() {
    static const bool cached = rolling_executor::env_bool("LORR_LOOKAHEAD_BLOCKED_PRIORITY", true);
    return cached;
}

[[nodiscard]] bool edge_reservations_enabled() {
    static const bool cached = rolling_executor::env_bool("LORR_LOOKAHEAD_EDGE_RESERVATIONS", true);
    return cached;
}

} // namespace


std::vector<int> &LookaheadExecutor::lookahead_blocked_counters(int n) {
    if (static_cast<int>(blocked_counters_storage.size()) != n) {
        blocked_counters_storage.assign(n, 0);
    }
    return blocked_counters_storage;
}


void LookaheadExecutor::initialize(::Executor *host, int /*preprocess_time_limit*/) {
    ::Executor *executor = host;
    executor->tpg.resize(executor->env->map.size());
    executor->previous_locations.resize(executor->env->num_of_agents, -1);
    executor->window_size = executor->env->min_planner_communication_time /
            (executor->env->action_time * executor->env->max_counter) + 1;
    if (executor->window_size < 1) {
        executor->window_size = 1;
    }
    auto &blocked = lookahead_blocked_counters(executor->env->num_of_agents);
    std::fill(blocked.begin(), blocked.end(), 0);
}


std::vector<State> LookaheadExecutor::process_new_plan(
        ::Executor *host,
        int /*sync_time_limit*/,
        Plan &plan_struct,
        std::vector<std::vector<Action>> &staged_actions) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;
    const int n = env->num_of_agents;

    if (executor->window_size <= 0) {
        executor->window_size = env->min_planner_communication_time /
                (env->action_time * env->max_counter) + 1;
        if (executor->window_size < 1) {
            executor->window_size = 1;
        }
    }
    if (static_cast<int>(executor->predicted_states.size()) != n) {
        executor->predicted_states = env->system_states;
    }
    if (static_cast<int>(executor->previous_locations.size()) < n) {
        executor->previous_locations.resize(n, -1);
    }
    for (int i = 0; i < n; i++) {
        executor->previous_locations[i] = env->system_states[i].location;
    }

    const auto moves = straple::exec::orientation_moves(env);
    const std::vector<std::vector<Action>> &plan = plan_struct.actions;
    if (plan.empty()) {
        return executor->predicted_states;
    }

    // Стейджинг: добавляем plan'овые actions в staged_actions (FW/CR/CCR, drop W/NA).
    // Никаких TPG резерваций — collision detection делает next_command.
    std::vector<State> curr_states = executor->predicted_states;
    for (int timestep = 0;
            timestep < static_cast<int>(plan[0].size()) && timestep < executor->window_size;
            timestep++) {
        for (int i = 0; i < n; i++) {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            const Action act = plan[i][timestep];
            if (act == Action::FW) {
                new_location = new_location + moves[curr_states[i].orientation];
            } else if (act == Action::CR) {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            } else if (act == Action::CCR) {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1) {
                    new_orientation = 3;
                }
            }
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;
            curr_states[i].timestep += 1;

            if (act != Action::NA && act != Action::W) {
                staged_actions[i].push_back(act);
            }
        }
    }

    // Reset transient fields в predicted (как rolling/smart делают).
    for (int i = 0; i < n; i++) {
        straple::exec::clear_transient(curr_states[i]);
    }
    executor->predicted_states = std::move(curr_states);
    return executor->predicted_states;
}


void LookaheadExecutor::next_command(
        ::Executor *host,
        int /*exec_time_limit*/,
        std::vector<ExecutionCommand> &agent_command) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;
    const int n = env->num_of_agents;

    if (static_cast<int>(agent_command.size()) != n) {
        agent_command.assign(n, ExecutionCommand::STOP);
    } else {
        std::fill(agent_command.begin(), agent_command.end(), ExecutionCommand::STOP);
    }

    auto &blocked = lookahead_blocked_counters(n);
    const auto moves = straple::exec::orientation_moves(env);
    const int rows = env->rows;
    const int cols = env->cols;
    const int map_size = rows * cols;

    // Cell occupants (где агенты сейчас физически).
    std::vector<int> cell_occupant(map_size, -1);
    for (int i = 0; i < n; i++) {
        const int loc = env->system_states[i].location;
        if (loc >= 0 && loc < map_size && cell_occupant[loc] == -1) {
            cell_occupant[loc] = i;
        }
    }

    // Edge-reservation pre-pass: head-on swap detection.
    std::vector<char> swap_blocked(n, 0);
    if (edge_reservations_enabled()) {
        for (int i = 0; i < n; i++) {
            if (env->staged_actions[i].empty() ||
                    env->staged_actions[i].front() != Action::FW) {
                continue;
            }
            const int loc_i = env->system_states[i].location;
            const int ori_i = env->system_states[i].orientation;
            if (ori_i < 0 || ori_i >= 4) {
                continue;
            }
            const int next_i = loc_i + moves[ori_i];
            if (next_i < 0 || next_i >= map_size) {
                continue;
            }
            const int j = cell_occupant[next_i];
            if (j < 0 || j == i || j >= n) {
                continue;
            }
            const int ori_j = env->system_states[j].orientation;
            if (ori_j < 0 || ori_j >= 4) {
                continue;
            }
            if ((ori_i + 2) % 4 != ori_j) {
                continue;
            }
            if (env->staged_actions[j].empty() ||
                    env->staged_actions[j].front() != Action::FW) {
                continue;
            }
            if (i > j) {
                swap_blocked[i] = 1;
            }
        }
    }

    // Order: blocked-priority (давно ждущие первыми).
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    if (blocked_priority_enabled()) {
        std::stable_sort(order.begin(), order.end(), [&](int lhs, int rhs) {
            if (blocked[lhs] != blocked[rhs]) {
                return blocked[lhs] > blocked[rhs];
            }
            return lhs < rhs;
        });
    }

    // Reserved next cells на этом тике (агентов которые получили GO).
    std::vector<int> reserved(map_size, -1);
    std::vector<char> decided(n, 0);
    std::vector<char> visiting(n, 0);

    const bool use_chain = chain_push_enabled();
    const int max_depth = chain_push_max_depth();
    const int min_blocked = chain_push_min_blocked();

    std::function<bool(int, int)> decide_go = [&](int i, int depth) -> bool {
        if (i < 0 || i >= n) {
            return false;
        }
        if (decided[i]) {
            return agent_command[i] == ExecutionCommand::GO;
        }
        if (visiting[i]) {
            return false;
        }
        visiting[i] = 1;
        agent_command[i] = ExecutionCommand::STOP;

        if (i >= static_cast<int>(env->staged_actions.size()) ||
                env->staged_actions[i].empty()) {
            decided[i] = 1;
            visiting[i] = 0;
            return false;
        }

        const Action front_action = env->staged_actions[i].front();
        if (front_action != Action::FW) {
            // Rotation/wait: всегда GO (не задействует cell movement).
            agent_command[i] = ExecutionCommand::GO;
            decided[i] = 1;
            visiting[i] = 0;
            return true;
        }

        if (i >= static_cast<int>(env->system_states.size())) {
            decided[i] = 1;
            visiting[i] = 0;
            return false;
        }
        if (swap_blocked[i]) {
            decided[i] = 1;
            visiting[i] = 0;
            return false;
        }

        const int curr_location = env->system_states[i].location;
        const int curr_orientation = env->system_states[i].orientation;
        if (curr_orientation < 0 || curr_orientation >= 4) {
            decided[i] = 1;
            visiting[i] = 0;
            return false;
        }
        const int next_location = curr_location + moves[curr_orientation];
        if (next_location < 0 || next_location >= map_size) {
            decided[i] = 1;
            visiting[i] = 0;
            return false;
        }

        // Already reserved by another agent this tick.
        if (reserved[next_location] != -1 && reserved[next_location] != i) {
            decided[i] = 1;
            visiting[i] = 0;
            return false;
        }

        // Cell free?
        const int occupant = cell_occupant[next_location];
        bool can_go = false;
        if (occupant == -1 || occupant == i) {
            can_go = true;
        } else {
            // Cell occupied by other agent. Try chain-push: blocker can move
            // out this tick? Then we can take its place.
            if (use_chain && blocked[i] >= min_blocked && depth < max_depth) {
                if (decide_go(occupant, depth + 1)) {
                    // blocker moved → cell freed.
                    can_go = true;
                }
            }
        }

        if (can_go) {
            agent_command[i] = ExecutionCommand::GO;
            reserved[next_location] = i;
        }
        decided[i] = 1;
        visiting[i] = 0;
        return can_go;
    };

    for (int i : order) {
        decide_go(i, 0);
    }

    // Update blocked counters: increment if had FW staged but didn't get GO.
    for (int i = 0; i < n; i++) {
        if (i >= static_cast<int>(env->staged_actions.size()) ||
                env->staged_actions[i].empty() ||
                env->staged_actions[i].front() != Action::FW) {
            blocked[i] = 0;
            continue;
        }
        if (agent_command[i] == ExecutionCommand::GO) {
            blocked[i] = 0;
        } else {
            if (blocked[i] < std::numeric_limits<int>::max() / 2) {
                blocked[i]++;
            }
        }
    }
}


bool LookaheadExecutor::mcp(
        ::Executor *host,
        int agent_id,
        std::vector<bool> &curr_decision,
        std::vector<ExecutionCommand> &agent_command) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;
    if (env->staged_actions[agent_id].empty()) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    if (env->staged_actions[agent_id].front() != Action::FW) {
        agent_command[agent_id] = ExecutionCommand::GO;
        curr_decision[agent_id] = true;
        return true;
    }
    const auto moves = straple::exec::orientation_moves(env);
    const int curr_location = env->system_states[agent_id].location;
    const int curr_orientation = env->system_states[agent_id].orientation;
    if (curr_orientation < 0 || curr_orientation >= 4) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    const int next_location = curr_location + moves[curr_orientation];
    const int map_size = env->rows * env->cols;
    if (next_location < 0 || next_location >= map_size) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    int occupant = -1;
    for (int i = 0; i < env->num_of_agents; i++) {
        if (env->system_states[i].location == next_location) {
            occupant = i;
            break;
        }
    }
    if (occupant == -1 || occupant == agent_id) {
        agent_command[agent_id] = ExecutionCommand::GO;
        curr_decision[agent_id] = true;
        return true;
    }
    agent_command[agent_id] = ExecutionCommand::STOP;
    curr_decision[agent_id] = true;
    return false;
}

} // namespace lookahead_executor
} // namespace straple
