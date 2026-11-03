// MICRO executor policy — full window-MCP в next_command. См. .hpp для мотивации.

#include "executor_micro_policy.hpp"

#include "executor_rolling_policy.hpp"

#include <algorithm>
#include <limits>
#include <numeric>


namespace straple {
namespace micro_executor {

namespace {

[[nodiscard]] int micro_window() {
    // Lookahead window in next_command (in simulator ticks).
    // Window=1 ≡ legacy SMART semantics. Window=3..5 — даёт реальный lookahead.
    static const int cached = std::max(1, rolling_executor::env_int("LORR_MICRO_WINDOW", 3));
    return cached;
}

[[nodiscard]] bool blocked_priority_enabled() {
    static const bool cached = rolling_executor::env_bool("LORR_MICRO_BLOCKED_PRIORITY", true);
    return cached;
}

[[nodiscard]] bool edge_reservations_enabled() {
    static const bool cached = rolling_executor::env_bool("LORR_MICRO_EDGE_RESERVATIONS", true);
    return cached;
}

} // namespace


std::vector<int> &MicroExecutor::micro_blocked_counters(int n) {
    if (static_cast<int>(blocked_counters_storage.size()) != n) {
        blocked_counters_storage.assign(n, 0);
    }
    return blocked_counters_storage;
}


void MicroExecutor::initialize(::Executor *host, int /*preprocess_time_limit*/) {
    ::Executor *executor = host;
    executor->tpg.resize(executor->env->map.size());
    executor->previous_locations.resize(executor->env->num_of_agents, -1);
    executor->window_size = executor->env->min_planner_communication_time /
            (executor->env->action_time * executor->env->max_counter) + 1;
    if (executor->window_size < 1) {
        executor->window_size = 1;
    }
    auto &blocked = micro_blocked_counters(executor->env->num_of_agents);
    std::fill(blocked.begin(), blocked.end(), 0);
}


std::vector<State> MicroExecutor::process_new_plan(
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

    // Простой стейджинг (как LOOKAHEAD): plan → staged_actions, без TPG.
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

    for (int i = 0; i < n; i++) {
        straple::exec::clear_transient(curr_states[i]);
    }
    executor->predicted_states = std::move(curr_states);
    return executor->predicted_states;
}


void MicroExecutor::next_command(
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

    auto &blocked = micro_blocked_counters(n);
    const auto moves = straple::exec::orientation_moves(env);
    const int rows = env->rows;
    const int cols = env->cols;
    const int map_size = rows * cols;
    const int W = micro_window();

    // Window-MCP: симулируем W тиков вперёд по staged_actions, отслеживая
    // позиции и решая FW conflicts через priority-based tiebreak.
    //
    // Состояние симуляции:
    //   sim_loc[i], sim_ori[i] — текущая позиция в симуляции.
    //   action_idx[i] — индекс следующего staged action для i.
    //   moved_first_tick[i] — moved/будет двигаться на первом тике
    //                        симуляции (наш GO/STOP output).
    //   first_action_committed[i] — true если первое действие уже назначено
    //                               (rotation сразу commit'ится; FW только
    //                               после window-проверки).

    std::vector<int> sim_loc(n);
    std::vector<int> sim_ori(n);
    std::vector<int> action_idx(n, 0);
    for (int i = 0; i < n; i++) {
        sim_loc[i] = env->system_states[i].location;
        sim_ori[i] = env->system_states[i].orientation;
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

    // На каждом sim-tick'е track cell_occupant и edge-reservations.
    // Для tick=0 решение — наш agent_command output.
    // Для tick=1..W-1 — лука на будущие коллизии.
    std::vector<char> output_committed(n, 0);  // tick=0 решение зафиксировано

    for (int t = 0; t < W; t++) {
        // Cell occupants на начале sim-tick'а.
        std::vector<int> cell_occupant(map_size, -1);
        for (int i = 0; i < n; i++) {
            const int loc = sim_loc[i];
            if (loc >= 0 && loc < map_size && cell_occupant[loc] == -1) {
                cell_occupant[loc] = i;
            }
        }

        // Edge-reservation pre-pass: head-on swap detection.
        std::vector<char> swap_blocked(n, 0);
        if (edge_reservations_enabled()) {
            for (int i = 0; i < n; i++) {
                if (action_idx[i] >= static_cast<int>(env->staged_actions[i].size())) {
                    continue;
                }
                if (env->staged_actions[i][action_idx[i]] != Action::FW) {
                    continue;
                }
                const int ori_i = sim_ori[i];
                if (ori_i < 0 || ori_i >= 4) {
                    continue;
                }
                const int next_i = sim_loc[i] + moves[ori_i];
                if (next_i < 0 || next_i >= map_size) {
                    continue;
                }
                const int j = cell_occupant[next_i];
                if (j < 0 || j == i || j >= n) {
                    continue;
                }
                const int ori_j = sim_ori[j];
                if (ori_j < 0 || ori_j >= 4) {
                    continue;
                }
                if ((ori_i + 2) % 4 != ori_j) {
                    continue;
                }
                if (action_idx[j] >= static_cast<int>(env->staged_actions[j].size())) {
                    continue;
                }
                if (env->staged_actions[j][action_idx[j]] != Action::FW) {
                    continue;
                }
                if (i > j) {
                    swap_blocked[i] = 1;
                }
            }
        }

        // Reserved next cells на этом sim-tick'е.
        std::vector<int> reserved(map_size, -1);
        std::vector<char> moved_this_tick(n, 0);

        // Iterate в priority order: каждому agentu пробуем выполнить staged action.
        for (int i : order) {
            if (action_idx[i] >= static_cast<int>(env->staged_actions[i].size())) {
                continue;
            }
            const Action act = env->staged_actions[i][action_idx[i]];
            if (act == Action::CR) {
                sim_ori[i] = (sim_ori[i] + 1) % 4;
                action_idx[i]++;
                if (t == 0 && !output_committed[i]) {
                    agent_command[i] = ExecutionCommand::GO;
                    output_committed[i] = 1;
                }
                continue;
            }
            if (act == Action::CCR) {
                sim_ori[i] = (sim_ori[i] - 1 + 4) % 4;
                action_idx[i]++;
                if (t == 0 && !output_committed[i]) {
                    agent_command[i] = ExecutionCommand::GO;
                    output_committed[i] = 1;
                }
                continue;
            }
            if (act != Action::FW) {
                continue;
            }
            if (swap_blocked[i]) {
                continue;
            }
            const int ori = sim_ori[i];
            if (ori < 0 || ori >= 4) {
                continue;
            }
            const int next_loc = sim_loc[i] + moves[ori];
            if (next_loc < 0 || next_loc >= map_size) {
                continue;
            }
            // Reserved by another agent на этом sim-tick'е?
            if (reserved[next_loc] != -1 && reserved[next_loc] != i) {
                continue;
            }
            // Cell occupied by other agent who hasn't moved this tick?
            const int occ = cell_occupant[next_loc];
            if (occ != -1 && occ != i && !moved_this_tick[occ]) {
                continue;
            }
            // Apply move в симуляции.
            reserved[next_loc] = i;
            sim_loc[i] = next_loc;
            moved_this_tick[i] = 1;
            action_idx[i]++;
            if (t == 0 && !output_committed[i]) {
                agent_command[i] = ExecutionCommand::GO;
                output_committed[i] = 1;
            }
        }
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


bool MicroExecutor::mcp(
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
    agent_command[agent_id] = ExecutionCommand::GO;
    curr_decision[agent_id] = true;
    return true;
}

} // namespace micro_executor
} // namespace straple
