// Shared implementation for rolling-family Executor policies.
// See executor_rolling_policy.hpp for the public surface and the reason
// we split behaviour between this TU and the thin per-policy wrappers.

#include "executor_rolling_policy.hpp"

#include <utils/log.hpp>

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <mutex>
#include <numeric>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_map>


namespace straple {
namespace rolling_executor {

namespace {

// ---------------------------------------------------------------------------
// Env helpers
// ---------------------------------------------------------------------------
//
// Кэшируем env-чтения в map<name → value> с once-init на ключ. Раньше
// `getenv` дёргался на каждый next_command-call (см. todo.md §5),
// что измеримо на длинных runs (steps=2000 × N тиков × N executor-policy
// чтений per tick). Теперь — `getenv` ровно 1 раз на каждое уникальное
// `name`, дальше map-lookup из shared cache.
//
// Race: для thread-safety используется std::mutex вокруг unordered_map
// access. На горячем пути (после первого getenv'а) это сводится к
// одному mutex_lock/unlock per call — заметно быстрее `getenv` (который
// внутри тоже синхронизируется + lookup в env-table).
//
// NB: значения env-переменных предполагаются неизменными на всё время
// жизни процесса — это всегда так в наших sub-команд'ах
// (`./build/lifelong ...`). Если нужен runtime-refresh — env-флаг можно
// пересмотреть, но сейчас не требуется.

bool env_bool_impl(const char *name, bool default_value) {
    static std::mutex cache_mutex;
    static std::unordered_map<std::string, bool> cache;
    {
        std::lock_guard<std::mutex> guard(cache_mutex);
        const auto it = cache.find(name);
        if (it != cache.end()) {
            return it->second;
        }
    }
    const char *p = std::getenv(name);
    bool result = default_value;
    if (p != nullptr && p[0] != '\0') {
        if ((p[0] == '0' && p[1] == '\0') ||
                p[0] == 'f' || p[0] == 'F' ||
                p[0] == 'n' || p[0] == 'N') {
            result = false;
        } else {
            result = true;
        }
    }
    {
        std::lock_guard<std::mutex> guard(cache_mutex);
        cache.emplace(name, result);
    }
    return result;
}

int env_int_impl(const char *name, int default_value) {
    static std::mutex cache_mutex;
    static std::unordered_map<std::string, int> cache;
    {
        std::lock_guard<std::mutex> guard(cache_mutex);
        const auto it = cache.find(name);
        if (it != cache.end()) {
            return it->second;
        }
    }
    const char *p = std::getenv(name);
    int result = default_value;
    if (p != nullptr && p[0] != '\0') {
        try {
            result = std::stoi(std::string(p));
        } catch (...) {
            result = default_value;
        }
    }
    {
        std::lock_guard<std::mutex> guard(cache_mutex);
        cache.emplace(name, result);
    }
    return result;
}

// ---------------------------------------------------------------------------
// Debug line formatting
// ---------------------------------------------------------------------------

const char *action_tag_impl(Action a) {
    if (a == Action::FW) return "F";
    if (a == Action::CR) return "R";
    if (a == Action::CCR) return "C";
    if (a == Action::W) return "w";
    return "?";
}

std::string queue_to_string_impl(const std::vector<Action> &q, std::size_t max_show) {
    std::ostringstream o;
    o << "[";
    for (std::size_t i = 0; i < q.size() && i < max_show; i++) {
        if (i > 0) o << ",";
        o << action_tag_impl(q[i]);
    }
    if (q.size() > max_show) o << ",...";
    o << "] len=" << q.size();
    return o.str();
}

} // namespace

// ---------------------------------------------------------------------------
// Public helpers (hpp)
// ---------------------------------------------------------------------------

bool env_bool(const char *name, bool default_value) {
    return env_bool_impl(name, default_value);
}

int env_int(const char *name, int default_value) {
    return env_int_impl(name, default_value);
}

const char *action_tag(Action a) {
    return action_tag_impl(a);
}

std::string queue_to_string(const std::vector<Action> &q, std::size_t max_show) {
    return queue_to_string_impl(q, max_show);
}

std::vector<int> &RollingExecutor::blocked_fw_ticks(int n) {
    if (static_cast<int>(blocked_fw_ticks_storage.size()) != n) {
        blocked_fw_ticks_storage.assign(n, 0);
    }
    return blocked_fw_ticks_storage;
}

std::vector<char> &RollingExecutor::last_fw_attempt(int n) {
    if (static_cast<int>(last_fw_attempt_storage.size()) != n) {
        last_fw_attempt_storage.assign(n, 0);
    }
    return last_fw_attempt_storage;
}

PolicyConfig apply_env_overrides(PolicyConfig config) {
    config.use_blocked_priority = env_bool_impl(
            "LORR_EXECUTOR_BLOCKED_PRIORITY", config.use_blocked_priority);
    config.stop_if_delayed = env_bool_impl(
            "LORR_EXECUTOR_STOP_IF_DELAYED", config.stop_if_delayed);
    config.use_chain_push = env_bool_impl(
            "LORR_EXECUTOR_CHAIN_PUSH", config.use_chain_push);
    config.chain_push_min_blocked = std::max(0, env_int_impl(
            "LORR_EXECUTOR_CHAIN_PUSH_MIN_BLOCKED", config.chain_push_min_blocked));
    config.use_queue_bypass = env_bool_impl(
            "LORR_EXECUTOR_QUEUE_BYPASS", config.use_queue_bypass);
    config.chain_push_unlimited = env_bool_impl(
            "LORR_EXECUTOR_CHAIN_PUSH_UNLIMITED", config.chain_push_unlimited);
    config.chain_push_max_depth = std::max(1, env_int_impl(
            "LORR_EXECUTOR_CHAIN_PUSH_MAX_DEPTH", config.chain_push_max_depth));
    config.use_edge_reservations = env_bool_impl(
            "LORR_EXECUTOR_EDGE_RESERVATIONS", config.use_edge_reservations);
    return config;
}

DebugConfig load_debug_from_env() {
    DebugConfig d;
    d.staged_log = env_bool_impl("LORR_EXECUTOR_DEBUG_STAGED", false);
    const char *p = std::getenv("LORR_EXECUTOR_DEBUG_AGENTS");
    if (p != nullptr) {
        const std::string s(p);
        std::size_t i = 0;
        while (i < s.size()) {
            while (i < s.size() && (s[i] == ' ' || s[i] == ',')) i++;
            std::size_t j = i;
            while (j < s.size() && s[j] >= '0' && s[j] <= '9') j++;
            if (j > i) {
                d.watch_agents.insert(std::stoi(s.substr(i, j - i)));
            }
            i = j;
        }
    }
    return d;
}

// ---------------------------------------------------------------------------
// Executor::initialize body
// ---------------------------------------------------------------------------

void RollingExecutor::initialize(::Executor *host, int /*preprocess_time_limit*/) {
    ::Executor *executor = host;
    executor->tpg.resize(executor->env->map.size());
    executor->previous_locations.resize(executor->env->num_of_agents, -1);
    // ProcessPlanType — свободный enum в inc/Executor.h, не nested (APPEND_ONE
    // и APPEND_WINDOW — сами имена в глобальной области).
    if (executor->process_plan_type == APPEND_WINDOW) {
        executor->window_size =
                executor->env->min_planner_communication_time /
                (executor->env->action_time * executor->env->max_counter);
        if (executor->window_size < 1) executor->window_size = 1;
    } else if (executor->process_plan_type == APPEND_ONE) {
        executor->window_size = 1;
    } else {
        executor->window_size = INT_MAX;
    }

    auto &blocked = blocked_fw_ticks(executor->env->num_of_agents);
    auto &attempted = last_fw_attempt(executor->env->num_of_agents);
    std::fill(blocked.begin(), blocked.end(), 0);
    std::fill(attempted.begin(), attempted.end(), 0);
}

// ---------------------------------------------------------------------------
// Executor::process_new_plan body
// ---------------------------------------------------------------------------

std::vector<State> RollingExecutor::process_new_plan(
        ::Executor *host,
        int /*sync_time_limit*/,
        Plan &plan_struct,
        std::vector<std::vector<Action>> &staged_actions) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;

    if (executor->predicted_states.size() != static_cast<std::size_t>(env->num_of_agents)) {
        executor->predicted_states = env->system_states;
    }

    auto curr_states = executor->predicted_states;

    const DebugConfig dbg = load_debug_from_env();
    const bool ex_staged_log = dbg.staged_log;
    const auto &ex_watch = dbg.watch_agents;

    if (ex_staged_log) {
        const int depth = plan_struct.actions.empty()
                ? 0
                : static_cast<int>(plan_struct.actions[0].size());
        LOG(EXEC, DEBUG, "[executor_staged] process_new_plan system_timestep=", env->system_timestep,
            " num_agents=", env->num_of_agents, " plan_depth=", depth,
            " window_size=", executor->window_size);
        for (int ag : ex_watch) {
            if (ag < 0 || ag >= env->num_of_agents) continue;
            const std::size_t ua = static_cast<std::size_t>(ag);
            std::ostringstream oss;
            oss << "[executor_staged] before agent=" << ag
                << " staged=" << (ua < staged_actions.size()
                                ? queue_to_string_impl(staged_actions[ua], 16)
                                : std::string("[]"));
            if (ua < env->system_states.size()) {
                oss << " system_loc=" << env->system_states[ua].location
                    << ",ori=" << env->system_states[ua].orientation;
            }
            if (ua < env->curr_states.size()) {
                oss << " curr_states_loc=" << env->curr_states[ua].location
                    << ",ori=" << env->curr_states[ua].orientation;
            }
            if (ua < executor->predicted_states.size()) {
                oss << " predicted_loc=" << executor->predicted_states[ua].location
                    << ",ori=" << executor->predicted_states[ua].orientation;
            }
            LOG(EXEC, DEBUG, oss.str());
        }
    }

    if (env->system_timestep == 0) {
        // Seed TPG with current locations so that FW ordering is well-defined
        // on the very first tick.
        for (int i = 0; i < env->num_of_agents; i++) {
            executor->tpg[env->curr_states[i].location].push_back(i);
            executor->previous_locations[i] = env->system_states[i].location;
        }
    }

    const auto moves = straple::exec::orientation_moves(env);
    const std::vector<std::vector<Action>> &plan = plan_struct.actions;
    if (plan.empty()) {
        return executor->predicted_states;
    }

    for (int timestep = 0; timestep < static_cast<int>(plan[0].size()); timestep++) {
        for (std::size_t i = 0; i < plan.size(); i++) {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            const Action act = plan[i][timestep];
            if (act == Action::FW) {
                const int fw_location = new_location + moves[curr_states[i].orientation];
                // Bounds-guard (зеркалит SmartExecutor::process_new_plan): в STEP
                // executor получает остаток горизонта, который как standalone-plan
                // от текущего состояния может содержать FW за границу карты →
                // tpg[OOB] segfault. В DEFAULT pipeline план всегда валиден, guard
                // не срабатывает (no-op).
                if (fw_location >= 0 &&
                        fw_location < static_cast<int>(executor->tpg.size())) {
                    new_location = fw_location;
                    executor->tpg[new_location].push_back(static_cast<int>(i));
                }
            } else if (act == Action::CR) {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            } else if (act == Action::CCR) {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1) new_orientation = 3;
            }
            executor->predicted_states[i].location = new_location;
            executor->predicted_states[i].orientation = new_orientation;
            executor->predicted_states[i].timestep += 1;
            curr_states[i] = executor->predicted_states[i];
            if (act != Action::NA && act != Action::W) {
                if (ex_staged_log && ex_watch.count(static_cast<int>(i)) != 0U) {
                    LOG(EXEC, DEBUG, "[executor_staged] append agent=", i, " plan_col=", timestep,
                        " act=", action_tag_impl(act),
                        " pred_after_loc=", executor->predicted_states[i].location,
                        " pred_after_ori=", executor->predicted_states[i].orientation);
                }
                staged_actions[i].push_back(act);
            }
        }
    }

    if (ex_staged_log) {
        for (int ag : ex_watch) {
            if (ag < 0 || ag >= env->num_of_agents) continue;
            const std::size_t ua = static_cast<std::size_t>(ag);
            if (ua < staged_actions.size()) {
                LOG(EXEC, DEBUG, "[executor_staged] after agent=", ag,
                    " staged=", queue_to_string_impl(staged_actions[ua], 16));
            }
        }
    }
    return executor->predicted_states;
}

// ---------------------------------------------------------------------------
// Executor::next_command body
// ---------------------------------------------------------------------------
// Policy-aware: takes a PolicyConfig, so ROLLING and CHAIN_PUSH share all
// setup/teardown and only differ in how decide_go chases blockers.

void RollingExecutor::next_command(
        ::Executor *host,
        int /*exec_time_limit*/,
        std::vector<ExecutionCommand> &agent_command) {
    ::Executor *executor = host;
    const PolicyConfig config = apply_env_overrides(policy_defaults);
    SharedEnvironment *env = executor->env;
    const int n = env->num_of_agents;

    auto &blocked = blocked_fw_ticks(n);
    auto &last_attempt = last_fw_attempt(n);

    if (static_cast<int>(agent_command.size()) != n) {
        agent_command.assign(n, ExecutionCommand::STOP);
    } else {
        std::fill(agent_command.begin(), agent_command.end(), ExecutionCommand::STOP);
    }

    // ---- Refresh TPG from last tick's actual movement --------------------
    for (std::size_t i = 0; i < env->system_states.size(); i++) {
        const int prev_location = executor->previous_locations[i];
        const int curr_location = env->system_states[i].location;

        if (last_attempt[i]) {
            if (prev_location >= 0 && prev_location == curr_location) {
                if (blocked[i] < std::numeric_limits<int>::max() / 2) blocked[i]++;
            } else {
                blocked[i] = 0;
            }
        }
        last_attempt[i] = 0;

        if (prev_location < 0 || prev_location >= static_cast<int>(executor->tpg.size())) {
            executor->previous_locations[i] = curr_location;
            continue;
        }
        if (executor->tpg[prev_location].empty()) {
            executor->previous_locations[i] = curr_location;
            continue;
        }
        if (prev_location != curr_location &&
                executor->tpg[prev_location].front() == static_cast<int>(i)) {
            executor->tpg[prev_location].pop_front();
            executor->previous_locations[i] = curr_location;
        }
    }

    // ---- Choose processing order -----------------------------------------
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    if (config.use_blocked_priority) {
        std::stable_sort(order.begin(), order.end(), [&](int lhs, int rhs) {
            if (blocked[lhs] != blocked[rhs]) return blocked[lhs] > blocked[rhs];
            return lhs < rhs;
        });
    }

    const auto moves = straple::exec::orientation_moves(env);
    std::vector<int> cell_occupant(executor->tpg.size(), -1);
    for (int i = 0; i < static_cast<int>(env->system_states.size()); i++) {
        const int loc = env->system_states[i].location;
        if (loc >= 0 && loc < static_cast<int>(cell_occupant.size()) && cell_occupant[loc] == -1) {
            cell_occupant[loc] = i;
        }
    }

    // ---- Edge-reservation pre-pass: head-on swap detection ---------------
    // TPG резервирует destination cell, но не ребро. Если i хочет FW в cell,
    // занятую агентом j, чья orientation противоположна нашей и staged.front()=FW,
    // у нас head-on swap. Tiebreak по id (lower wins, higher gets STOP'ом).
    // Reasoning см. PolicyConfig::use_edge_reservations.
    std::vector<char> swap_blocked(n, 0);
    if (config.use_edge_reservations) {
        for (int i = 0; i < n; i++) {
            if (i >= static_cast<int>(env->staged_actions.size()) ||
                    env->staged_actions[i].empty()) {
                continue;
            }
            if (env->staged_actions[i].front() != Action::FW) {
                continue;
            }
            if (i >= static_cast<int>(env->system_states.size())) {
                continue;
            }
            const int loc_i = env->system_states[i].location;
            const int ori_i = env->system_states[i].orientation;
            if (ori_i < 0 || ori_i >= 4) {
                continue;
            }
            const int next_i = loc_i + moves[ori_i];
            if (next_i < 0 || next_i >= static_cast<int>(cell_occupant.size())) {
                continue;
            }
            const int j = cell_occupant[next_i];
            if (j < 0 || j == i || j >= n) {
                continue;
            }
            if (j >= static_cast<int>(env->system_states.size())) {
                continue;
            }
            const int ori_j = env->system_states[j].orientation;
            if (ori_j < 0 || ori_j >= 4) {
                continue;
            }
            // Head-on: j's orientation is opposite to i's.
            if ((ori_i + 2) % 4 != ori_j) {
                continue;
            }
            if (j >= static_cast<int>(env->staged_actions.size()) ||
                    env->staged_actions[j].empty()) {
                continue;
            }
            if (env->staged_actions[j].front() != Action::FW) {
                continue;
            }
            // Confirmed head-on. Lower id wins; higher id gets STOP.
            if (i > j) {
                swap_blocked[i] = 1;
            }
        }
    }

    std::vector<char> decided(n, 0);
    std::vector<char> visiting(n, 0);
    // `depth` tracks how deep chain-push recursion has gone so that policies
    // can cap it (ROLLING: 1; CHAIN_PUSH: large).
    std::function<bool(int, int)> decide_go = [&](int i, int depth) -> bool {
        if (i < 0 || i >= n) return false;
        if (decided[i]) return agent_command[i] == ExecutionCommand::GO;
        if (visiting[i]) return false; // cycle — break here, caller will STOP.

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
            // Rotations / waits: go immediately, no TPG interaction.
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
        if (config.stop_if_delayed && env->system_states[i].delay.inDelay) {
            decided[i] = 1;
            visiting[i] = 0;
            return false;
        }
        // Edge-reservation head-on swap: i is the higher-id loser → STOP.
        // Skip chain-push too — pushing into a head-on conflict is futile.
        if (config.use_edge_reservations && swap_blocked[i]) {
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

        bool can_go = false;
        if (next_location >= 0 && next_location < static_cast<int>(executor->tpg.size())) {
            const auto &queue = executor->tpg[next_location];
            if (queue.empty() || queue.front() == i) {
                can_go = true;
            } else {
                const int blocker = queue.front();
                if (config.use_queue_bypass) {
                    const bool i_is_reserved =
                            std::find(queue.begin(), queue.end(), i) != queue.end();
                    const bool blocker_present_now =
                            blocker >= 0 &&
                            blocker < static_cast<int>(env->system_states.size()) &&
                            env->system_states[blocker].location == next_location;
                    if (i_is_reserved && !blocker_present_now &&
                            cell_occupant[next_location] == -1) {
                        can_go = true;
                    }
                }

                if (!can_go && config.use_chain_push &&
                        blocked[i] >= config.chain_push_min_blocked &&
                        depth < config.chain_push_max_depth) {
                    // ROLLING: only the immediate follower (queue[1]) may chain.
                    // CHAIN_PUSH: any queue entry may chain — the recursion plus
                    // `visiting` set handle cycles, and the depth cap bounds cost.
                    bool is_eligible_follower;
                    if (config.chain_push_unlimited) {
                        is_eligible_follower =
                                std::find(queue.begin(), queue.end(), i) != queue.end();
                    } else {
                        int second = -1;
                        if (queue.size() >= 2) {
                            auto it = queue.begin();
                            ++it;
                            second = *it;
                        }
                        is_eligible_follower = (second == i);
                    }

                    if (is_eligible_follower &&
                            blocker >= 0 && blocker < n &&
                            blocker != i &&
                            blocker < static_cast<int>(env->staged_actions.size()) &&
                            !env->staged_actions[blocker].empty() &&
                            env->staged_actions[blocker].front() == Action::FW &&
                            blocker < static_cast<int>(env->system_states.size()) &&
                            env->system_states[blocker].location == next_location &&
                            !env->system_states[blocker].delay.inDelay &&
                            decide_go(blocker, depth + 1)) {
                        can_go = true;
                    }
                }
            }
        }

        if (can_go) agent_command[i] = ExecutionCommand::GO;
        decided[i] = 1;
        visiting[i] = 0;
        return can_go;
    };

    for (int i : order) {
        decide_go(i, 0);
    }

    // ---- Bookkeeping for FW attempts this tick ---------------------------
    for (int i = 0; i < n; i++) {
        if (i >= static_cast<int>(env->staged_actions.size()) ||
                env->staged_actions[i].empty()) {
            continue;
        }
        if (env->staged_actions[i].front() != Action::FW) {
            if (agent_command[i] == ExecutionCommand::GO) blocked[i] = 0;
            continue;
        }
        if (agent_command[i] == ExecutionCommand::GO) {
            last_attempt[i] = 1;
        } else {
            if (blocked[i] < std::numeric_limits<int>::max() / 2) blocked[i]++;
        }
    }
}

// ---------------------------------------------------------------------------
// Executor::mcp body
// ---------------------------------------------------------------------------
// Kept for API completeness — the "rolling" family doesn't drive next_command
// through mcp, but the starter-kit base class declares the pure-virtual-ish
// hook. Implementation mirrors the historical default: pop waits, attempt FW,
// give up on contention.

bool RollingExecutor::mcp(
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
        return false;
    }
    const auto moves = straple::exec::orientation_moves(env);
    const int curr_location = env->system_states[agent_id].location;
    const int curr_orientation = env->system_states[agent_id].orientation;
    const int next_location = curr_location + moves[curr_orientation];
    if (next_location < 0 || next_location >= static_cast<int>(executor->tpg.size())) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    if (executor->tpg[next_location].empty() ||
            executor->tpg[next_location].front() == agent_id) {
        agent_command[agent_id] = ExecutionCommand::GO;
        curr_decision[agent_id] = true;
        return true;
    }
    agent_command[agent_id] = ExecutionCommand::STOP;
    curr_decision[agent_id] = true;
    return false;
}

} // namespace rolling_executor
} // namespace straple
