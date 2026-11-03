#pragma once

// Rolling-family Executor policy surface for the starter-kit `class Executor`
// (see inc/Executor.h). The behaviour lives in executor_rolling_policy_common.cpp
// (the free functions declared below); this header is its public surface.
//
// Policy (DEFAULT | ROLLING | CHAIN_PUSH | SMART) is selected at runtime via
// env LORR_EXECUTOR, default SUBMISSION_CONFIG.executor (see CMakeLists.txt and
// solution/src/utils/config.hpp). The single dispatch in executor_dispatch.cpp
// implements the Executor::* methods and delegates either to the starter-kit
// DefaultPlanner::execute_* (DEFAULT) or to these rolling_executor free
// functions with rolling_defaults / chain_push_defaults config.

#include "Executor.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include <executor/executor.hpp>

#include <string>
#include <unordered_set>
#include <vector>


namespace straple {
namespace rolling_executor {

// Behavioural knobs for the "rolling" family. Every field can be overridden
// via an env var of the same semantic (see apply_env_overrides).
struct PolicyConfig {
    // Stable-sort agents by blocked_fw_ticks (oldest-blocked first). Improves
    // fairness under congestion.
    bool use_blocked_priority = true;

    // If the LoRR side reports the agent is currently delayed (State.delay.inDelay)
    // force STOP; otherwise we still try GO (default — let the simulator decide).
    bool stop_if_delayed = false;

    // Allow "chain push": an agent can move even if its target cell is held by
    // another agent in the TPG queue, provided that agent is first in the queue
    // and can vacate this tick (we recursively decide_go for the blocker).
    bool use_chain_push = true;

    // Threshold: only activate chain-push once the candidate has been
    // blocked on FW for at least this many ticks. 0 = always.
    int chain_push_min_blocked = 0;

    // Secondary bypass: if the reservation queue contains this agent and
    // the front-of-queue agent is physically absent from the cell (i.e.
    // already moved away), treat the cell as free.
    bool use_queue_bypass = false;

    // -------------------------------------------------------------------
    // CHAIN_PUSH extensions (default OFF in ROLLING, ON in CHAIN_PUSH).
    // -------------------------------------------------------------------

    // If true, chain-push is allowed for ANY agent in the reservation queue
    // (not only the immediate follower, i.e. index 1). Together with a deeper
    // recursion this unlocks tight-packed trains of agents.
    bool chain_push_unlimited = false;

    // Max recursion depth in decide_go when chaining pushes. Rolling default
    // keeps this at 1 (equivalent to the historical behaviour); CHAIN_PUSH
    // raises it to a larger cap to drain longer FW trains.
    int chain_push_max_depth = 1;

    // Head-on swap detection. TPG резервирует только destination cell; swap
    // conflict (i: A→B, j: B→A) проходит TPG (i резервирует B как front,
    // j резервирует A как front), но Simulator/ActionModel потом дропает обоих
    // в pErr (cells пересекаются на тике). Это лечит lightweight pre-pass
    // в next_command: для каждого агента смотрим cell_occupant[next_loc] —
    // если занят агентом j, чья orientation == opposite(my orientation)
    // и staged.front() == FW → head-on. Tiebreak по id (lower wins),
    // higher id заранее STOP.
    // Env: `LORR_EXECUTOR_EDGE_RESERVATIONS` bool. Default OFF.
    bool use_edge_reservations = false;
};

struct DebugConfig {
    bool staged_log = false;
    std::unordered_set<int> watch_agents;
};

// Apply env-var overrides on top of the caller-provided defaults. Env names:
//   LORR_EXECUTOR_BLOCKED_PRIORITY          bool
//   LORR_EXECUTOR_STOP_IF_DELAYED           bool
//   LORR_EXECUTOR_CHAIN_PUSH                bool
//   LORR_EXECUTOR_CHAIN_PUSH_MIN_BLOCKED    int  (>= 0)
//   LORR_EXECUTOR_QUEUE_BYPASS              bool
//   LORR_EXECUTOR_CHAIN_PUSH_UNLIMITED      bool
//   LORR_EXECUTOR_CHAIN_PUSH_MAX_DEPTH      int  (>= 1)
//   LORR_EXECUTOR_EDGE_RESERVATIONS         bool
PolicyConfig apply_env_overrides(PolicyConfig defaults);

// Debug env:
//   LORR_EXECUTOR_DEBUG_STAGED              bool (enables staged_log block)
//   LORR_EXECUTOR_DEBUG_AGENTS              csv-list of agent ids to trace
DebugConfig load_debug_from_env();

// Small env helpers exposed for the thin policy wrappers / tests.
bool env_bool(const char *name, bool default_value);
int env_int(const char *name, int default_value);

// Single character tag for an Action (used in debug lines). Stable across
// policies so log greps behave the same.
const char *action_tag(Action a);
std::string queue_to_string(const std::vector<Action> &q, std::size_t max_show = 16);

// RollingExecutor — policy для ROLLING и CHAIN_PUSH. Один класс с двумя
// настройками PolicyConfig: get_executor создаёт отдельные singleton'ы с
// rolling_defaults() и chain_push_defaults(). Тела методов — бывшие
// initialize_policy / append_plan_to_staged / next_command_with_config /
// mcp_default; они отличаются между ROLLING и CHAIN_PUSH только тем, как
// decide_go в next_command гонится за блокирующими (через policy_defaults).
class RollingExecutor final : public exec::Executor {
public:
    RollingExecutor(PolicyConfig defaults, uint32_t threads)
        : exec::Executor(threads), policy_defaults(defaults) {}

    void initialize(::Executor *host, int preprocess_time_limit) override;

    std::vector<State> process_new_plan(::Executor *host, int sync_time_limit,
            Plan &plan_struct, std::vector<std::vector<Action>> &staged_actions) override;

    void next_command(::Executor *host, int exec_time_limit,
            std::vector<ExecutionCommand> &agent_command) override;

    bool mcp(::Executor *host, int agent_id, std::vector<bool> &curr_decision,
            std::vector<ExecutionCommand> &agent_command) override;

private:
    // Fair-scheduling state, прежде хранившееся в global map keyed by Executor*
    // (один процесс = один ::Executor); теперь — члены singleton'а, lazily
    // resized to N agents.
    std::vector<int> &blocked_fw_ticks(int n);
    std::vector<char> &last_fw_attempt(int n);

    PolicyConfig policy_defaults;
    std::vector<int> blocked_fw_ticks_storage;
    std::vector<char> last_fw_attempt_storage;
};

} // namespace rolling_executor
} // namespace straple
