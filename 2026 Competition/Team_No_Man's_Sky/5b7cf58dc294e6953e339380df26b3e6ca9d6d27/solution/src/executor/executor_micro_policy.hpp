#pragma once

// MICRO executor policy — full window-MCP в next_command.
//
// Идея: каждый тик в next_command делать короткую симуляцию вперёд по
// staged_actions (window=W тиков). На основе результата симуляции выбираем
// GO/STOP так, чтобы максимизировать throughput с учётом будущих коллизий.
//
// Это похоже на DEFAULT/SMART process_new_plan MCP, но запускается **каждый
// тик в next_command** (не один раз на planning round). Это даёт executor'у
// reactivity к runtime разногласию predicted vs system_states (delays, swaps).
//
// Алгоритм next_command:
//   1) Snapshot env->system_states + staged_actions[i] (read-only).
//   2) Forward-симулируем W тиков:
//      - На каждом тике для каждого агента: попробовать staged[action_idx[i]].
//      - Cell-occupant + edge-reservation tracking (per simulated tick).
//      - На FW коллизии: priority-based tiebreak (blocked desc, then id).
//      - На swap conflict (head-on): lower-id wins.
//   3) Решение GO/STOP на текущий тик берётся из first iteration.
//
// process_new_plan: простой стейджинг plan'а в staged. predicted_states =
// forward-simulation staged через window_size (без collision check, как
// LOOKAHEAD).
//
// API совместимы с другими executor'ами через executor_dispatch.cpp.

#include "Executor.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include <executor/executor.hpp>

#include <vector>


namespace straple {
namespace micro_executor {

// MicroExecutor — full window-MCP в next_command. Тела методов — бывшие
// micro_executor::{initialize_policy, process_new_plan, next_command,
// mcp_dispatch}.
class MicroExecutor final : public exec::Executor {
public:
    explicit MicroExecutor(uint32_t threads) : exec::Executor(threads) {}

    void initialize(::Executor *host, int preprocess_time_limit) override;

    std::vector<State> process_new_plan(::Executor *host, int sync_time_limit,
            Plan &plan_struct, std::vector<std::vector<Action>> &staged_actions) override;

    void next_command(::Executor *host, int exec_time_limit,
            std::vector<ExecutionCommand> &agent_command) override;

    bool mcp(::Executor *host, int agent_id, std::vector<bool> &curr_decision,
            std::vector<ExecutionCommand> &agent_command) override;

private:
    // Blocked counter (для priority sort внутри MCP), прежде в global map
    // keyed by Executor*; теперь — член singleton'а, lazily resized to N agents.
    std::vector<int> &micro_blocked_counters(int n);

    std::vector<int> blocked_counters_storage;
};

} // namespace micro_executor
} // namespace straple
