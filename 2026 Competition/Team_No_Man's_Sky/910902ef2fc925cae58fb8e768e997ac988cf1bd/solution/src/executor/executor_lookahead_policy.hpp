#pragma once

// LOOKAHEAD executor policy — без TPG-pre-reservation.
//
// Идея: TPG-pre-reservation в process_new_plan хороша когда planner отдает
// многошаговый план (EPIBT depth=3+), но проблематична на single-step intent
// (DEFAULT/TFOG). Когда planner на каждом round'е говорит «сейчас iди FW в X»,
// TPG-pre-reservation удерживает stale-reservation между round'ами, что
// вызывает sub-optimal STOP'ы (cell helduemo by TPG, но agent уже передумал).
//
// LOOKAHEAD не использует pre-reservation. process_new_plan просто стейджит
// plan в staged_actions без TPG-build. next_command каждый тик решает
// GO/STOP per agent через runtime collision detection:
//   - Cell-occupant: i хочет FW в next_loc, который занят j физически →
//     STOP (если j не двигается) ИЛИ GO с расчётом chain (если j move'нется).
//   - Edge-collision (head-on swap): i и j движутся встречно → tiebreak по id.
//
// API совместимы с другими executor'ами через executor_dispatch.cpp.

#include "Executor.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include <executor/executor.hpp>

#include <vector>


namespace straple {
namespace lookahead_executor {

// LookaheadExecutor — policy без TPG-pre-reservation. Тела методов — бывшие
// lookahead_executor::{initialize_policy, process_new_plan, next_command,
// mcp_dispatch}.
class LookaheadExecutor final : public exec::Executor {
public:
    explicit LookaheadExecutor(uint32_t threads) : exec::Executor(threads) {}

    void initialize(::Executor *host, int preprocess_time_limit) override;

    // process_new_plan: стейджит plan в staged без TPG. predicted_states =
    // forward-сим staged через window_size шагов (без collision check — это
    // делает next_command). Validation prefix остаётся валидным.
    std::vector<State> process_new_plan(::Executor *host, int sync_time_limit,
            Plan &plan_struct, std::vector<std::vector<Action>> &staged_actions) override;

    // next_command: per-tick GO/STOP через cell-occupant + chain-push.
    void next_command(::Executor *host, int exec_time_limit,
            std::vector<ExecutionCommand> &agent_command) override;

    // MCP API (Executor::mcp dispatcher target).
    bool mcp(::Executor *host, int agent_id, std::vector<bool> &curr_decision,
            std::vector<ExecutionCommand> &agent_command) override;

private:
    // Blocked counter (для adaptive trigger chain-push), прежде в global map
    // keyed by Executor*; теперь — член singleton'а, lazily resized to N agents.
    std::vector<int> &lookahead_blocked_counters(int n);

    std::vector<int> blocked_counters_storage;
};

} // namespace lookahead_executor
} // namespace straple
