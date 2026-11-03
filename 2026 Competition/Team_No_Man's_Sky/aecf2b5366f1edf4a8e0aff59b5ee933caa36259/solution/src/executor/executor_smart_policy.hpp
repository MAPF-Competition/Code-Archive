#pragma once

// SMART executor policy — multi-step-aware clone of DefaultPlanner::execute_*
// (default_planner/default_executor.cpp:27-279) с двумя доработками:
//   1) Состояние живёт в members `Executor` (executor->tpg, executor->
//      predicted_states, executor->previous_locations, executor->window_size)
//      вместо глобальных namespace-переменных, как у default_planner. Это
//      изолирует его от "starter-kit" executor'а — оба могут сосуществовать.
//   2) Жёсткие ASSERT-инварианты (ASSERT 263 у default) сохранены: если они
//      срабатывают, tpg рассинхронизировался с system_states — требуется
//      диагностика, а не silent-continue как у rolling-executor.
//
// Зачем вообще новый executor: см. diagnostics/rolling_already_used_bug.md.
// Коротко: ROLLING / CHAIN_PUSH не умеют counter-aware pre-sim + inter-agent
// collision check. Давать им multi-step plans от EPIBT (горизонт до depth 3
// атомарных действий) → predicted_states получает two agents в одной клетке
// → EPIBT::add_path assert 31 на следующем planning-цикле. Single-step-only
// bridge-gate (текущая защита) откатывает benefit multi-step на них.
//
// SMART принимает multi-step plans без crash'а и даёт throughput >= DEFAULT
// executor (сопоставимо с чистым default_executor.cpp), при этом существует
// рядом с ROLLING/CHAIN_PUSH без изменения их кода.
//
// Выбирается через `LORR_EXECUTOR=SMART` (или `get_config().executor.type` в
// solution/src/utils/config.hpp).

#include "Executor.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include <executor/executor.hpp>

#include <vector>


namespace straple {
namespace smart_executor {

// SmartExecutor — multi-step-aware policy (SMART / SMART_CHAIN / SMART_ADAPT /
// SMART_BEST). Тела методов — бывшие smart_executor::{initialize_policy,
// process_new_plan, next_command, mcp_dispatch}.
class SmartExecutor final : public exec::Executor {
public:
    explicit SmartExecutor(uint32_t threads) : exec::Executor(threads) {}

    // Настраивает tpg / window_size / previous_locations — инвариант
    // "tpg[sys_loc[i]].front() == i" будет установлен в первом process_new_plan
    // (засеивание при system_timestep == 0).
    void initialize(::Executor *host, int preprocess_time_limit) override;

    // Двухпроходная обработка:
    //   First pass:  staged_actions += plan (skip W/NA); tpg += FW-reservations
    //                в порядке plan-index'а. curr_states advance'ится наивно
    //                (1 F = 1 cell) — это нужно как "адрес" для tpg-reservations,
    //                не как physical prediction.
    //   Second pass: mcp-симуляция из env->system_states (ground truth). Каждый
    //                tick window_size-раз: для каждого агента проверяем
    //                staged_actions[i][action_index[i]] — если FW, валидируем
    //                через tpg[next_loc].front() == i. На move'е — pop
    //                tpg[pre_loc], push temp_tpg[new_loc]. На t==0 — seed
    //                temp_tpg всеми текущими позициями (default:177-183).
    //   Final:       staged_actions обрезается до action_index'а (default:197-199).
    //                predicted_states = curr_states (mcp result, collision-free).
    //                tpg = temp_tpg (reflects mcp actual movements + seeds).
    //
    // Возвращает predicted_states — они становятся env->curr_states для
    // следующего planning-цикла через Simulator::sync_shared_env (src/Simulator
    // .cpp:343). По инварианту mcp два агента не могут попасть в одну клетку:
    // tpg[X].front() == i — эксклюзивный guard.
    std::vector<State> process_new_plan(::Executor *host, int sync_time_limit,
            Plan &plan_struct, std::vector<std::vector<Action>> &staged_actions) override;

    // Каждый simulator-tick обновляет tpg по фактическому движению прошлого
    // tick'а (pop tpg[prev_loc] при move'е, default:220-232), затем для каждого
    // агента вызывает mcp.
    void next_command(::Executor *host, int exec_time_limit,
            std::vector<ExecutionCommand> &agent_command) override;

    // Смотрит staged_actions[i].front() и решает GO/STOP по тому же правилу, что
    // DefaultPlanner::mcp (default:241-279):
    //   - empty staged ⇒ STOP (no action queued).
    //   - rotation/wait ⇒ GO (no TPG interaction).
    //   - FW: GO если tpg[next_loc] empty OR front() == i, иначе STOP.
    bool mcp(::Executor *host, int agent_id, std::vector<bool> &curr_decision,
            std::vector<ExecutionCommand> &agent_command) override;

private:
    // Fair-scheduling counter (blocked_counters) и per-tick head-on swap
    // blocklist (swap_blocked_state), прежде в global map keyed by Executor*;
    // теперь — члены singleton'а, lazily resized to N agents.
    std::vector<int> &blocked_counters(int n);
    std::vector<char> &swap_blocked_state(int n);

    std::vector<int> blocked_counters_storage;
    std::vector<char> swap_blocked_storage;
};

} // namespace smart_executor
} // namespace straple
