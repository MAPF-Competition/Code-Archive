#pragma once

// PRIORITY_TPG executor policy — PIBT-style на executor-стадии.
//
// Идея B5 из solution/readme/executor/improve.md (2026-05-07).
//
// Ключевое отличие от DEFAULT/SMART: TPG (таблица резерваций) **не**
// сохраняется между tick'ами, а пересобирается каждый next_command(tick)
// заново на основе физического env->system_states. Агенты обрабатываются
// в порядке приоритета: ближе к цели + длиннее staged-план = выше
// приоритет; долго стоявшие в STOP получают age-bonus (anti-starvation);
// застрявшие в delay получают penalty.
//
// Лечит head-of-line blocking в DEFAULT/SMART: когда tpg[X].front() == A,
// но A в delay или просто впереди в очереди, в DEFAULT B (физически
// способный безопасно пройти X) стоит. В PRIORITY_TPG приоритет A падает
// (delay penalty / голод задних), B обходит его и получает GO.
//
// Prefix-invariant сохраняется: только GO/STOP, staged_actions не
// переписываем (см. validate_staged_actions_prefix в src/Simulator.cpp).
//
// Параметры — см. PriorityTpgConfig в utils/config.hpp.

#include "Executor.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include <executor/executor.hpp>

#include <vector>


namespace straple {
namespace priority_tpg_executor {

// PriorityTpgExecutor — PIBT-style policy на executor-стадии (таблица
// резерваций пересобирается каждый next_command). Тела методов — бывшие
// priority_tpg_executor::{initialize_policy, process_new_plan, next_command,
// mcp_dispatch}.
class PriorityTpgExecutor final : public exec::Executor {
public:
    explicit PriorityTpgExecutor(uint32_t threads) : exec::Executor(threads) {}

    void initialize(::Executor *host, int preprocess_time_limit) override;

    std::vector<State> process_new_plan(::Executor *host, int sync_time_limit,
            Plan &plan_struct, std::vector<std::vector<Action>> &staged_actions) override;

    void next_command(::Executor *host, int exec_time_limit,
            std::vector<ExecutionCommand> &agent_command) override;

    bool mcp(::Executor *host, int agent_id, std::vector<bool> &curr_decision,
            std::vector<ExecutionCommand> &agent_command) override;

private:
    // Blocked counter (anti-starvation age bonus), прежде в global map keyed by
    // Executor*; теперь — член singleton'а, lazily resized to N agents.
    std::vector<int> &blocked_counters_state(int n);

    std::vector<int> blocked_counters_storage;
};

// Sweep-collision finalizer: для каждого агента берём intended action
// (как правило staged.front()), прогоняем continuous-time recursive
// resolve (зеркалит ActionModel.step). Возвращает chose_requested[i]:
// 1 если ActionModel пропустил бы intended[i], 0 если downgrade'нул бы
// в W. Использует тот же алгоритм что внутри next_command финализатора,
// но без priority sort / reservation fixpoint — pure check.
//
// Применение: MICRO_PLANNER пишет staged_actions через side-channel,
// дальше эта функция возвращает chose_requested и caller STOP'ит
// агентов с 0.
void predict_resolve_external(
        SharedEnvironment *env,
        const std::vector<State> &prev_states,
        const std::vector<Action> &intended_actions,
        std::vector<char> &out_chose_requested);

} // namespace priority_tpg_executor
} // namespace straple
