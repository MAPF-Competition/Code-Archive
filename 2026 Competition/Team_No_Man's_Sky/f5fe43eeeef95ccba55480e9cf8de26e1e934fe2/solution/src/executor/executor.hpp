#pragma once

#include "Executor.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include <environment/info.hpp>

#include <array>
#include <vector>


namespace straple {
namespace exec {

// Дельты location для 4 ориентаций (0=E, 1=S, 2=W, 3=N) на тороидальной
// сетке env->cols. Единый источник истины для порядка ориентаций — раньше
// был размножен copy-paste'ом по каждому policy-namespace (make_moves) и
// сырыми `int moves[4]` в rolling_common.
[[nodiscard]] inline std::array<int, 4> orientation_moves(const SharedEnvironment *env) {
    return {1, env->cols, -1, -env->cols};
}

// Сброс transient-полей State перед возвратом predicted_states из
// process_new_plan: планировщик следующего раунда должен видеть чистый
// predicted без in-flight движения (counter/current_action/delay).
inline void clear_transient(::State &state) {
    state.counter.count = 0;
    state.current_action = Action::NA;
    state.delay.inDelay = 0;
}

// Базовый dispatch-класс executor'а. Конкретный executor (policy) реализует
// четыре чисто-виртуальных метода, получая `host` — указатель на starter-kit
// `::Executor` (inc/Executor.h, неизменяемый), через который читает/пишет его
// члены (host->tpg, host->predicted_states, host->previous_locations,
// host->window_size). Тела методов — это бывшие policy-free-функции
// (straple::rolling_executor::* и т.п.), поглощённые в классы 1-в-1.
//
// В отличие от Scheduler (свежий инстанс на каждый вызов — межтиковые кэши
// обязаны оставаться неактивными, см. scheduler/scheduler.hpp), executor по
// своей природе СТАТЕЕН между тиками, поэтому get_executor возвращает
// PERSISTENT singleton (function-local-static): один долгоживущий объект на
// процесс, его состояние переживает тики — эквивалент прежнего хранения
// per-Executor* keyed-by-pointer (один процесс = один ::Executor).
class Executor {
public:
    // threads — сколько потоков executor может использовать для параллельного
    // прохода (0 = сам поток, N = launch_threads(N)). Аналогично Scheduler/EPIBTX.
    // В отличие от Scheduler (свежий инстанс на каждый вызов, см. scheduler.hpp)
    // executor — persistent singleton (см. get_executor), поэтому threads_
    // фиксируется при первой конструкции; config.threads — процесс-константа
    // (LORR_THREADS, см. utils/config.cpp), так что это эквивалентно per-tick
    // передаче threads у Scheduler.
    explicit Executor(uint32_t threads) : threads_(threads) {}

    virtual ~Executor() = default;

    virtual void initialize(::Executor *host, int preprocess_time_limit) = 0;

    virtual std::vector<State> process_new_plan(::Executor *host, int sync_time_limit,
            Plan &plan, std::vector<std::vector<Action>> &staged_actions) = 0;

    virtual void next_command(::Executor *host, int exec_time_limit,
            std::vector<ExecutionCommand> &agent_command) = 0;

    virtual bool mcp(::Executor *host, int agent_id, std::vector<bool> &curr_decision,
            std::vector<ExecutionCommand> &agent_command) = 0;

protected:
    uint32_t threads_ = 0;
};

// Персистентный singleton policy на каждый ExecutorType. Варианты схлопываются
// как в прежнем executor_backend(): SMART / SMART_CHAIN / SMART_ADAPT /
// SMART_BEST → SmartExecutor; ROLLING и CHAIN_PUSH → RollingExecutor (разные
// PolicyConfig-дефолты); DEFAULT → DefaultExecutor; неизвестный тип →
// FAILED_ASSERT + DefaultExecutor fallback.
Executor &get_executor(ExecutorType type, uint32_t threads);

} // namespace exec
} // namespace straple
