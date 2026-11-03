#pragma once

// =====================================================================
// AsyncStepPlanner — фоновый планер для PlannerMode::STEP.
//
// АРХИТЕКТУРА
//
// Идея — использовать «свободные» action_cost тиков между двумя step
// boundaries для подготовки горизонта на СЛЕДУЮЩИЙ step boundary.
//
// На step boundary k (system_timestep % action_cost == 0):
//   1. Главный поток забирает готовый горизонт от async-solve, который
//      запустился на step boundary k-1 на основе predicted-state агентов
//      «к моменту k». Записывает horizon в Simulator::staged_actions через
//      g_simulator_staged_ptr.
//   2. После head_conflict_guard главный поток снимает actual snapshot
//      env->system_states + sim_staged.front() (то, что Simulator реально
//      будет выполнять следующие action_cost тиков), считает predicted
//      state «к моменту k+1» (= после исполнения этого primitive), и
//      запускает новый async-solve.
//   3. Worker молотит (action_cost - epsilon) × action_time мс в фоне,
//      EPIBTX::solve()×2 на predicted snapshot.
//
// На non-boundary тиках executor просто отдаёт GO; Simulator консумит staged.
//
// ПОЧЕМУ ЭТО ПОЛЕЗНО
//
// Старый sync-вариант: solver зажат в `move_time_limit` (~80ms на 100ms
// action_time). На fulfill-A/B/C 5-10k агентов этого мало → solver_ok=false,
// staged stale, агенты W. Async вариант даёт solver'у `(action_cost - 1) ×
// action_time` мс (300-1000ms на разных картах) — на порядок больше бюджета.
//
// THREAD SAFETY
//
// Worker имеет свой snapshot Robots (by value). Доступ к singleton'ам
// (get_graph(), get_hm(), get_operations(), get_operations_map(), get_map(),
// get_config()) — read-only. HM backend в проекте — Precomputed (полная
// матрица заполняется в init_hm() preprocess phase), lazy build_row не
// используется → race-free read из worker'а. sync_hm_targets перед launch
// НЕ требуется (бывший mandate устарел при переходе на Precomputed).
//
// Main thread:
//   - poll() / wait_until() — non-blocking / bounded-blocking забор результата.
//   - launch() — отдать новый job; если worker ещё крутит старый, wait until
//     done (старый job ограничен deadline'ом, выйдет сам).
//
// COLD START
//
// На самом первом step boundary async ничего не выдал (worker ещё не получал
// job). next_command_step_planner делает один SYNC solve (через старый
// next_command_micro_planner pipeline) и параллельно запускает первый async.
// Со второго boundary работает чистый async-pipeline.
//
// LIMITATIONS / TRADE-OFFS
//
// - Predict robot state неточен: ActionModel может отвергнуть intended F
//   (head-on, swap, obstacle), агент может попасть в delay, head_conflict_guard
//   мог переписать F→W. Predicted location/orientation расходятся с actual.
//   На следующем step boundary новый async result будет стартовать с slightly
//   неправильной позиции. Acceptable trade-off (конкурент с longer solver
//   budget всё равно скоор-инируется лучше).
// - Если worker не успел к step boundary, мы ждём короткое время
//   (max ~exec_time_limit/5) и если так и не пришёл — оставляем stale staged
//   (агенты продолжают по старому горизонту, который Simulator уже частично
//   консумнул).
// - Один inflight job. Параллельный portfolio не делаем (для первой версии).
// =====================================================================

#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

#include <environment/action_model.hpp>
#include <environment/robot.hpp>
#include <utils/time.hpp>


namespace straple {

class AsyncStepPlanner {
public:
    AsyncStepPlanner();
    ~AsyncStepPlanner();

    AsyncStepPlanner(const AsyncStepPlanner &) = delete;
    AsyncStepPlanner &operator=(const AsyncStepPlanner &) = delete;

    // Новый job. Если worker ещё крутит предыдущий — блокирующее ожидание
    // его завершения (worker сам выйдет по своему deadline'у). После — submit
    // новый job и notify worker.
    void launch(Robots robots_snapshot, TimePoint deadline, int tick = 0,
                int min_plan_steps = 1);

    // Non-blocking: если есть DONE job, переносим горизонт в out (move) и
    // переводим состояние в IDLE; возвращаем true. Иначе false (без out
    // изменений).
    bool poll(std::vector<std::vector<ActionType>> &out);

    // Bounded-blocking: ждём до deadline пока state не станет DONE, затем
    // как poll(). Возвращает true если получили результат.
    bool wait_until(std::vector<std::vector<ActionType>> &out,
                    TimePoint deadline);

    // Текущий статус worker'а (для диагностики).
    bool is_running() const;
    long last_solve_ms() const;

private:
    enum class State {
        IDLE,    // нет job'а, нет result
        RUNNING, // worker крутит solve
        DONE,    // result готов, ждёт consume
    };

    void worker_loop();

    std::thread worker_;
    mutable std::mutex mu_;
    std::condition_variable cv_main_;   // notify main: result ready / state changed
    std::condition_variable cv_worker_; // notify worker: new job

    bool stop_ = false;
    State state_ = State::IDLE;

    // Pending job (input → worker).
    Robots pending_robots_;
    TimePoint pending_deadline_{};
    int pending_tick_ = 0;
    // Глубина sliding-window для MSEPIBTX-семейства (Request.min_plan_steps).
    // EPIBTX-семейство (включая флагман) её игнорирует — depth op-based.
    int pending_min_plan_steps_ = 1;

    // Result (worker → main).
    std::vector<std::vector<ActionType>> result_horizon_;
    long last_solve_ms_ = 0;
};

// Публикует текущие позиции/цели агентов в follow-the-flow сервис
// (get_epibtx_tflow) и — при tflow_dump — снимает кадр guide-путей. Зовётся раз
// на plan-boundary из ОБОИХ путей планирования: STEP-worker (AsyncStepPlanner) и
// синхронного SYNC_STEP/TICK/DEFAULT диспатча (executor_dispatch). Follow-сервис
// держит СВОЙ фоновый поток пересчёта → корректно и из main-потока. No-op при
// tflow_follow=false → флагман байт-в-байт.
void maybe_publish_epibtx_tflow_follow(const Robots &robots, int tick);

} // namespace straple
