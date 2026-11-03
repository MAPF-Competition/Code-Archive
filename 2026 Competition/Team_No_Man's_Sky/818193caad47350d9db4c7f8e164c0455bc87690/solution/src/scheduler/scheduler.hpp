#pragma once

#include <environment/info.hpp>

#include <atomic>
#include <memory>
#include <vector>

class SharedEnvironment;

namespace straple {
class MovementHeatmap;
}

namespace straple::bridge::detail {

// Разбивка времени get_impl по фазам (мс), возвращается last_phase_ms() после
// каждого вызова. Greedy-family заполняют из своего Stats; накапливается в
// SchedulerDispatchMetrics → metrics.scheduler.dispatch.* (см. scheduler_metrics.hpp).
struct SchedulerPhaseMs {
    double update_ms     = 0.0;
    double rebuild_dp_time_ms = 0.0;
    double solve_ms      = 0.0;
};

// Диагностика последнего get_impl шедулера для metrics.scheduler.<тип>.* (под
// LORR_STATS). Суперсет полей; каждый шедулер заполняет СВОИ: DpScheduler-база
// (все greedy-семейство) — free_*/fixed_taken/solve_budget; TOPK — +mode/refine/
// topk_unique; LNS/LNS2 — +lns_iters/accepted. База Scheduler — нули (-1 mode).
// motion_metrics гейтит каждое поле по наличию данных (как у planner.<тип>).
struct SchedulerDiagStats {
    int  mode_used = -1;                  // 0 = greedy-heap, 1 = top-K Hungarian, -1 = н/д (только TOPK)
    long refine_churn = 0;                // refine_swaps + refine_repls (steal/реассайн; TOPK)
    long topk_unique_tasks = 0;           // M' рассмотренных кандидат-задач (union; TOPK)
    long long solve_budget_remaining_us = 0; // запас бюджета solve (мкс; <0 = таймаут; DpScheduler)
    long free_tasks = 0;                  // назначаемых задач свободно (растёт = затор; DpScheduler)
    long free_robots = 0;                 // роботов без taken-задачи (DpScheduler)
    long fixed_taken = 0;                 // уже занятых задач (DpScheduler)
    long lns_iters = 0;                   // LNS-итераций за get (LNS/LNS2)
    long lns_accepted = 0;                // принятых LNS-ходов (swaps+repls+inserts; LNS/LNS2)
    long rdp_exit_deadline = 0;           // rebuild_dp-воркеров вышло по `now>=deadline` (DpScheduler; >0 = dp[r] stale, назначения на устаревших дистанциях)
    long rdp_robots_processed = 0;        // роботов с пересобранным dp[r] (denominator для coverage = processed/free_robots; DpScheduler)
    long hungarian_assigned_real = 0;     // Hungarian-назначений на РЕАЛЬНУЮ top-K задачу (TOPK)
    long hungarian_assigned_dummy = 0;    // на dummy (matcher не спарил → greedy step-4; рост доли = тихий сполз в greedy при mode_used==1; TOPK)
    double topk_build_ms = 0.0;           // время построения cost-матрицы top-K, мс (TOPK)
    double hungarian_ms = 0.0;            // время JV-решателя Hungarian, мс (TOPK)
};

// Базовый dispatch-класс шедулера. get() — нон-виртуальная обёртка над виртуальным
// get_impl(): конкретный шедулер строит robots/task_pool из env прямо в this каждый
// вызов, гоняет свой алгоритм и возвращает Result по значению. Инстанс строится ОДИН
// раз и переиспользуется между тиками (build-once: worker_loop / held_scheduler в
// scheduler_dispatch.cpp — зеркало planner make_planner; set_persistent() это помечает).
// get_impl каждый тик заново строит robots/task_pool (prepare_robots_and_task_pool) +
// update; dp[r] персистентен, rebuild_dp обновляет строки oldest-first под бюджет
// persist_dp_rebuild_budget_ms (default 300ms). Метрики копятся в статическом аккумуляторе
// (scheduler_metrics.hpp), а не на инстансе: в BACKGROUND-warmup один slot пишут ДВА
// инстанса (фоновый worker + синхронный seed).
class Scheduler {
public:
    struct Request {
        SharedEnvironment *env;
        int time_limit_ms;
        // Владелец scheduler-DHM (congestion-cost). Ровно один поток на процесс
        // имеет право трогать get_scheduler_dynamic_hm() (recompute+get): в
        // BACKGROUND — фоновый worker, в DEFAULT(sync) — planner-поток. BACKGROUND-
        // seed (sync пока worker не выдал результат) НЕ владелец → congestion off в
        // нём (иначе гонка с worker'ом на rows_). По умолчанию false → фича выкл.
        bool congestion_owner = false;
        // full_budget LNS: становится true, когда main-поток засабмитил свежий
        // снапшот, пока worker рефайнит. Worker прерывает destroy/repair и берёт
        // свежие данные → не жжёт бюджет на устаревшем снапшоте, сохраняет частоту
        // планирования (иначе free-агенты простаивают). nullptr = не использовать.
        const std::atomic<bool> *refresh_signal = nullptr;

        // Замороженный снапшот MovementHeatmap для scheduler-DHM (congestion). В
        // BACKGROUND main-поток (где идёт publish()) копирует heatmap при submit и
        // отдаёт воркеру эту приватную копию → recompute читает её, а не живой
        // get_movement_heatmap() (который main мутит publish'ем) → нет data race.
        // nullptr → читать живой heatmap (DEFAULT/sync: reader == planner-поток).
        const MovementHeatmap *heatmap_snapshot = nullptr;
    };

    struct Result {
        std::vector<int> proposed_schedule;
    };

    // threads — сколько потоков scheduler может использовать для параллельного прохода
    // (0 = сам поток, N = launch_threads(N)). Аналогично EPIBTX.
    explicit Scheduler(uint32_t threads) : threads_(threads) {}

    virtual ~Scheduler() = default;

    Result get(const Request &request);

    // Включает persistent-режим (вызывается на owned build-once инстансе в диспатче).
    // Зеркало Planner::set_persistent: инстанс строится один раз и переиспользуется
    // между тиками. По умолчанию false → поведение байт-идентично fresh-per-call,
    // т.к. get_impl каждый тик заново строит robots/task_pool и кэши.
    void set_persistent() { persistent_ = true; }

protected:
    uint32_t threads_ = 0;
    bool persistent_ = false;

    virtual Result get_impl(const Request &request) = 0;
    virtual SchedulerType scheduler_type() const = 0;

    // Разбивка времени последнего get_impl по фазам (update/rebuild_dp/solve).
    // База — нули (DefaultScheduler); greedy-family отдают из своего stats.
    [[nodiscard]] virtual SchedulerPhaseMs last_phase_ms() const { return {}; }

    // Диагностика последнего get_impl (mode/churn/budget). База — нули;
    // TOPK_HUNGARIAN_GREEDY переопределяет. См. SchedulerDiagStats.
    [[nodiscard]] virtual SchedulerDiagStats last_diag_stats() const { return {}; }
};

// Фабрика инстанса шедулера по типу (вызывается build-once из worker_loop /
// held_scheduler — см. комментарий выше). SchedulerType::DEFAULT и неизвестный тип →
// DefaultScheduler (базовое расписание из env->curr_task_schedule).
[[nodiscard]] std::unique_ptr<Scheduler> make_scheduler(SchedulerType type, uint32_t threads);

} // namespace straple::bridge::detail
