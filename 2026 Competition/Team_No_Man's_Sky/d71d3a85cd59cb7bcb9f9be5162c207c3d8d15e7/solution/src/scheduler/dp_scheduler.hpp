#pragma once

#include <scheduler/scheduler.hpp>
#include <scheduler/dp_reuse.hpp>
#include <environment/robot.hpp>
#include <environment/task.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

class SharedEnvironment;

namespace straple {

// Общая диагностика greedy-семейства шедулеров (per-tick, пишется в
// update/rebuild_dp/solve). Раньше дублировалась как `struct Stats` в каждом
// шедулере; теперь живёт в базе DpScheduler::stats_. Конкретные шедулеры с
// доп-полями (mode_used, lookahead_*, ssp_iters, lns_*) держат свой ExtraStats.
struct DpStatsCommon {
    uint32_t timestep      = 0;
    uint32_t total_robots  = 0;  // robots.size()
    uint32_t total_tasks   = 0;  // task_pool.size() на момент update
    uint32_t free_robots   = 0;  // роботы без taken-задачи
    uint32_t free_tasks    = 0;  // задачи, доступные для назначения
    uint32_t fixed_taken   = 0;  // taken задачи (уже закреплены)
    uint32_t assigned      = 0;  // новые назначения в solve()
    uint32_t fallback_assigned = 0;// назначения через fallback ветку
    double   update_ms     = 0;
    double   rebuild_dp_time_ms = 0;
    double   solve_ms      = 0;

    // Диагностика rebuild_dp.
    uint32_t threads_cfg              = 0; // get_config().threads
    uint32_t rdp_threads_entered      = 0; // фактически вошедших в lambda
    uint32_t rdp_robots_processed     = 0; // успешно перестроено dp[r]
    uint32_t rdp_exit_deadline        = 0; // выходов через `now >= deadline`
    uint32_t rdp_exit_no_work         = 0; // выходов через `i >= n`
    int64_t  rdp_budget_remaining_us  = 0; // запас до end_time на ВХОДЕ в rebuild_dp
    int64_t  rdp_first_lambda_remaining_us = 0; // запас на старте первого thread'а

    // Диагностика solve.
    uint32_t solve_heap_pushed   = 0;  // сколько (r, t) запушили в heap старт
    uint32_t solve_heap_popped   = 0;  // сколько pop'нули в heap-цикле
    uint32_t solve_task_skipped  = 0;  // task уже занята → skip
    int64_t  solve_budget_remaining_us = 0; // запас на ВХОДЕ в solve
};

// Промежуточный базовый класс greedy-семейства шедулеров над bridge::detail::Scheduler.
// Владеет общим состоянием task-assignment'а — per-robot отсортированным списком
// кандидатов dp[r] и всем каркасом вокруг него: построением free_robots/free_tasks
// (update), параллельной пересборкой dp (rebuild_dp), greedy-heap раздачей и
// финализацией расписания. Конкретные шедулеры (Greedy/Hungarian/Topk/Ssp/Lns/Lns2/
// Multi) наследуют его и переопределяют ТОЛЬКО специфику: get_dist (стоимость),
// solve (сам алгоритм) и при необходимости update-хуки / get_schedule / before_solve.
//
// get_impl — template method (не виртуальный для подклассов): prepare → before_solve →
// update → rebuild_dp → solve → after_solve_log → finalize_schedule. Так весь
// pipeline шединга живёт в одном месте, а классы отличаются только хуками.
class DpScheduler : public bridge::detail::Scheduler {
public:
    // Sentinel значения «робот без задачи» / «задача без робота» (вместо -1; типы uint32_t).
    static constexpr uint32_t kNoTask  = std::numeric_limits<uint32_t>::max();
    static constexpr uint32_t kNoRobot = std::numeric_limits<uint32_t>::max();
    // Штраф get_dist для пары (robot, kNoTask): заметно больше любого реального dist'а.
    static constexpr uint32_t kUnreachablePenalty = 1'000'000;

    explicit DpScheduler(uint32_t threads) : Scheduler(threads) {}

protected:
    // ----- общее состояние (бывшие дублированные члены каждого шедулера) -----
    Robots robots;
    TaskPool task_pool;

    uint32_t timestep = 0;
    double cur_score = 0;
    DpStatsCommon stats_;

    // desires[r] = task_id, назначенный роботу r (или kNoTask).
    std::vector<uint32_t> desires;
    // task_to_robot[task_id] = robot_id (или kNoRobot). Инвертный индекс к desires.
    std::vector<uint32_t> task_to_robot;

    std::vector<uint32_t> free_robots;
    std::vector<uint32_t> free_tasks;

    // dp[r] = отсортированный по dist массив пар (dist, task_id) для всех free_tasks.
    std::vector<std::vector<std::pair<uint32_t, uint32_t>>> dp;
    std::vector<uint32_t> timestep_updated;

    // Кэши get_dist: task_target[t]=t.targets[0]; task_metric[t]=сумма hm по внутренним
    // waypoint-переходам. Считаются один раз в update().
    std::vector<uint32_t> task_target;
    std::vector<uint32_t> task_metric;

    // ----- template-method pipeline -----
    Result get_impl(const Request &request) override;

    // Тайминги фаз для метрик диспатча (Scheduler::get читает last_phase_ms()).
    [[nodiscard]] bridge::detail::SchedulerPhaseMs last_phase_ms() const override {
        return {stats_.update_ms, stats_.rebuild_dp_time_ms, stats_.solve_ms};
    }

    // Общая диагностика greedy-семейства (free_*/fixed_taken/solve_budget) →
    // metrics.scheduler.<тип>.* (под LORR_STATS). Наследники (TOPK/LNS/LNS2)
    // переопределяют: base_diag_stats() + свои поля. См. SchedulerDiagStats.
    [[nodiscard]] bridge::detail::SchedulerDiagStats last_diag_stats() const override {
        return base_diag_stats();
    }

    [[nodiscard]] bridge::detail::SchedulerDiagStats base_diag_stats() const {
        bridge::detail::SchedulerDiagStats diag;
        diag.free_tasks = static_cast<long>(stats_.free_tasks);
        diag.free_robots = static_cast<long>(stats_.free_robots);
        diag.fixed_taken = static_cast<long>(stats_.fixed_taken);
        diag.solve_budget_remaining_us = static_cast<long long>(stats_.solve_budget_remaining_us);
        diag.rdp_exit_deadline = static_cast<long>(stats_.rdp_exit_deadline);
        diag.rdp_robots_processed = static_cast<long>(stats_.rdp_robots_processed);
        return diag;
    }

    // ----- общие конкретные фазы -----
    // Пересобирает free_robots/free_tasks + кэши + начальный cur_score. Виртуальная:
    // Multi переопределяет целиком (queue-форма); прочие пользуются базовой через хуки.
    virtual void update(uint32_t timestep);

    // Параллельная (launch_threads) пересборка dp[r] для всех free_robots, oldest-first,
    // под суб-бюджетом rebuild_deadline_for(). Зовёт rebuild_dp_row(r) на строку.
    void rebuild_dp(TimePoint end_time);

    // Каноническая строка dp[r] = sort({get_dist(r,t),t} по free_tasks). Источник —
    // robots[r].node (через get_dist). Multi переопределяет rebuild_dp_row на tail_node.
    void rebuild_dp_row_default(uint32_t r);

    // Общий хвост get_impl: get_schedule() → ASSERT размера → kNoTask→-1 в proposed_schedule.
    Result finalize_schedule(SharedEnvironment *env);

    // Greedy-heap раздача: push dp[r][0] всех free_robots, pop-min, assign если задача
    // свободна, иначе advance индекс. Общий скелет (greedy/hungarian-fallback/ssp-fallback).
    // assign(r,t) и task_still_free — через хуки add()/задачную проверку.
    void solve_greedy_heap(TimePoint end_time);
    // fallback: роботам с kNoTask раздать оставшиеся free_tasks подряд.
    void fallback_fill();

    // desires↔task_to_robot bookkeeping (raw-dist cur_score). LNS держит свои objective-aware.
    void remove(uint32_t r);
    void add(uint32_t r, uint32_t t);
    void validate();

    // ----- виртуальные хуки специфики подкласса -----
    // Стоимость пары (robot r, task t); t==kNoTask → штраф. Topk: congestion+lookahead.
    [[nodiscard]] virtual uint32_t get_dist(uint32_t r, uint32_t t) const = 0;
    // Сам алгоритм назначения (заполняет desires / task_to_robot).
    virtual void solve(TimePoint end_time) = 0;

    // Хуки update(): begin (кэш cfg / снимок prev_task), кэши задач, начальная цена робота,
    // end (lookahead-пул). Дефолты воспроизводят канонический greedy update.
    virtual void on_update_begin(uint32_t timestep) {}
    virtual void build_task_caches();
    [[nodiscard]] virtual uint32_t initial_robot_cost(uint32_t r) const { return get_dist(r, kNoTask); }
    virtual void on_update_end() {}

    // Строка dp[r] (по умолчанию canonical). Multi: источник tail_node[r].
    virtual void rebuild_dp_row(uint32_t r) { rebuild_dp_row_default(r); }
    // Дедлайн rebuild-цикла = persist_dp_rebuild_budget_ms (default 300ms). Multi: end_time при qd>1.
    [[nodiscard]] virtual TimePoint rebuild_deadline_for(TimePoint end_time) const;

    // Итоговое расписание (по умолчанию desires). Multi/Lns2-MULTI: голова очереди.
    [[nodiscard]] virtual std::vector<uint32_t> get_schedule() const { return desires; }
    // Сайд-эффект до update (Topk: recompute_congestion; Lns/Lns2: кэш owner/refresh).
    virtual void before_solve(const Request &request, TimePoint end_time) {}
    // Лог после solve (Topk LORR_SCHED_LOG); держит лог вне общего get_impl. request —
    // для tick/budget в строке лога.
    virtual void after_solve_log(const Request &request) const {}
};

} // namespace straple
