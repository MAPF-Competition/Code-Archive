#pragma once

// Per-scheduler-run статистика шедулера для диагностики «как работал шедулер» —
// одна точка на КАЖДЫЙ Scheduler::get() (НЕ строго на sim-тик: в BACKGROUND-режиме
// async-worker зовёт get() с частотой, отвязанной от тиков, поэтому stat.tick —
// sim-тик на момент run и может повторяться/идти не строго монотонно; в sync DEFAULT
// ≈ один run на тик).
//
// Структуры названы по подсистеме + Info (как EpibtxInfo у планера):
//   SchedulerInfo          — статистика одного scheduler-run.
//   SchedulerAggregateInfo — агрегат за весь прогон.
// Все тайминги — в МИЛЛИСЕКУНДАХ (double) с суффиксом *_time_ms.
//
// Собирается под -DLORR_STATS (по дефолту ВКЛ; submission/compile.sh — OFF → весь
// sink компилируется в no-op). Scheduler::get() (scheduler_dispatch.cpp) на каждом
// scheduler-run пушит запись; driver-hook (src/motion_metrics.cpp) сериализует
// массивы в out.json["metrics"]["scheduler"]["series"], откуда кривые рисует
// scripts/viewer.html.
//
// Header-only: inline-функции с function-local static дают единый экземпляр sink'а
// во всех TU (C++17), без отдельного .cpp и правок CMake.

#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <vector>

namespace straple {

struct SchedulerInfo {
    long tick = 0;                 // sim-тик этого scheduler-run (ось X)
    double solve_time_ms = 0.0;    // wall времени get_impl этого run
    double preprocess_time_ms = 0.0; // фаза update(): чистка desires/dp + построение состояния ДО assignment-алгоритма
    double rebuild_dp_time_ms = 0.0; // фаза rebuild_dp (per-robot sorted dp; DpScheduler-семейство, 0 у прочих)
    long agents_without_task = 0;  // агентов БЕЗ задачи в итоговом расписании (idle; n_agents − assigned)
    long n_agents = 0;             // всего агентов (num_of_agents)
    int  scheduler_type = 0;       // static_cast<int>(SchedulerType) — namespace scheduler.<type>.*

    // Диагностика последнего get_impl (под -DLORR_STATS; из SchedulerDiagStats).
    // Каждый шедулер заполняет СВОИ поля. -1 в mode_used = режим не отдал (только TOPK);
    // вырожденный DEFAULT-seed (mode_used=-1, free_*=0) в серию НЕ пишется — см.
    // scheduler_dispatch.cpp (gate scheduler_type()!=DEFAULT).
    int  mode_used = -1;                    // 0 greedy-heap / 1 top-K Hungarian (TOPK)
    long refine_churn = 0;                  // refine_swaps+refine_repls (steal/реассайн; TOPK)
    long topk_unique_tasks = 0;             // M' кандидат-задач (TOPK)
    double budget_remaining_time_ms = 0.0;  // запас бюджета solve (<0 = таймаут; DpScheduler)
    long free_tasks = 0;                    // свободных задач: не назначены ИЛИ переназначаемы (не is_taken; DpScheduler)
    long free_agents = 0;                   // агентов без taken-задачи: idle ИЛИ с переназначаемой (free_robots в dp-слое)
    long fixed_taken = 0;                   // уже закреплённых (taken) задач (DpScheduler)
    long lns_iters = 0;                     // LNS-итераций за get (LNS/LNS2)
    long lns_accepted = 0;                  // принятых LNS-ходов (LNS/LNS2)
    long rdp_exit_deadline = 0;             // rebuild_dp-воркеров вышло по deadline (DpScheduler; >0 = stale dp)
    long rdp_robots_processed = 0;          // роботов с пересобранным dp[r] (DpScheduler)
    long hungarian_assigned_real = 0;       // Hungarian на реальную задачу (TOPK)
    long hungarian_assigned_dummy = 0;      // на dummy: тихий сполз в greedy (TOPK)
    double topk_build_time_ms = 0.0;        // время построения top-K cost-матрицы (TOPK)
    double hungarian_solve_time_ms = 0.0;   // время JV-решателя Hungarian (TOPK)
};

inline std::mutex &scheduler_series_mutex() {
    static std::mutex m;
    return m;
}

inline std::vector<SchedulerInfo> &scheduler_series_data() {
    static std::vector<SchedulerInfo> v;
    return v;
}

// Агрегат за весь прогон (под -DLORR_STATS): пара сложений на run. Идёт в
// out.json["metrics"]["scheduler"][<type>] → CSV scheduler.<type>.* (per-run-серия,
// агрегированная; дополняет scheduler.dispatch.* фазовой разбивки).
struct SchedulerAggregateInfo {
    long long calls = 0;
    int scheduler_type = 0;                   // тип активного шедулера (один на прогон)
    double solve_time_ms_sum = 0.0;
    double solve_time_ms_max = 0.0;
    long long agents_without_task_sum = 0;
    long long agents_without_task_max = 0;
    long n_agents_max = 0;

    // Σ диагностики (motion_metrics выводит share/avg/min, гейтит по наличию данных).
    long long hungarian_runs = 0;             // run'ов в режиме Hungarian (mode_used==1; TOPK)
    long long mode_known_runs = 0;            // run'ов с известным режимом (mode_used>=0; TOPK)
    long long refine_churn_sum = 0;
    long long topk_unique_tasks_sum = 0;
    double budget_remaining_time_ms_sum = 0.0;
    double budget_remaining_time_ms_min = 0.0; // худший запас бюджета за прогон
    long long budget_runs = 0;                 // run'ов с реальной DP-работой (для avg/min)
    bool budget_seen = false;
    long long free_tasks_sum = 0;
    long long free_tasks_max = 0;
    long long free_agents_sum = 0;
    long long free_agents_max = 0;
    long long fixed_taken_sum = 0;
    long long lns_iters_sum = 0;              // Σ LNS-итераций (LNS/LNS2)
    long long lns_accepted_sum = 0;           // Σ принятых LNS-ходов
    long long rdp_exit_deadline_sum = 0;      // Σ rebuild_dp-выходов по deadline (DpScheduler)
    long long rdp_robots_processed_sum = 0;   // Σ пересобранных dp[r] (DpScheduler)
    long long hungarian_assigned_real_sum = 0;   // Σ Hungarian-назначений на реальную задачу (TOPK)
    long long hungarian_assigned_dummy_sum = 0;  // Σ на dummy (TOPK)
    double topk_build_time_ms_sum = 0.0;      // Σ времени top-K cost-матрицы (TOPK)
    double hungarian_solve_time_ms_sum = 0.0; // Σ времени JV-решателя (TOPK)
};

inline SchedulerAggregateInfo &scheduler_aggregate() {
    static SchedulerAggregateInfo a;
    return a;
}

// Регистрирует один scheduler-run (под -DLORR_STATS): обновляет агрегат + пишет
// per-tick точку в серию (кривые). Без LORR_STATS — no-op (submission).
inline void scheduler_observe(const SchedulerInfo &s) {
#ifdef LORR_STATS
    std::lock_guard<std::mutex> lk(scheduler_series_mutex());
    SchedulerAggregateInfo &a = scheduler_aggregate();
    a.calls++;
    a.solve_time_ms_sum += s.solve_time_ms;
    if (s.solve_time_ms > a.solve_time_ms_max) {
        a.solve_time_ms_max = s.solve_time_ms;
    }
    a.agents_without_task_sum += s.agents_without_task;
    if (s.agents_without_task > a.agents_without_task_max) {
        a.agents_without_task_max = s.agents_without_task;
    }
    if (s.n_agents > a.n_agents_max) {
        a.n_agents_max = s.n_agents;
    }
    a.scheduler_type = s.scheduler_type;  // один шедулер на прогон → берём последний
    // mode (только TOPK выставляет mode_used>=0).
    if (s.mode_used >= 0) {
        a.mode_known_runs++;
        if (s.mode_used == 1) {
            a.hungarian_runs++;
        }
    }
    a.refine_churn_sum += s.refine_churn;
    a.topk_unique_tasks_sum += s.topk_unique_tasks;
    // dp-common (DpScheduler-семейство): free_*/fixed_taken/budget. Бюджет копим
    // ТОЛЬКО для run'ов с реальной DP-работой (free_robots>0 || free_tasks>0): иначе
    // tick0 DEFAULT-scheduler (всё нули, budget=0) портит min/avg ложным «таймаутом»
    // при реальном min≫0. motion_metrics эмитит блок только если free_* > 0.
    if (s.free_agents > 0 || s.free_tasks > 0) {
        a.budget_remaining_time_ms_sum += s.budget_remaining_time_ms;
        a.budget_runs++;
        if (!a.budget_seen || s.budget_remaining_time_ms < a.budget_remaining_time_ms_min) {
            a.budget_remaining_time_ms_min = s.budget_remaining_time_ms;
            a.budget_seen = true;
        }
    }
    a.free_tasks_sum += s.free_tasks;
    if (s.free_tasks > a.free_tasks_max) {
        a.free_tasks_max = s.free_tasks;
    }
    a.free_agents_sum += s.free_agents;
    if (s.free_agents > a.free_agents_max) {
        a.free_agents_max = s.free_agents;
    }
    a.fixed_taken_sum += s.fixed_taken;
    a.lns_iters_sum += s.lns_iters;
    a.lns_accepted_sum += s.lns_accepted;
    a.rdp_exit_deadline_sum += s.rdp_exit_deadline;
    a.rdp_robots_processed_sum += s.rdp_robots_processed;
    a.hungarian_assigned_real_sum += s.hungarian_assigned_real;
    a.hungarian_assigned_dummy_sum += s.hungarian_assigned_dummy;
    a.topk_build_time_ms_sum += s.topk_build_time_ms;
    a.hungarian_solve_time_ms_sum += s.hungarian_solve_time_ms;
    scheduler_series_data().push_back(s);
#else
    (void) s;
#endif
}

} // namespace straple
