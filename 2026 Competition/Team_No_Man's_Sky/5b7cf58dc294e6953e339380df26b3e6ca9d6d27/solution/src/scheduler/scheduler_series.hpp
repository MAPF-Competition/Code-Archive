#pragma once

// Per-scheduler-run серия метрик шедулера для диагностики «как работал шедулер» —
// одна точка на КАЖДЫЙ Scheduler::get() (НЕ строго на sim-тик: в BACKGROUND-режиме
// async-worker зовёт get() с частотой, отвязанной от тиков, поэтому stat.tick —
// sim-тик на момент run и может повторяться/идти не строго монотонно; в sync DEFAULT
// ≈ один run на тик). Поля: tick, wall solve_ms, агентов с задачей, всего агентов.
// Аналог EPIBTX-серии планера (executor/epibtx_series.hpp): агрегат уже есть в
// metrics.scheduler.dispatch.*, а это — временной ряд для кривых.
//
// Собирается под -DLORR_STATS (по дефолту ВКЛ; submission/compile.sh — OFF → весь
// sink компилируется в no-op, нулевой overhead). Scheduler::get()
// (scheduler_dispatch.cpp) на каждом scheduler-run пушит запись рядом с RMW в
// scheduler_metrics_slot; driver-hook (src/motion_metrics.cpp) в конце сериализует
// массивы в out.json["metrics"]["scheduler"]["series"], откуда кривые рисует
// scripts/metrics_viewer.html.
//
// Header-only: inline-функции с function-local static дают единый экземпляр sink'а
// во всех TU (C++17), без отдельного .cpp и правок CMake.

#include <cstdint>
#include <cstdlib>
#include <mutex>
#include <vector>

namespace straple {

struct schedulerCallStat {
    long tick = 0;             // sim-тик этого scheduler-run (ось X)
    long solve_ms = 0;         // wall времени get_impl этого run, мс
    long assigned_agents = 0;  // агентов с задачей (proposed_schedule entry != -1)
    long n_agents = 0;         // всего агентов (num_of_agents)
    int  scheduler_type = 0;   // static_cast<int>(SchedulerType) — namespace scheduler.<type>.*

    // Диагностика последнего get_impl (под -DLORR_STATS; из SchedulerDiagStats).
    // Каждый шедулер заполняет СВОИ поля. -1 в mode_used = режим не отдал (только TOPK).
    int  mode_used = -1;                   // 0 greedy-heap / 1 top-K Hungarian (TOPK)
    long refine_churn = 0;                 // refine_swaps+refine_repls (steal/реассайн; TOPK)
    long topk_unique_tasks = 0;            // M' кандидат-задач (TOPK)
    long long solve_budget_remaining_us = 0; // запас бюджета solve (мкс; <0 = таймаут; DpScheduler)
    long free_tasks = 0;                   // свободных назначаемых задач (растёт = затор; DpScheduler)
    long free_robots = 0;                  // роботов без задачи (DpScheduler)
    long fixed_taken = 0;                  // уже занятых задач (DpScheduler)
    long lns_iters = 0;                    // LNS-итераций за get (LNS/LNS2)
    long lns_accepted = 0;                 // принятых LNS-ходов (LNS/LNS2)
    long rdp_exit_deadline = 0;            // rebuild_dp-воркеров вышло по deadline (DpScheduler; >0 = stale dp)
    long rdp_robots_processed = 0;         // роботов с пересобранным dp[r] (DpScheduler)
    long hungarian_assigned_real = 0;      // Hungarian на реальную задачу (TOPK)
    long hungarian_assigned_dummy = 0;     // на dummy: тихий сполз в greedy (TOPK)
    double topk_build_ms = 0.0;            // время построения top-K cost-матрицы, мс (TOPK)
    double hungarian_ms = 0.0;             // время JV-решателя Hungarian, мс (TOPK)
};

inline std::mutex &scheduler_series_mutex() {
    static std::mutex m;
    return m;
}

inline std::vector<schedulerCallStat> &scheduler_series_data() {
    static std::vector<schedulerCallStat> v;
    return v;
}

// Агрегат за весь прогон (под -DLORR_STATS): пара сложений на run. Идёт в
// out.json["metrics"]["scheduler"]["series_agg"] → CSV scheduler.series_agg.*
// (per-tick-серия, агрегированная; дополняет scheduler.dispatch.* фазовой разбивки).
struct schedulerAggregate {
    long long calls = 0;
    int scheduler_type = 0;                   // тип активного шедулера (один на прогон)
    double solve_ms_sum = 0.0;
    long solve_ms_max = 0;
    long long assigned_agents_sum = 0;
    long long assigned_agents_max = 0;
    long n_agents_max = 0;

    // Σ диагностики (motion_metrics выводит share/avg/min, гейтит по наличию данных).
    long long hungarian_runs = 0;             // run'ов в режиме Hungarian (mode_used==1; TOPK)
    long long mode_known_runs = 0;            // run'ов с известным режимом (mode_used>=0; TOPK)
    long long refine_churn_sum = 0;
    long long topk_unique_tasks_sum = 0;
    double solve_budget_remaining_us_sum = 0.0;
    long long solve_budget_remaining_us_min = 0; // худший запас бюджета за прогон
    long long budget_runs = 0;                   // run'ов с реальной DP-работой (для avg/min)
    bool budget_seen = false;
    long long free_tasks_sum = 0;
    long long free_tasks_max = 0;
    long long free_robots_sum = 0;
    long long free_robots_max = 0;
    long long fixed_taken_sum = 0;
    long long lns_iters_sum = 0;              // Σ LNS-итераций (LNS/LNS2)
    long long lns_accepted_sum = 0;           // Σ принятых LNS-ходов
    long long rdp_exit_deadline_sum = 0;      // Σ rebuild_dp-выходов по deadline (DpScheduler)
    long long rdp_robots_processed_sum = 0;   // Σ пересобранных dp[r] (DpScheduler)
    long long hungarian_assigned_real_sum = 0;   // Σ Hungarian-назначений на реальную задачу (TOPK)
    long long hungarian_assigned_dummy_sum = 0;  // Σ на dummy (TOPK)
    double topk_build_ms_sum = 0.0;           // Σ времени top-K cost-матрицы (TOPK)
    double hungarian_ms_sum = 0.0;            // Σ времени JV-решателя (TOPK)
};

inline schedulerAggregate &scheduler_aggregate() {
    static schedulerAggregate a;
    return a;
}

// Регистрирует один scheduler-run (под -DLORR_STATS): обновляет агрегат + пишет
// per-tick точку в серию (кривые). Без LORR_STATS — no-op (submission).
inline void scheduler_observe(const schedulerCallStat &s) {
#ifdef LORR_STATS
    std::lock_guard<std::mutex> lk(scheduler_series_mutex());
    schedulerAggregate &a = scheduler_aggregate();
    a.calls++;
    a.solve_ms_sum += static_cast<double>(s.solve_ms);
    if (s.solve_ms > a.solve_ms_max) {
        a.solve_ms_max = s.solve_ms;
    }
    a.assigned_agents_sum += s.assigned_agents;
    if (s.assigned_agents > a.assigned_agents_max) {
        a.assigned_agents_max = s.assigned_agents;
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
    if (s.free_robots > 0 || s.free_tasks > 0) {
        a.solve_budget_remaining_us_sum += static_cast<double>(s.solve_budget_remaining_us);
        a.budget_runs++;
        if (!a.budget_seen || s.solve_budget_remaining_us < a.solve_budget_remaining_us_min) {
            a.solve_budget_remaining_us_min = s.solve_budget_remaining_us;
            a.budget_seen = true;
        }
    }
    a.free_tasks_sum += s.free_tasks;
    if (s.free_tasks > a.free_tasks_max) {
        a.free_tasks_max = s.free_tasks;
    }
    a.free_robots_sum += s.free_robots;
    if (s.free_robots > a.free_robots_max) {
        a.free_robots_max = s.free_robots;
    }
    a.fixed_taken_sum += s.fixed_taken;
    a.lns_iters_sum += s.lns_iters;
    a.lns_accepted_sum += s.lns_accepted;
    a.rdp_exit_deadline_sum += s.rdp_exit_deadline;
    a.rdp_robots_processed_sum += s.rdp_robots_processed;
    a.hungarian_assigned_real_sum += s.hungarian_assigned_real;
    a.hungarian_assigned_dummy_sum += s.hungarian_assigned_dummy;
    a.topk_build_ms_sum += s.topk_build_ms;
    a.hungarian_ms_sum += s.hungarian_ms;
    scheduler_series_data().push_back(s);
#else
    (void) s;
#endif
}

} // namespace straple
