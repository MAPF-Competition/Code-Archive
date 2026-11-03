#pragma once

#include <cstdint>

// Метрики работы шедулера, собираемые ВНУТРИ иерархии straple::bridge::detail::Scheduler
// (см. scheduler_dispatch.cpp). Накапливаются в Scheduler::get() на каждый вызов шедулера;
// читаются гарнессом (src/motion_metrics.cpp) в out.json["metrics"]["scheduler"]["dispatch"]
// → CSV-колонки scheduler.dispatch.* (см. scripts/benchmark.py).
//
// В отличие от planner.dispatch.* (которые 0 в флагманском STEP-режиме, т.к. планер
// гоняется в executor'е, минуя Planner-иерархию), шедулер запускается на S-треке
// каждый scheduler-tick, поэтому scheduler.dispatch.* наполняются в обычном smoke.

namespace straple::bridge::detail {

struct SchedulerDispatchMetrics {
    uint64_t calls = 0;              // число вызовов Scheduler::get() (scheduler-runs)
    double solve_ms_sum = 0.0;       // суммарное wall-время get_impl, мс
    double solve_ms_max = 0.0;       // максимальное за один вызов, мс
    uint64_t assigned_agents_sum = 0;// суммарное число агентов с задачей (entry != -1)
    // Разбивка get_impl по фазам (sum, делить на calls для avg). Заполняется из
    // last_phase_ms() greedy-family; у DefaultScheduler — нули.
    double update_ms_sum = 0.0;      // фаза update (пересборка free sets / кэшей)
    double rebuild_dp_ms_sum = 0.0;  // фаза rebuild_dp (per-robot sorted dp)
    double solve_phase_ms_sum = 0.0; // фаза solve (раздача задач)
};

// Метрики сконфигурированного шедулера (get_config().scheduler.type). Для
// SchedulerType::DEFAULT и неизвестных типов (диспатчатся через DefaultScheduler,
// а не straple-иерархию) возвращает пустую структуру. Возврат ПО ЗНАЧЕНИЮ —
// копия снимается под scheduler_metrics_mutex (BACKGROUND-воркер может писать
// slot конкурентно с чтением при дампе).
[[nodiscard]] SchedulerDispatchMetrics active_scheduler_metrics();

} // namespace straple::bridge::detail
