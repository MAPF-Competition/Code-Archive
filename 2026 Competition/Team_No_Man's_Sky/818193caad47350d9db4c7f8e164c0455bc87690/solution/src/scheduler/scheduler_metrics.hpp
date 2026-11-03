#pragma once

#include <cstdint>
#include <vector>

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
    double rebuild_dp_time_ms_sum = 0.0;  // фаза rebuild_dp (per-robot sorted dp)
    double solve_phase_ms_sum = 0.0; // фаза solve (раздача задач)
};

// Метрики сконфигурированного шедулера (get_config().scheduler.type). Для
// SchedulerType::DEFAULT и неизвестных типов (диспатчатся через DefaultScheduler,
// а не straple-иерархию) возвращает пустую структуру. Возврат ПО ЗНАЧЕНИЮ —
// копия снимается под scheduler_metrics_mutex (BACKGROUND-воркер может писать
// slot конкурентно с чтением при дампе).
[[nodiscard]] SchedulerDispatchMetrics active_scheduler_metrics();

// Диагностика reassign-thrash (задача 47). В отличие от SchedulerDispatchMetrics
// (per-get-call, копится ВНУТРИ Scheduler::get на потоке воркера), эти счётчики
// живут на MAIN-thread в schedule_impl: он видит истинный committed-schedule по
// тикам (env->curr_task_schedule) и живость/открытость задач (env->task_pool).
// «Thrash» = агенту сменили ещё НЕ начатую (idx_next_loc==0) и НЕ завершённую
// задачу до того, как он к ней доехал. Обновление — раз на реальный тик
// (гейт по env->system_timestep), поэтому один поток, без мьютекса.
// Читаются гарнессом (src/motion_metrics.cpp) → out.json["metrics"]["scheduler"]
// ["reassign"] → CSV scheduler.reassign.* (whitelist в scripts/benchmark.py).
// viewer.html подхватывает вложенный scheduler.reassign.series (см. collectMetricSeries).
struct ReassignThrashMetrics {
    uint64_t observed_ticks = 0;         // тиков, на которых трекер сравнивал расписания
    uint64_t committed_switch_total = 0; // всего смен committed-задачи агента
    uint64_t switch_before_open_total = 0;// смен НЕначатой живой задачи (истинный thrash)
    uint64_t switch_after_gone_total = 0; // смен, где прежняя задача исчезла (легитимный оборот)
    uint64_t agents_ever_thrashed = 0;   // уникальных агентов с ≥1 switch_before_open
    uint64_t max_switches_before_open = 0;// максимум таких смен по одному агенту до открытия/финиша
};

// Возврат ПО ЗНАЧЕНИЮ. Читается пост-ран (main-thread, после simulate) —
// writer (schedule_impl) уже не работает, но копию всё равно снимаем под тем же
// mutex, что и запись, чтобы не завязываться на порядок остановки потоков.
[[nodiscard]] ReassignThrashMetrics active_reassign_thrash_metrics();

// Per-tick series reassign-thrash (под -DLORR_STATS; submission OFF → пусто). Одна
// точка на scheduler-call (по продвижению env->system_timestep), значения — ДЕЛЬТЫ
// за прошедший интервал. Формат SoA (параллельные массивы) — зеркало
// metrics.throughput.series, чтобы viewer накладывал thrash на throughput по общей
// оси X (tick). Сериализуется в out.json["metrics"]["scheduler"]["reassign"]["series"].
struct ReassignThrashSeries {
    std::vector<long> tick;               // env->system_timestep точки (ось X)
    std::vector<long> switch_before_open; // thrash-смен в интервале (главная кривая)
    std::vector<long> committed_switch;   // всего смен задачи в интервале
    std::vector<long> switch_after_gone;  // легитимных смен (finish→reassign) в интервале
    std::vector<long> agents_with_task;   // агентов с задачей на конец интервала (нормировка)
};

[[nodiscard]] ReassignThrashSeries active_reassign_thrash_series();

} // namespace straple::bridge::detail
