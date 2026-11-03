#pragma once

#include <cstdint>

// Метрики работы планера, собираемые ВНУТРИ иерархии straple::bridge::detail::Planner
// (см. planner_dispatch.cpp). Накапливаются в Planner::get() на каждый вызов солвера;
// читаются гарнессом (src/motion_metrics.cpp) в out.json["metrics"]["planner"]["dispatch"]
// → CSV-колонки planner.dispatch.* (см. scripts/benchmark.py).
//
// Инкрементятся в Planner::get() ИМЕННО ТОГО инстанса, на котором вызваны.
// active_planner_metrics() читает метрику SINGLETON-инстанса (get_planner).
// Поэтому calls==0 ровно тогда, когда солвер в текущем (planner, mode) гоняется
// через ОТДЕЛЬНЫЙ owned-инстанс make_planner (EPIBTX-цепочка в SYNC_STEP/TICK:
// persistent_==true), а не через singleton — get() при этом вызывается, просто
// на другом объекте метрик. В DEFAULT и для не-EPIBTX-цепочки (MSEPIBTX*) во ВСЕХ
// режимах гоняется singleton → calls>0 (напр. MSEPIBTX·TICK, EPIBTX·STEP).

namespace straple::bridge::detail {

struct PlannerDispatchMetrics {
    uint64_t calls = 0;            // число вызовов Planner::get() (solver-runs)
    double solve_ms_sum = 0.0;     // суммарное wall-время solve, мс
    double solve_ms_max = 0.0;     // максимальное solve за один вызов, мс
    uint64_t horizon_cells_sum = 0;// суммарная длина horizon (Σ по агентам/глубине)
    uint64_t empty_runs = 0;       // вызовы, вернувшие пустой план
};

// Метрики сконфигурированного планера (get_config().planner.type). Для типов,
// которые НЕ диспатчатся через Planner-иерархию (CAUSAL/PIBT_TF/TFOG_*), возвращает
// пустую структуру.
[[nodiscard]] const PlannerDispatchMetrics &active_planner_metrics();

} // namespace straple::bridge::detail
