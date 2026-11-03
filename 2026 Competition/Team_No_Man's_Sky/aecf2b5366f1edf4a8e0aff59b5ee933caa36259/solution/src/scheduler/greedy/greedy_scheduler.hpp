#pragma once

#include <scheduler/dp_scheduler.hpp>
#include <utils/time.hpp>

#include <cstdint>


namespace straple {

// Жадный task scheduler для LoRR/Straple. Раздаёт свободным роботам свободные
// задачи, минимизируя эвристику makespan. Наследует DpScheduler — всё общее
// (dp[r], update, rebuild_dp, greedy-heap, finalize) живёт в базе; здесь —
// только функция стоимости и порядок фаз solve.
//
// Эвристика расстояния до (robot r, task t):
//
//     dist(r, t) = source_weight * hm(r.node → t.targets[0]) + task_metric[t]
//
// `source_weight` — runtime-параметр get_config().scheduler.greedy.source_weight
// (env LORR_GREEDY_SOURCE_WEIGHT). Первый сегмент «робот → первый waypoint»
// учитывает реальную ориентацию робота (зашита в r.node); внутренние waypoint-
// переходы (task_metric) — с направлением 0.
class GreedyScheduler : public DpScheduler {
public:
    explicit GreedyScheduler(uint32_t threads) : DpScheduler(threads) {}

protected:
    [[nodiscard]] SchedulerType scheduler_type() const override {
        return SchedulerType::GREEDY;
    }

    [[nodiscard]] uint32_t get_dist(uint32_t r, uint32_t t) const override;

    // remove(free_robots) → greedy-heap → fallback. update/rebuild_dp — базовые.
    void solve(TimePoint end_time) override;
};

} // namespace straple
