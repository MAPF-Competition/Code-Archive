#pragma once

#include <scheduler/dp_scheduler.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// Hungarian + Greedy hybrid scheduler. На малых N (free_robots.size() < threshold)
// решает task assignment через Hungarian (Kuhn-Munkres / JV, O(N³)) — глобальный
// минимум суммы dist; на больших N — fallback на greedy heap (база DpScheduler).
// Один класс, два режима по runtime-проверке N, без диспатча по map_type.
//
// Cost-матрица — те же dist(r,t) = source_weight·hm(r→t.targets[0]) + task_metric[t],
// что в базовом DpScheduler. Параметры: LORR_HUNGARIAN_GREEDY_SOURCE_WEIGHT (1),
// LORR_HUNGARIAN_GREEDY_THRESHOLD (300). stability_bonus поощряет удержание
// предыдущего назначения (anti-churn при reassign).
class HungarianGreedyScheduler : public DpScheduler {
public:
    explicit HungarianGreedyScheduler(uint32_t threads) : DpScheduler(threads) {}

protected:
    [[nodiscard]] SchedulerType scheduler_type() const override {
        return SchedulerType::HUNGARIAN_GREEDY;
    }

    [[nodiscard]] uint32_t get_dist(uint32_t r, uint32_t t) const override;
    void on_update_begin(uint32_t timestep) override;
    void solve(TimePoint end_time) override;

private:
    uint32_t source_weight   = 1;
    uint32_t threshold       = 300;
    uint32_t stability_bonus = 0;

    // prev_task[r] = robots[r].task_id на входе update() (desire прошлого тика).
    // Используется в solve_hungarian для cost-bonus на пары (r, prev_task[r]).
    std::vector<uint32_t> prev_task;

    // Rectangular Hungarian min-sum (JV, O(n²·m)), n ≤ m. assign[r] = индекс задачи
    // (0..m-1) или kNoTask.
    static std::vector<uint32_t> hungarian_min_sum(
            const std::vector<int64_t> &cost,
            uint32_t n,
            uint32_t m);

    void solve_hungarian(TimePoint end_time);
};

} // namespace straple
