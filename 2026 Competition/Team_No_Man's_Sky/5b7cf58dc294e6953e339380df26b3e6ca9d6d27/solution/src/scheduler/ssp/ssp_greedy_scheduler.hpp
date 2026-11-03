#pragma once

#include <scheduler/dp_scheduler.hpp>
#include <utils/time.hpp>

#include <cstdint>


namespace straple {

// SSP-based assignment scheduler. На малых-средних N (free_robots.size() < threshold)
// решает min-sum через successive shortest path на bipartite графе (роботы → задачи)
// с capacities=1; на больших N — fallback на greedy heap (база DpScheduler).
//
// Граф: source(0) → роботы [1..N] → задачи [N+1..N+M] → sink. Cost robot→task =
// dist(r,t) только для top-K ближайших задач. Dijkstra + потенциалы, augment по 1.
// Сложность итерации O((V+E) log V); на N≥10000 не успевает → greedy.
//
// Параметры: LORR_SSP_GREEDY_THRESHOLD (2000), LORR_SSP_GREEDY_K (20),
// LORR_SSP_GREEDY_SOURCE_WEIGHT (1).
class SspGreedyScheduler : public DpScheduler {
public:
    explicit SspGreedyScheduler(uint32_t threads) : DpScheduler(threads) {}

protected:
    [[nodiscard]] SchedulerType scheduler_type() const override {
        return SchedulerType::SSP_GREEDY;
    }

    [[nodiscard]] uint32_t get_dist(uint32_t r, uint32_t t) const override;
    void on_update_begin(uint32_t timestep) override;
    void solve(TimePoint end_time) override;

private:
    uint32_t source_weight = 1;
    uint32_t threshold     = 2000;
    uint32_t k_topk        = 20;

    void solve_ssp(TimePoint end_time);
};

} // namespace straple
