#pragma once

#include <scheduler/dp_scheduler.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// Multi-task greedy scheduler. Расширение greedy: каждому свободному роботу строит
// очередь до queue_depth задач, минимизируя суммарный путь по очереди. Наружу
// (get_schedule) отдаётся ТОЛЬКО head очереди — tail используется как lookahead.
//
// Round-by-round жадность поверх heap'а: round 0 — первая задача (от robots[r].node),
// round k — (k+1)-я задача от tail_node[r] (позиция после последней в очереди).
//
// Наследует DpScheduler: общее dp[r]/rebuild_dp/finalize в базе. Здесь dp[r] меряется
// от tail_node[r] — поэтому базовый get_dist(r,t) переопределён на get_dist_from_node
// (tail_node[r], t), и базовый rebuild_dp_row строит ровно нужную multi строку.
//
// `source_weight` — get_config().scheduler.multi_greedy.source_weight.
class MultiTaskGreedyScheduler : public DpScheduler {
public:
    explicit MultiTaskGreedyScheduler(uint32_t threads) : DpScheduler(threads) {}

protected:
    [[nodiscard]] SchedulerType scheduler_type() const override {
        return SchedulerType::MULTI_GREEDY;
    }

    // dp[r] строится от tail_node[r] → базовый rebuild_dp_row через этот get_dist.
    [[nodiscard]] uint32_t get_dist(uint32_t r, uint32_t t) const override;
    void update(uint32_t timestep) override;
    void solve(TimePoint end_time) override;
    [[nodiscard]] std::vector<uint32_t> get_schedule() const override;
    // persist capped rebuild ТОЛЬКО при queue_depth==1 (qd>1 пересобирает dp по раундам).
    [[nodiscard]] TimePoint rebuild_deadline_for(TimePoint end_time) const override;

private:
    uint32_t queue_depth = 1;

    // desires_queue[r] = очередь задач робота r (head + tail).
    std::vector<std::vector<uint32_t>> desires_queue;
    // tail_node[r] = node после выполнения всей очереди (для пустой — robots[r].node).
    std::vector<uint32_t> tail_node;
    // task_end_node[t] = node последнего waypoint задачи t (dir=0).
    std::vector<uint32_t> task_end_node;

    [[nodiscard]] uint32_t get_dist_from_node(uint32_t source_node, uint32_t t) const;
    void rebuild_task_caches(uint32_t t);
    void add(uint32_t r, uint32_t t);
    void validate();
};

} // namespace straple
