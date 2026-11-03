#pragma once

#include <scheduler/dp_scheduler.hpp>
#include <utils/time.hpp>

#include <atomic>
#include <cstdint>
#include <vector>


class SharedEnvironment;

namespace straple {

class MovementHeatmap;

// Top-K Hungarian + Greedy hybrid scheduler (флагман). На малых-средних N решает
// task assignment через Hungarian на РАЗРЕЖЕННОЙ cost-матрице (top-K ближайших задач
// на робота, union по всем роботам); на больших N — fallback на greedy heap (база
// DpScheduler). Опционально: congestion-aware cost через scheduler-DHM, lookahead-пул
// скоро-освобождающихся роботов, queue-pre-claim цепочек, bounded LNS-refine.
//
// Наследует DpScheduler — общее (dp[r], rebuild_dp, finalize, pipeline get_impl) в базе;
// здесь переопределены get_dist (congestion+lookahead+stability), update (lookahead-пул),
// solve, before_solve (recompute_congestion ДО update) и after_solve_log.
//
// Параметры: LORR_TOPK_HUNGARIAN_K (кандидатов на робота), _THRESHOLD (N до sparse
// Hungarian), _SOURCE_WEIGHT (sw в dist).
class TopkHungarianGreedyScheduler : public DpScheduler {
public:
    explicit TopkHungarianGreedyScheduler(uint32_t threads) : DpScheduler(threads) {}

protected:
    [[nodiscard]] SchedulerType scheduler_type() const override {
        return SchedulerType::TOPK_HUNGARIAN_GREEDY;
    }

    [[nodiscard]] uint32_t get_dist(uint32_t r, uint32_t t) const override;
    void before_solve(const Request &request, TimePoint end_time) override;
    void update(uint32_t timestep) override;
    void solve(TimePoint end_time) override;
    void after_solve_log(const Request &request) const override;

    // Диагностика последнего solve в metrics.scheduler.series.* / .diag.* (под
    // LORR_STATS). Поля уже заполнены solve()/before_solve в topk_ (private) и
    // DpScheduler::stats_ (protected); этот override поднимает их в Scheduler::get.
    [[nodiscard]] bridge::detail::SchedulerDiagStats last_diag_stats() const override {
        bridge::detail::SchedulerDiagStats diag = base_diag_stats();  // free_*/fixed_taken/solve_budget/rdp_*
        diag.mode_used = static_cast<int>(topk_.mode_used);
        diag.refine_churn = static_cast<long>(topk_.refine_swaps) + static_cast<long>(topk_.refine_repls);
        diag.topk_unique_tasks = static_cast<long>(topk_.topk_unique_tasks);
        diag.hungarian_assigned_real = static_cast<long>(topk_.hungarian_assigned_real);
        diag.hungarian_assigned_dummy = static_cast<long>(topk_.hungarian_assigned_dummy);
        diag.topk_build_ms = topk_.topk_build_ms;
        diag.hungarian_ms = topk_.hungarian_ms;
        return diag;
    }

private:
    // topk-специфичная диагностика (общая — в DpScheduler::stats_).
    struct Stats {
        uint32_t mode_used     = 0;  // 0 = greedy heap, 1 = top-K Hungarian
        uint32_t k_cfg         = 0;
        uint32_t threshold_cfg = 0;
        uint32_t source_weight_cfg = 0;
        uint32_t lookahead_k_cfg   = 0;
        uint32_t lookahead_pool    = 0;
        uint32_t lookahead_claimed = 0;
        uint32_t lookahead_queued  = 0;
        uint32_t topk_unique_tasks = 0;
        uint32_t hungarian_assigned_real = 0;
        uint32_t hungarian_assigned_dummy = 0;
        uint32_t refine_swaps  = 0;
        uint32_t refine_repls  = 0;
        uint32_t refine_passes = 0;
        double   topk_build_ms = 0;
        double   hungarian_ms  = 0;
    };
    Stats topk_;

    uint32_t source_weight = 1;
    uint32_t threshold     = 2000;
    uint32_t k_topk        = 20;
    uint32_t lookahead_k   = 0;
    uint32_t lookahead_pct  = 0;
    uint32_t lookahead_base = 0;
    uint32_t queue_depth    = 1;
    uint32_t lookahead_offset_weight = 1;
    uint32_t stability_bonus = 0;
    uint32_t refine_iters = 0;
    uint32_t refine_k     = 0;

    // Congestion-aware cost через scheduler-DHM (default-off). congestion_owner —
    // этот вызов на потоке-владельце get_scheduler_dynamic_hm(). congestion_active —
    // congestion реально применяется; при false cost байт-в-байт baseline.
    bool congestion_owner  = false;
    bool congestion_active = false;
    const MovementHeatmap *heatmap_snapshot_ = nullptr;
    const std::atomic<bool> *refresh_signal_ = nullptr;
    double dhm_lambda          = 0.0;
    double dhm_scale           = 4.0;
    uint32_t dhm_recompute_every = 1;
    uint32_t dhm_max_targets     = 0;
    uint32_t dhm_budget_ms       = 40;
    bool dhm_random_only         = true;

    // Исходная задача робота (до reassign-сброса) — для stability_bonus.
    std::vector<uint32_t> robot_prev_task;

    // Lookahead-пул (active при lookahead_k>0): занятые роботы, добавленные в матчинг.
    std::vector<char> is_lookahead;        // 0=нет, 1=joint(в free_robots), 2=queue(fixed+preclaim)
    std::vector<uint32_t> lookahead_source_cell;  // 1-based клетка завершения
    std::vector<uint64_t> lookahead_offset;
    std::vector<uint32_t> lookahead_pool;  // joint-mode агенты (restore desires)
    std::vector<uint32_t> queue_agents;    // queue-mode агенты (pre-claim цепочек)

    // topk-специфичные cost-хелперы (congestion / клетка-источник).
    [[nodiscard]] uint32_t hm_from_cell(uint32_t cell_1based, uint32_t target_pos) const;
    [[nodiscard]] uint32_t dyn_or_hm(uint32_t source_node, uint32_t target_pos) const;
    [[nodiscard]] uint32_t dyn_or_hm_from_cell(uint32_t cell_1based, uint32_t target_pos) const;

    void recompute_congestion(TimePoint end_time);
    void build_lookahead_pool(const std::vector<uint32_t> &busy_robots);
    void preclaim_queue_chains();

    // topk add/remove — без cur_score (топк не ведёт суммарную цену); затеняют базовые.
    void add(uint32_t r, uint32_t t);
    void remove(uint32_t r);

    static std::vector<uint32_t> hungarian_min_sum(
            const std::vector<int64_t> &cost,
            uint32_t n,
            uint32_t m,
            TimePoint end_time = TimePoint::max());

    void solve_topk_hungarian(TimePoint end_time);
    void solve_greedy_heap(TimePoint end_time);
    void refine(TimePoint end_time);
};

} // namespace straple
