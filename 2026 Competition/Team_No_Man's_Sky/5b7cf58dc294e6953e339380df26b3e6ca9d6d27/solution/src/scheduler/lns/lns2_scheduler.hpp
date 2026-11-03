#pragma once

#include <scheduler/dp_scheduler.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <limits>
#include <mutex>
#include <unordered_map>
#include <vector>


namespace straple {

// LNS2: расширение LNS с двумя режимами (SINGLE/MULTI) и явным enum objective.
// MULTI — каждый робот получает очередь задач переменной длины; LNS работает над
// полной раскладкой queue[r]. Наследует DpScheduler: общее dp[r]/rebuild_dp/finalize/
// pipeline в базе; здесь — objective-aware стоимость, warm start, initial fill,
// LNS loops (single/multi), destroy+repair.
//
// Параметры (LORR_LNS2_*): SOURCE_WEIGHT, MAX_ITERS, SWAP_FRACTION, INITIAL_SOLVER
// (0=greedy,1=hungarian), MODE (SINGLE|MULTI), OBJECTIVE.

enum class Lns2Mode : uint8_t {
    SINGLE,
    MULTI,
    NUM
};

enum class Lns2Objective : uint8_t {
    SUM,
    SUM_SQ,
    P95_SUM,
    SUM_COMPLETION_TIMES,
    MAKESPAN,
    SOFT_MAKESPAN,
    NUM
};

class Lns2Scheduler : public DpScheduler {
public:
    static constexpr uint32_t kNoPos = std::numeric_limits<uint32_t>::max();

    explicit Lns2Scheduler(uint32_t threads) : DpScheduler(threads) {}

    [[nodiscard]] double get_score() const;

protected:
    [[nodiscard]] SchedulerType scheduler_type() const override {
        return SchedulerType::LNS2;
    }

    [[nodiscard]] bridge::detail::SchedulerPhaseMs last_phase_ms() const override {
        return {stats.update_ms, stats_.rebuild_dp_ms, stats.solve_ms};
    }

    // Диагностика LNS2 → metrics.scheduler.lns2.* (под LORR_STATS): free_*/solve_budget
    // + lns_iters/accepted (swaps+repls+inserts) из собственного stats.
    [[nodiscard]] bridge::detail::SchedulerDiagStats last_diag_stats() const override {
        bridge::detail::SchedulerDiagStats diag;
        diag.free_tasks = static_cast<long>(stats.free_tasks);
        diag.free_robots = static_cast<long>(stats.free_robots);
        diag.fixed_taken = static_cast<long>(stats.fixed_taken);
        diag.solve_budget_remaining_us = static_cast<long long>(stats.solve_budget_remaining_us);
        diag.lns_iters = static_cast<long>(stats.lns_iters);
        diag.lns_accepted = static_cast<long>(stats.lns_swaps_accepted)
                          + static_cast<long>(stats.lns_repls_accepted)
                          + static_cast<long>(stats.lns_inserts_accepted);
        return diag;
    }

    [[nodiscard]] uint32_t get_dist(uint32_t r, uint32_t t) const override;
    void before_solve(const Request &request, TimePoint end_time) override;
    void update(uint32_t timestep) override;
    void solve(TimePoint end_time) override;
    [[nodiscard]] std::vector<uint32_t> get_schedule() const override;

private:
    // Per-tick диагностика (только для таймингов фаз + локального анализа; внешних
    // читателей нет). rebuild_dp_ms читается из базового stats_ (см. last_phase_ms).
    struct Stats {
        uint32_t timestep      = 0;
        uint32_t total_robots  = 0;
        uint32_t total_tasks   = 0;
        uint32_t free_robots   = 0;
        uint32_t free_tasks    = 0;
        uint32_t fixed_taken   = 0;
        uint32_t assigned      = 0;
        uint32_t fallback_assigned = 0;

        uint32_t warmstart_kept     = 0;
        uint32_t warmstart_dropped  = 0;
        uint32_t persistent_size    = 0;

        uint32_t lns_iters           = 0;
        uint32_t lns_swaps_accepted  = 0;
        uint32_t lns_repls_accepted  = 0;
        uint32_t lns_inserts_accepted = 0;
        uint32_t lns_swaps_attempted = 0;
        uint32_t lns_repls_attempted = 0;
        uint32_t lns_inserts_attempted = 0;
        double   score_initial       = 0;
        double   score_final         = 0;

        uint32_t multi_total_queued  = 0;
        uint32_t multi_max_queue     = 0;
        double   multi_avg_queue     = 0;
        uint32_t multi_empty_robots  = 0;

        uint32_t source_weight_cfg   = 0;
        uint32_t max_iters_cfg       = 0;
        uint32_t swap_fraction_cfg   = 0;
        uint32_t initial_solver_cfg  = 0;
        uint32_t mode_cfg            = 0;
        uint32_t objective_cfg       = 0;
        uint32_t destroy_max_iters_cfg = 0;
        uint32_t initial_solver_used = 0;

        double   update_ms       = 0;
        double   rebuild_dp_ms   = 0;
        double   solve_ms        = 0;
        double   warmstart_ms    = 0;
        double   initial_fill_ms = 0;
        double   lns_ms          = 0;

        int64_t  solve_budget_remaining_us  = 0;
    };
    Stats stats;

    uint32_t source_weight = 1;
    uint32_t max_iters     = 100000;
    uint32_t swap_fraction = 20;
    uint32_t initial_solver = 0;
    uint32_t initial_hungarian_threshold = 300;
    uint32_t destroy_max_iters = 0;
    uint32_t destroy_size = 30;
    Lns2Mode mode = Lns2Mode::SINGLE;
    Lns2Objective objective = Lns2Objective::SUM;

    uint32_t p95_threshold = 0;

    // Состояние MULTI mode (SINGLE использует базовые desires/task_to_robot).
    std::vector<std::vector<uint32_t>> queue;
    std::vector<uint32_t> tail_node;
    std::vector<uint32_t> task_position;
    std::vector<std::vector<uint32_t>> edge_cost;
    std::vector<uint64_t> queue_total_dist;

    std::vector<uint32_t> task_end_node;

    static std::unordered_map<uint32_t, uint32_t> persistent_assignment;
    static std::unordered_map<uint32_t, uint32_t> persistent_position;
    static uint32_t persistent_last_timestep;
    static std::mutex persistent_mutex_;

    bool persistent_owner_ = false;

    [[nodiscard]] uint32_t get_dist_from(uint32_t source_node, uint32_t t) const;
    void rebuild_task_caches(uint32_t t);
    void validate();

    void single_add(uint32_t r, uint32_t t);

    void multi_recompute_queue(uint32_t r);
    void multi_append(uint32_t r, uint32_t t);
    void multi_remove_at(uint32_t r, uint32_t i);
    void multi_insert_at(uint32_t r, uint32_t i, uint32_t t);
    [[nodiscard]] double multi_score_delta_for_append(uint32_t r, uint32_t e_new) const;
    [[nodiscard]] double multi_score_full_recompute_robot(uint32_t r) const;
    [[nodiscard]] double compute_objective() const;

    void warm_start_single();
    void warm_start_multi();
    void initial_fill_greedy_single(TimePoint end_time);
    void initial_fill_hungarian_single(TimePoint end_time);
    void initial_fill_multi(TimePoint end_time);

    void lns_loop_single(TimePoint end_time);
    void lns_loop_multi(TimePoint end_time);

    [[nodiscard]] static std::vector<uint32_t> hungarian_min_sum(
            const std::vector<int64_t> &cost,
            uint32_t n,
            uint32_t m);
};

} // namespace straple
