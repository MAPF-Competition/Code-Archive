#pragma once

#include <scheduler/dp_scheduler.hpp>
#include <utils/time.hpp>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <random>
#include <unordered_map>
#include <vector>


namespace straple {

enum class LnsObjective : uint8_t {
    SUM,
    SUM_SQ,
    P95_SUM,
    NUM
};

// LNS-based assignment scheduler. С persistent state между вызовами планирования.
// Наследует DpScheduler: общее dp[r]/rebuild_dp/finalize/pipeline в базе. Здесь —
// objective-aware стоимость, warm start из class-static assignment'а прошлого тика,
// initial fill (greedy/hungarian), LNS loop (2-opt swap + replacement, опц. async-island
// при threads>1) и destroy+repair.
//
// Особенности: класс-static map (task_id → robot_id) переживает пересоздание инстанса;
// warm start применяет старое назначение к новому free-набору, устаревшее отбрасывает.
//
// Параметры (kDefaults в config.hpp): LORR_LNS_SOURCE_WEIGHT, _MAX_ITERS, _SWAP_FRACTION
// (= K worst-pairs/pass), _INITIAL_SOLVER (0=greedy,1=hungarian), _OBJECTIVE
// (0=SUM,1=SUM_SQ,2=P95_SUM).
class LnsScheduler : public DpScheduler {
public:
    explicit LnsScheduler(uint32_t threads) : DpScheduler(threads) {}

    [[nodiscard]] double get_score() const;

protected:
    [[nodiscard]] SchedulerType scheduler_type() const override {
        return SchedulerType::LNS;
    }

    // update/solve пишут тайминги фаз в собственный stats; rebuild_dp_ms — из базового
    // stats_ (базовый rebuild_dp). Метрики диспатча берут отсюда.
    [[nodiscard]] bridge::detail::SchedulerPhaseMs last_phase_ms() const override {
        return {stats.update_ms, stats_.rebuild_dp_ms, stats.solve_ms};
    }

    // Диагностика LNS → metrics.scheduler.lns.* (под LORR_STATS): free_*/solve_budget
    // + lns_iters/accepted из собственного stats. См. SchedulerDiagStats.
    [[nodiscard]] bridge::detail::SchedulerDiagStats last_diag_stats() const override {
        bridge::detail::SchedulerDiagStats diag;
        diag.free_tasks = static_cast<long>(stats.free_tasks);
        diag.free_robots = static_cast<long>(stats.free_robots);
        diag.fixed_taken = static_cast<long>(stats.fixed_taken);
        diag.solve_budget_remaining_us = static_cast<long long>(stats.solve_budget_remaining_us);
        diag.lns_iters = static_cast<long>(stats.lns_iters);
        diag.lns_accepted = static_cast<long>(stats.lns_swaps_accepted)
                          + static_cast<long>(stats.lns_repls_accepted);
        return diag;
    }

    [[nodiscard]] uint32_t get_dist(uint32_t r, uint32_t t) const override;
    void before_solve(const Request &request, TimePoint end_time) override;
    void update(uint32_t timestep) override;
    void solve(TimePoint end_time) override;

private:
    // Per-tick диагностика LNS (только для таймингов фаз + локального анализа; внешних
    // читателей нет). Общая часть дублирует DpStatsCommon — это нормально (Step 9 не
    // трогает LNS: его богатую диагностику оставляем как есть).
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

        uint32_t lns_iters          = 0;
        uint32_t lns_swaps_accepted = 0;
        uint32_t lns_repls_accepted = 0;
        uint32_t lns_swaps_attempted = 0;
        uint32_t lns_repls_attempted = 0;
        uint32_t dr_iters_attempted = 0;
        uint32_t dr_iters_accepted  = 0;
        uint32_t dr_size_cfg        = 0;
        double   score_initial      = 0;
        double   score_final        = 0;

        uint32_t source_weight_cfg  = 0;
        uint32_t max_iters_cfg      = 0;
        uint32_t swap_fraction_cfg  = 0;
        uint32_t initial_solver_cfg = 0;
        uint32_t objective_kind_cfg = 0;
        uint32_t initial_solver_used = 0;

        double   update_ms     = 0;
        double   rebuild_dp_ms = 0;
        double   solve_ms      = 0;
        double   warmstart_ms  = 0;
        double   initial_fill_ms = 0;
        double   lns_ms        = 0;

        int64_t  solve_budget_remaining_us = 0;
    };
    Stats stats;

    uint32_t source_weight = 1;
    uint32_t max_iters     = 100000;
    uint32_t swap_fraction = 70;
    uint32_t initial_solver = 0;            // 0=GREEDY, 1=HUNGARIAN
    uint32_t initial_hungarian_threshold = 300;
    LnsObjective objective_kind = LnsObjective::SUM;

    uint32_t p95_threshold = 0;

    uint32_t destroy_size      = 30;
    uint32_t destroy_max_iters = 0;
    bool     full_budget       = false;
    const std::atomic<bool> *refresh_signal_ = nullptr;

    // true ⇔ этот инстанс — единственный владелец persistent_* (= request.congestion_owner).
    bool persistent_owner_ = false;

    // Persistent state — переживает уничтожение инстанса между вызовами.
    static std::unordered_map<uint32_t, uint32_t> persistent_assignment;
    static uint32_t persistent_last_timestep;
    static std::mutex persistent_mutex_;

    // objective-aware bookkeeping (cur_score через pair_contribution) — затеняет базовые
    // add/remove (raw dist), т.к. LNS ведёт objective-цену, а не сумму dist.
    void add(uint32_t r, uint32_t t);
    void remove(uint32_t r);

    void warm_start();
    void initial_fill_greedy(TimePoint end_time);
    void initial_fill_hungarian(TimePoint end_time);
    void lns_loop(TimePoint end_time);
    void lns_loop_parallel(TimePoint end_time, int n_threads);
    bool destroy_repair_iteration(TimePoint end_time, uint32_t K, std::mt19937 &rng);

    static std::vector<uint32_t> hungarian_min_sum(
            const std::vector<int64_t> &cost,
            uint32_t n,
            uint32_t m);

    [[nodiscard]] int64_t obj_delta_swap(uint32_t d11, uint32_t d22,
                                          uint32_t d12, uint32_t d21) const;
    [[nodiscard]] int64_t obj_delta_repl(uint32_t d_old, uint32_t d_new) const;
    [[nodiscard]] int64_t pair_contribution(uint32_t d) const;
    void recompute_cur_score();
};

} // namespace straple
