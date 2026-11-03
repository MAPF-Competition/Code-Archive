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
        uint32_t throttle_parked = 0;
        uint32_t throttle_kept_owners = 0;
        uint32_t throttle_stuck_parked = 0;
        uint32_t stuck_bad_zones = 0;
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
    uint32_t task_metric_min_dirs = 0;
    uint32_t task_metric_weight = 1;
    double   sched_cong_weight = 0.0;
    uint32_t sched_cong_zone   = 16;
    double   greedy_zone_weight   = 0.0;
    uint32_t greedy_zone_size     = 8;
    uint32_t greedy_zone_step_cap = 64;
    double   active_fraction = 1.0;
    double   active_nearest_fraction = 1.0;
    // One-shot эксперимент (LORR_SCHEDULER_ONESHOT): раздать всем один раз, дальше
    // ничего не назначать. Флаг «первый solve уже сделан».
    bool     oneshot_done_ = false;
    uint32_t throttle_stuck_zone = 0;
    uint32_t throttle_stuck_ticks = 8;
    uint32_t throttle_stuck_min = 6;
    bool     throttle_stuck_park_owners = false;
    uint32_t spread_active_zone = 0;
    uint32_t spread_key = 0;
    uint32_t spread_capacity = 0;
    // Кэш free-cell count на зону для capacity-weighted spread (пересчёт при смене zsize).
    std::vector<uint32_t> spread_zone_free_;
    uint32_t spread_zone_free_zsize_ = 0;

    // Corridor-capacity route-load admission (corridor_cap>0). corridor_seg_ —
    // статическая (карта неизменна) разметка клетки → id связного сегмента
    // bridge-рёбер (−1 = не коридор); строится один раз (corridor_seg_built_).
    // corridor_seg_load_ — per-сегмент счётчик активных прокси-маршрутов, сброс
    // каждый solve. Default-off (cap=0) → ветка не трогается, байт-в-байт.
    uint32_t corridor_cap = 0;
    std::vector<int32_t> corridor_seg_;
    uint32_t corridor_seg_count_ = 0;
    uint32_t corridor_seg_built_ = 0;
    std::vector<uint32_t> corridor_seg_load_;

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

    // Endpoint-load congestion-поле (sched_cong_weight>0): per-zone счётчик
    // waypoint'ов занятых задач; строится в конце update(), читается get_dist().
    std::vector<uint32_t> sched_zone_load;
    uint32_t sched_zone_grid_cols = 0;
    uint32_t sched_map_cols = 0;

    // Within-solve zone-load greedy-ветки (greedy_zone_weight>0): штамп маршрутов
    // назначений текущего solve + lazy reprice кучи.
    std::vector<uint32_t> greedy_zone_load;
    uint32_t greedy_zone_grid_cols = 0;
    uint32_t greedy_map_cols = 0;

    // Бюджет НОВЫХ назначений текущего solve (fleet-throttle, active_fraction<1.0).
    uint32_t assign_budget = UINT32_MAX;

    // Fleet-throttle v2 (active_nearest_fraction<1.0): 0 = робот припаркован в этом
    // solve (исключён из матчинга и fallback, получает -1). Заполняется
    // apply_active_nearest_throttle(); при выключенном рычаге — все 1.
    std::vector<char> active_eligible_;

    // Динамический throttle по stuck-зонам (throttle_stuck_zone>0): стагнация
    // позиций трекается между вызовами на persistent-инстансе (по тикам
    // снапшота, а не вызовам — BACKGROUND зовёт get() чаще тиков); зона с
    // ≥ throttle_stuck_min застрявших (стагнация ≥ throttle_stuck_ticks)
    // считается плохой — свободным агентам в ней задачи не выдаются.
    std::vector<uint32_t> stagnation_prev_loc_;
    std::vector<uint32_t> stagnation_ticks_;
    std::vector<uint32_t> stuck_zone_count_;
    uint32_t stuck_zone_grid_cols_ = 0;
    uint32_t stuck_map_cols_ = 0;
    uint32_t stagnation_last_timestep_ = 0;
    // Реальный тик симулятора (env->system_timestep) из before_solve: в update()
    // приходит env->curr_timestep, который bridge шедулеру не синхронизирует
    // (навсегда 0) — стагнация на нём не растёт ни в одном режиме.
    uint32_t snapshot_system_timestep_ = 0;

    void track_stagnation(uint32_t timestep);
    [[nodiscard]] bool in_bad_stuck_zone(uint32_t cell_1based) const;

    // topk-специфичные cost-хелперы (congestion / клетка-источник).
    [[nodiscard]] uint32_t hm_from_cell(uint32_t cell_1based, uint32_t target_pos) const;
    [[nodiscard]] uint32_t dyn_or_hm(uint32_t source_node, uint32_t target_pos) const;
    [[nodiscard]] uint32_t dyn_or_hm_from_cell(uint32_t cell_1based, uint32_t target_pos) const;

    void recompute_congestion(TimePoint end_time);
    void build_lookahead_pool(const std::vector<uint32_t> &busy_robots);
    void preclaim_queue_chains();

    void build_sched_cong_field();
    [[nodiscard]] uint32_t sched_cong_penalty(uint32_t t) const;
    [[nodiscard]] uint32_t greedy_zone_penalty(uint32_t task_id) const;
    void stamp_route_zones(uint32_t from_cell, uint32_t to_cell);
    [[nodiscard]] bool assign_budget_exhausted() const;

    // Corridor-capacity admission (corridor_cap>0): статическая разметка сегментов
    // bridge-рёбер + сбор сегментов, пересечённых прокси-маршрутом новичка.
    void build_corridor_segments();
    void collect_route_segments(uint32_t robot, std::vector<int32_t> &segments) const;

    // Fleet-throttle v2: ограничить активный флот ceil(f·N) — держать busy/owner/
    // lookahead, добрать ближайших к задачам новичков (dp[r][0]), остальных
    // выкинуть из free_robots и пометить active_eligible_=0. См. config.hpp
    // scheduler.active_nearest_fraction.
    void apply_active_nearest_throttle();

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
