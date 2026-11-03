#pragma once

#include <planner/epibt/operations.hpp>

#include <cstdint>
#include <string>
#include <vector>


namespace straple {

// PlanStats — единый сборщик метрик прогона планировщика. Шейрится между
// MSEPIBTX, MSEPIBTX_TICK, MSEPIBTX_LNS, MSEPIBTX_TICK_LNS, PMSEPIBTX_LNS,
// PMSEPIBTX_TICK_LNS. Активируется env LORR_STRAPLE_PLAN_STATS=1.
//
// Что собираем:
//
//   1. Per-step build счётчики (vector size = min_plan_steps):
//      - build_attempted[step]   — сколько раз вызван build(r, step)
//      - build_accepted[step]    — build_impl вернул ACCEPTED (нашли свежий path)
//      - build_failed[step]      — build_impl вернул FAILED (агент остался без улучшения)
//      - build_timeout[step]     — solve вышел по time-out до завершения
//      - tail_off_graph[step]    — tail_phase: new_concept == 0 (path обрывается)
//      - tail_task_done[step]    — tail_phase: task_done_at_next
//      - tail_conflict_skip[step] — tail_phase: shifted_op конфликтует, скип add
//      - tail_normal[step]       — tail_phase: нормальный shift
//      - skipped_init_count      — сколько агентов force-reserved в init
//      - n_robots, op_len, action_cost, min_plan_steps
//      - lns_iters_attempted, lns_iters_accepted (для LNS-наследников)
//
//   2. Per-cell action distribution в финальном agent_horizon:
//      - cells_with_F_pct, cells_with_R_pct, cells_with_W_pct  — гистограмма
//        по бакетам [0, 5%, 25%, 50%, 75%, 100%]: что доля времени каждой
//        cell проводится в F/R/W ходах в плане. Помогает увидеть congestion
//        зоны (где много W = пробки) и mismatch с guidance.
//
//   3. Top-K агентов застрявших ("0 builds_accepted на multiple steps").
//
// Вывод — одна строка в stderr на каждый planner-вызов:
// [straple_plan_stats] planner=<NAME> tick=<...> n_agents=<N> ...
//
// Дополнительно — DUMP более детального текста при LORR_STRAPLE_PLAN_STATS_VERBOSE=1.
struct PlanStats {
    std::string planner_name;
    uint32_t n_robots = 0;
    uint32_t min_plan_steps = 0;
    uint32_t op_len = 0;
    uint32_t action_cost = 1;

    // Per-step counters.
    std::vector<uint64_t> build_attempted;
    std::vector<uint64_t> build_accepted;
    std::vector<uint64_t> build_failed;
    std::vector<uint64_t> build_finished_skip;// is_task_finished_at_step skip
    std::vector<uint64_t> build_skipped_init; // skipped_init guard skip

    // Per-step tail counters (size = min_plan_steps - 1).
    std::vector<uint64_t> tail_off_graph;
    std::vector<uint64_t> tail_task_done;
    std::vector<uint64_t> tail_conflict_skip;
    std::vector<uint64_t> tail_normal;

    uint64_t solve_steps_completed = 0;// сколько step'ов прошло до time-out
    bool solve_timed_out = false;

    uint32_t skipped_init_count = 0;

    // LNS overlay.
    uint64_t lns_iters_total = 0;
    uint64_t lns_iters_accepted = 0;

    // Per-cell action distribution. Aggregate over all (r, step) of
    // agent_horizon, then bucket cells by action share.
    // bucket_F[b] / bucket_R[b] / bucket_W[b] — count of cells in bucket b.
    // Buckets: [0% — 5%], (5% — 25%], (25% — 50%], (50% — 75%], (75% — 100%].
    // 5 buckets. cells_total = total free cells.
    std::array<uint64_t, 5> bucket_F{};
    std::array<uint64_t, 5> bucket_R{};
    std::array<uint64_t, 5> bucket_W{};
    uint32_t cells_total = 0;

    // Stuck agents — те, у кого build_accepted == 0 на всех step (полностью
    // не нашли путь). Считаем количество.
    uint32_t stuck_agents = 0;

    // initialise per-step vectors.
    void init(const std::string &name, uint32_t robots_n, uint32_t plan_steps,
              uint32_t op_l, uint32_t action_cost_v);

    // Tally per-cell action distribution on agent_horizon.
    void tally_action_distribution(
            const std::vector<std::vector<ActionType>> &agent_horizon,
            const std::vector<uint32_t> &start_nodes_for_walk);

    // Tally stuck agents (build_accepted across steps == 0).
    void tally_stuck_agents(const std::vector<uint64_t> &per_agent_accepts);

    // Print one-line summary to stderr if env LORR_STRAPLE_PLAN_STATS=1.
    void log_if_enabled(int planner_tick = -1) const;
};

[[nodiscard]] bool plan_stats_enabled();
[[nodiscard]] bool plan_stats_verbose_enabled();

// Глобальный аккумулятор кросс-call метрик. После каждого PlanStats::log_if_enabled
// статистика прибавляется в глобальный bucket. atexit() выводит summary —
// эта строка очень удобна для post-mortem (видно "за весь прогон 30%
// build_failed на step=2 стабильно").
struct GlobalPlanStatsAccumulator {
    std::string planner_name;
    uint64_t calls = 0;
    uint64_t timed_out_calls = 0;

    uint64_t total_attempted = 0;
    uint64_t total_accepted = 0;
    uint64_t total_failed = 0;
    uint64_t total_finished_skip = 0;
    uint64_t total_skipped_init_skip = 0;
    uint64_t total_tail_off = 0;
    uint64_t total_tail_done = 0;
    uint64_t total_tail_conflict = 0;
    uint64_t total_tail_normal = 0;
    uint64_t total_lns_iters = 0;
    uint64_t total_lns_accepted = 0;
    uint64_t stuck_agents_min = UINT64_MAX;
    uint64_t stuck_agents_max = 0;
    uint64_t stuck_agents_sum = 0;

    // sum cells in each bucket across all planner-calls (for averaging later)
    std::array<uint64_t, 5> sum_W{};
    std::array<uint64_t, 5> sum_R{};
    std::array<uint64_t, 5> sum_F{};

    void absorb(const PlanStats &ps);
    void log_summary() const;
};

GlobalPlanStatsAccumulator &get_plan_stats_accumulator();

} // namespace straple
