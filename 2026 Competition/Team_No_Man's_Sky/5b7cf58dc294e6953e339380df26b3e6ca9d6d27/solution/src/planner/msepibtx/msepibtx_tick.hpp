#pragma once

#include <environment/robot.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/plan_stats.hpp>
#include <utils/time.hpp>

#include <array>
#include <cstdint>
#include <vector>


namespace straple {

// MSEPIBTX_TICK = MSEPIBTX (multi-step rolling window EPIBTX) с per-tick
// reservation моделью EPIBTX_TICK.
//
// МОТИВАЦИЯ
//
// MSEPIBTX резервирует used_pos[pos][step] / used_edge[edge][step], где step —
// индекс макро-action окна. На картах с action_cost > 1 (warehouse fulfill-B
// action_cost=3, fulfill-A action_cost=5, fulfill-C action_cost=10) это
// блокирует «паровозиков»: агент A на F (X→Y) и агент B сзади на F (Z→X) оба
// претендуют на vertex X в одном step и второй отвергается, хотя физически
// в реальном тике A покидает X к концу его F а B приезжает в X тоже к концу
// его F — они не пересекаются.
//
// EPIBTX_TICK решил это для одного-шагового планирования (+12-16% к EPIBTX),
// но multi-step окно остаётся per-action в MSEPIBTX. MSEPIBTX_TICK переносит
// per-tick модель в multi-step контекст: и rolling window сохраняется (всё
// окно до min_plan_steps шагов), и «паровозики» разрешены.
//
// LAYOUT RESERVATION TABLES
//
//   used_pos[pos][tick]      tick ∈ [0, (min_plan_steps + op_len) * Δ)
//   used_edge[edge][tick]    tick ∈ [0, (min_plan_steps + op_len) * Δ)
//
// где Δ = action_cost_ (выводится из robots[*].primitive_duration, как в
// EPIBTX_TICK; degenerate Δ=1 при freeze-роботах).
//
// На макро-шаге `step` operation длиной op_len = config.planner.epibt.depth
// кладёт броню на тиках [step*Δ, (step + op_len)*Δ - 1]:
//   F (prev → next), на макро-depth d (тики [base_tick + d*Δ, base_tick + (d+1)*Δ - 1]):
//     vertex prev   на тиках [base_tick + d*Δ, base_tick + (d+1)*Δ - 2]
//     vertex next   на тике  base_tick + (d+1)*Δ - 1
//     6 directed edges (forward_edges от prev) на тике base_tick + (d+1)*Δ - 1
//   F при Δ=1 (degenerate): prev и next оба на тике base_tick + d.
//   R / C / W: vertex prev на всех тиках [base_tick + d*Δ, base_tick + (d+1)*Δ - 1].
//
// СКОЛЬЗЯЩЕЕ ОКНО (как в MSEPIBTX)
//
//   step=0 — init_seed_desires кладёт add_path для всех агентов (тики
//            [0, op_len*Δ)).
//   step=k → step=k+1 (run_tail_phase):
//     - remove_path(r, step=k) убирает броню r на тиках [k*Δ, (k+op_len)*Δ).
//     - concept_node/concept_target сдвигаются на следующий waypoint (логика
//       MSEPIBTX::run_tail_phase сохранена 1-в-1).
//     - desired_op[r][k+1] = get_operation_next(desired_op[r][k]) (ABC → BCW).
//     - Если task НЕ завершена на k+1: add_path(r, step=k+1) кладёт броню на
//       тиках [(k+1)*Δ, (k+1+op_len)*Δ).
//
// ОТЛИЧИЕ tail-phase ОТ ОРИГИНАЛЬНОГО MSEPIBTX
//
// MSEPIBTX::run_tail_phase оптимизирован: снимает только head-shelf шага step
// (depth=0) и добавляет один tail-shelf на step + op_len. MSEPIBTX_TICK
// делает full remove + full add на новом step+1. Это ~op_len раз больше
// работы в tail-phase, но сильно упрощает реализацию и снижает риск багов
// при переносе оптимизации в tick-инвариантах. Hot-path оптимизация
// (selective head-removal + tail-add в тиках) — TODO для отдельной итерации.
//
// СОВМЕСТИМОСТЬ С MSEPIBTX-СЕМЕЙСТВОМ
//
// API идентичен MSEPIBTX (тот же набор public методов). Это позволяет в
// будущем сделать MSEPIBTX_TICK_LNS / PMSEPIBTX_TICK_LNS обёртки тем же
// способом, как MSEPIBTX_LNS / PMSEPIBTX_LNS обёрнуты над MSEPIBTX (через
// on_step_after_build hook).
//
// ПАМЯТЬ
//
// Worst-case (warehouse, fulfill-B, action_cost=3, depth=3, min_plan_steps=4):
//   T_total = (4 + 3) * 3 = 21 тиков
//   used_pos:  ~70 000 cells × 21 × 4 B   ≈ 5.9 MB
//   used_edge: ~280 000 edges × 21 × 4 B  ≈ 23.5 MB
// Терпимо. На fulfill-C (action_cost=10): T_total = 7 * 10 = 70 тиков → ~80 MB
// total — близко к пределу heap'а одного solver'а на iron-density, нужно
// проверить (см. acceptance тесты).
class MSEPIBTX_TICK {
protected:
    Robots &robots;

    TimePoint end_time;

    const uint32_t min_plan_steps;

    double cur_score = 0;

    uint32_t visited_counter = 1;

    uint32_t recursion_counter = 0;

    uint32_t inheritance_priority = 0;

    // action_cost выведенный из robots[*].primitive_duration. Δ ≥ 1.
    uint32_t action_cost_ = 1;

    // Полный размер reservation окна в тиках:
    // (min_plan_steps + op_len) * action_cost_.
    uint32_t time_slots_total_ = 1;

    std::vector<std::vector<uint32_t>> desired_op;

    std::vector<uint32_t> curr_visited;

    std::vector<uint32_t> visited;

    std::vector<uint32_t> visited_num;

    std::vector<uint32_t> order;

    std::vector<double> robot_power;

    std::vector<std::vector<int64_t>> smart_dist_dp;

    std::vector<std::vector<uint32_t>> robot_desires;

    // Per-tick reservation: вторая ось — tick, не step.
    std::vector<std::vector<uint32_t>> used_edge;
    std::vector<std::vector<uint32_t>> used_pos;

    std::vector<std::vector<ActionType>> agent_horizon;

    // active step (как в MSEPIBTX): step ∈ [0, min_plan_steps), на котором у
    // агента r лежит активное окно резерваций. -1 = «нет резерваций».
    std::vector<int64_t> agent_active_step;

    std::vector<std::vector<uint32_t>> concept_node;

    std::vector<std::vector<uint32_t>> concept_target;
    std::vector<std::vector<uint32_t>> concept_target_idx;

    // Если init_seed_desires не смог найти валидный desired для агента в
    // primitive-lock'е — он force-резервирует ТОТ desired без collision check
    // и помечает agent в skipped_init_. build_impl пропускает inheritance в
    // такого to_r, чтобы не падать в ASSERT remove_path. Параллель к
    // EPIBTX_TICK::skipped_init_.
    std::vector<bool> skipped_init_;

    uint64_t op_considered_run_ = 0;
    uint64_t op_accepted_run_ = 0;
    uint64_t op_multi_conflict_skip_run_ = 0;

    // PlanStats — per-step build/tail counters + per-cell action distribution.
    // Активно только при LORR_STRAPLE_PLAN_STATS=1 (нулевой overhead иначе).
    PlanStats plan_stats_;
    std::vector<uint64_t> per_agent_accepts_;// для tally_stuck_agents
    std::vector<uint32_t> initial_agent_nodes_;// snapshot для walk-distribution

    [[nodiscard]] bool validate_path(uint32_t r, uint32_t desired, uint32_t step) const;

    [[nodiscard]] uint32_t get_used(uint32_t r, uint32_t step) const;

    [[nodiscard]] int64_t get_smart_dist_IMPL(uint32_t r, uint32_t desired, uint32_t step) const;

    [[nodiscard]] int64_t get_smart_dist(uint32_t r, uint32_t desired) const;

    void update_score(uint32_t r, uint32_t desired, int sign);

    // base_tick = step * action_cost_. Бронируем тики
    // [base_tick, base_tick + op_len * action_cost_) с обрезанием по
    // time_slots_total_ (D6).
    void add_path(uint32_t r, uint32_t step);

    void remove_path(uint32_t r, uint32_t step);

    [[nodiscard]] static bool primitive_lock_allows(const Robot &r, uint32_t desired);

    [[nodiscard]] bool is_task_finished_at_step(uint32_t r, uint32_t step) const;

    enum class RetType {
        FAILED,
        ACCEPTED,
        REJECTED,
    };

    RetType build_impl(uint32_t r, uint32_t step);

    void build(uint32_t r, uint32_t step);

    virtual void on_step_after_build(uint32_t step);

    void init_seed_desires();

public:
    MSEPIBTX_TICK(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                  uint32_t min_plan_steps);

    virtual ~MSEPIBTX_TICK() = default;

    void solve();

    void reset_run_stats();
    void prepare_step(uint32_t step);
    bool run_build_phase(uint32_t step);
    void run_tail_phase(uint32_t step);
    void finalize_run_stats() const;

    [[nodiscard]] double get_score() const;

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;

    // Диагностика солвера за окно (plain-счётчики, всегда считаются). Поднимаются в
    // metrics.planner.msepibtx.* через fill_family_diag. Покрывает и MSEPIBTX_TICK_LNS
    // (наследник). Standalone-портфели PMSEPIBTX_LNS* op-счётчиков не имеют → у них
    // op_* пустые (только calls/solve_ms/planned_wait).
    [[nodiscard]] uint64_t get_op_considered() const { return op_considered_run_; }
    [[nodiscard]] uint64_t get_op_accepted() const { return op_accepted_run_; }

    [[nodiscard]] uint32_t get_min_plan_steps() const;

private:
    void init_used_pos_edge_and_order();

    [[nodiscard]] uint32_t infer_action_cost() const;
};

} // namespace straple
