#pragma once

#include <environment/robot.hpp>
#include <planner/epibt/operations.hpp>
#include <utils/time.hpp>

#include <array>
#include <cstdint>


namespace straple {

// EPIBTX_TICK = EPIBTX с per-tick reservation модели ресурсов вместо per-action.
//
// EPIBTX резервирует used_pos[node][depth] и used_edge[edge][depth] где depth —
// индекс действия (0..epibt.depth-1). Каждое действие занимает action_cost
// тиков, но reservation один на всё окно — это блокирует поточное движение
// нескольких роботов через один bottleneck (например F→F через cell x в разные
// окна одной депт).
//
// EPIBTX_TICK раскладывает резервирование по тикам:
//   used_pos[node][tick]   tick ∈ [0, depth × action_cost - 1]
//   used_edge[edge][tick]  tick ∈ [0, depth × action_cost - 1]
//
// Семантика per primitive (Δ = action_cost):
//   F (prev → next):
//     - vertex prev   на тиках [base, base+Δ-2]   (робот физически в prev)
//     - vertex next   на тике  base+Δ-1           (момент перехода)
//     - 6 directed edges (forward_edges от prev) на тике base+Δ-1
//     - частный случай Δ=1: vertex prev на slot base+0, vertex next тоже
//       на slot base+0, edges на base+0.
//   R / C / W (на vertex prev):
//     - vertex prev   на тиках [base, base+Δ-1]   (робот стоит весь action)
//
// 6-edge модель наследована из EPIBTX и резервируется только на тике перехода
// (момент когда физически происходит movement).
//
// Action cost (Δ) выводится из robots[*].primitive_duration (max), как в
// EPIBT2. Если все роботы FREE (duration=0), Δ=1 (degenerate, equivalent
// EPIBTX-семантике).
class EPIBTX_TICK {
protected:
    Robots &robots;

    TimePoint end_time;

    double cur_score = 0;

    double old_score = 0;

    uint32_t visited_counter = 1;

    uint32_t recursion_counter = 0;

    uint32_t inheritance_priority = 0;

    uint32_t action_cost_ = 1;
    uint32_t time_slots_ = 1;// = (depth + wait_cap_) × action_cost_

    // Param-wait: WAIT переменной длительности, вставляемый в base-op.
    //   wait_cap_ == 0 → выключено, поведение байт-в-байт fixed-tick EPIBTX_TICK.
    //   wait_cap_ > 0  → robot_desires получает «виртуальные» op-id (>= num_real_ops_),
    //     каждый резолвится в (base_op, wait_pos, wait_dur) через wait_params_:
    //     вставить wait_dur лишних WAIT-примитивов на позицию wait_pos в base_op,
    //     сдвинув тик `base` последующих ходов на wait_dur × action_cost. Геометрия
    //     (клетки/рёбра) идентична base_op — меняется только тиковый сдвиг, поэтому
    //     никакого нового path-precompute не нужно (reuse oneshot_* от base_op).
    uint32_t num_real_ops_ = 0;
    uint32_t wait_cap_ = 0;

    struct WaitParam {
        uint32_t base_op = 0;
        uint32_t wait_pos = 0;
        uint32_t wait_dur = 0;
    };
    std::vector<WaitParam> wait_params_;

    std::vector<uint32_t> desires;

    std::vector<uint32_t> curr_visited;

    std::vector<uint32_t> visited;

    std::vector<uint32_t> visited_num;

    std::vector<uint32_t> order;

    std::vector<double> robot_power;

    std::vector<std::vector<int64_t>> smart_dist_dp;

    std::vector<std::vector<uint32_t>> robot_desires;

    // Per-tick reservation:
    //   used_pos[pos][tick]  — owner robot id of vertex `pos` at slot `tick`.
    //   used_edge[edge][tick] — owner robot id of directed edge at slot.
    std::vector<std::vector<uint32_t>> used_pos;

    std::vector<std::vector<uint32_t>> used_edge;

    std::vector<bool> skipped_init_;

    // Idea 8 (TD): force-rotate override после solve(). -1 = no override,
    // иначе cast'ится в ActionType. Применяется только в get_actions() /
    // get_action_horizon(); reservation table и desires остаются consistent.
    std::vector<int8_t> forced_first_action_override_;

    uint64_t op_considered_run_ = 0;
    uint64_t op_accepted_run_ = 0;
    uint64_t op_multi_conflict_skip_run_ = 0;

    [[nodiscard]] bool validate_path(uint32_t r, uint32_t desired) const;

    // Резолв op-id (реального или виртуального) в (base_op, wait_pos, wait_dur).
    // Реальный id (< num_real_ops_) → {id, 0, 0} (без вставленного wait).
    [[nodiscard]] WaitParam resolve_op(uint32_t desired) const;

    [[nodiscard]] uint32_t get_used(uint32_t r) const;

    [[nodiscard]] int64_t get_smart_dist_IMPL(uint32_t r, uint32_t desired) const;

    [[nodiscard]] int64_t get_smart_dist(uint32_t r, uint32_t desired) const;

    void update_score(uint32_t r, uint32_t desired, int sign);

    void add_path(uint32_t r);

    void remove_path(uint32_t r);

    [[nodiscard]] static bool primitive_lock_allows(const Robot &r, uint32_t desired);

    enum class RetType {
        FAILED,
        ACCEPTED,
        REJECTED,
    };

    RetType build_impl(uint32_t r);

    void build(uint32_t r);

    // solve() = run_build_pass() + apply_deadlock_force_rotate(). Вынесены в
    // отдельные protected-методы, чтобы LNS-обёртка (EPIBTX_TICK_LNS) могла
    // сделать initial build (run_build_pass), затем свои LNS-свипы, и только
    // ПОСЛЕ них один раз посчитать deadlock-override на ФИНАЛЬНЫХ desires
    // (иначе override остался бы от initial-плана и противоречил бы LNS-плану).
    void run_build_pass();

    void apply_deadlock_force_rotate();

public:
    EPIBTX_TICK(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                uint32_t wait_cap = 0);

    EPIBTX_TICK(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                const std::vector<std::vector<uint32_t>> &shared_robot_desires);

    void solve();

    [[nodiscard]] double get_score() const;

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<ActionType> get_actions() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;

    // Диагностика солвера: op_considered_run_/op_accepted_run_ СБРАСЫВАЮТСЯ в начале
    // каждого solve() и считаются за один проход. EPIBTX_TICK гоняет solve() ДВАЖДЫ
    // за boundary (dispatch), поэтому getter отражает ПОСЛЕДНИЙ проход (op_accept_rate
    // корректен — числитель/знаменатель из одного прохода; абсолютные op_*_avg —
    // per-pass, а не суммарно за оба прохода). Поднимаются в
    // metrics.planner.epibtx_tick.* через fill_family_diag.
    [[nodiscard]] uint64_t get_op_considered() const { return op_considered_run_; }
    [[nodiscard]] uint64_t get_op_accepted() const { return op_accepted_run_; }

    [[nodiscard]] const std::vector<std::vector<int64_t>> &get_smart_dist_dp_ref() const {
        return smart_dist_dp;
    }

    [[nodiscard]] const std::vector<std::vector<uint32_t>> &get_robot_desires_ref() const {
        return robot_desires;
    }

private:
    void init_used_pos_edge_and_order();

    void init_seed_desires();

    // Param-wait: строит глобальную таблицу wait_params_ (base_op ×
    // wait_pos × wait_dur) и расширяет robot_desires виртуальными op-id. No-op при
    // wait_cap_ == 0. Вызывается из ctor после построения robot_desires.
    void build_param_wait_candidates();

    [[nodiscard]] uint32_t infer_action_cost() const;
};

} // namespace straple
