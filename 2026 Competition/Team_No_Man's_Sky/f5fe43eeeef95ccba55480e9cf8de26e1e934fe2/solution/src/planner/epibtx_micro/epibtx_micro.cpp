#include <planner/epibtx_micro/epibtx_micro.hpp>

#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>


namespace straple {

// Build effective seed for EPIBTX_MICRO ctor: try inherited[r] (shifted if
// action completed), validate primitive_lock + path existence, fallback to
// fallback_seed[r] (typically 0 = WWW) on failure.
std::vector<uint32_t> EPIBTX_MICRO::compute_effective_seed(
        const World &robots,
        const std::vector<uint32_t> &fallback_seed,
        const std::vector<uint32_t> &inherited_desires,
        const std::vector<int> &prev_loc,
        const std::vector<int> &prev_ori) {
    std::vector<uint32_t> effective_seed = fallback_seed;
    if (effective_seed.size() != robots.size()) {
        effective_seed.assign(robots.size(), 0);
    }
    if (inherited_desires.size() != robots.size()) {
        return effective_seed;
    }
    if (prev_loc.size() != robots.size() || prev_ori.size() != robots.size()) {
        return effective_seed;
    }
    const auto &operations_pool = get_operations();
    for (uint32_t r = 0; r < robots.size(); r++) {
        uint32_t inh = inherited_desires[r];
        if (inh >= operations_pool.size()) {
            continue;
        }
        // Detect action completed между прошлым и текущим тиком.
        // ActionModel обновляет state.location/orientation только на counter
        // wrap-around (см. ActionModel.cpp:474-510). Если location/orientation
        // изменились — action завершился, нужен shift.
        const int curr_loc = static_cast<int>(robots[r].pos.get_pos());
        const int curr_ori = static_cast<int>(robots[r].pos.get_dir());
        const bool action_completed = (prev_loc[r] != curr_loc ||
                                       prev_ori[r] != curr_ori);
        if (action_completed) {
            inh = get_operation_next(inh);
            if (inh >= operations_pool.size()) {
                continue;
            }
        }
        // Validate primitive_lock. Для free robot всегда true; для
        // in-primitive — inherited должен соответствовать current primitive
        // (иначе Pass 1 в init_seed_desires проигнорирует seed и возьмёт из
        // robot_desires[r], так что mismatch здесь безопасен — мы просто
        // оставляем fallback_seed[r], Pass 1 всё равно override'ит).
        if (!primitive_lock_allows(robots[r], inh)) {
            continue;
        }
        // Validate path existence на текущем graph.
        const auto &poses_path = oneshot_poses_path(robots[r].node, inh);
        if (poses_path.empty() || poses_path[0] == 0) {
            continue;
        }
        effective_seed[r] = inh;
    }
    return effective_seed;
}

EPIBTX_MICRO::EPIBTX_MICRO(World &robots, TimePoint end_time,
                           const std::vector<uint32_t> &operations)
    : EPIBTX(robots, end_time, operations) {
}

EPIBTX_MICRO::EPIBTX_MICRO(World &robots, TimePoint end_time,
                           const std::vector<uint32_t> &operations,
                           const std::vector<uint32_t> &inherited_desires,
                           const std::vector<int> &prev_loc,
                           const std::vector<int> &prev_ori)
    // Передаём ORIGINAL operations (=zeros) в base ctor → init_seed_desires
    // Pass 2 использует safe WAIT seed → не ломает invariant.
    // Inherited_effective_ хранится отдельно для post-init warm-up.
    : EPIBTX(robots, end_time, operations),
      inherited_effective_(compute_effective_seed(robots, operations,
                                                   inherited_desires,
                                                   prev_loc, prev_ori)) {
}

EPIBTX_MICRO::EPIBTX_MICRO(World &robots, TimePoint end_time,
                           const std::vector<uint32_t> &operations,
                           const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                           const std::vector<std::vector<uint32_t>> &shared_robot_desires)
    : EPIBTX(robots, end_time, operations,
             shared_smart_dist_dp, shared_robot_desires) {
}

void EPIBTX_MICRO::try_apply_inherited() {
    if (inherited_effective_.size() != robots.size()) {
        return;
    }
    // Iterate в priority order (как solve()).
    for (const uint32_t r: order) {
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        const uint32_t inh = inherited_effective_[r];
        if (inh == desires[r]) {
            continue;// already at inherited
        }
        if (inh >= get_operations().size()) {
            continue;
        }
        // Validate primitive_lock (для in-progress agents must match).
        if (!primitive_lock_allows(robots[r], inh)) {
            continue;
        }
        // Try switch desires[r] = inh. Conservative: accept only если score
        // СТРОГО улучшается (> threshold). Это фильтрует neutral moves
        // с side effects на long-term throughput (maze regression).
        const uint32_t old_desired = desires[r];
        const double old_score_local = cur_score;
        remove_path(r);
        desires[r] = inh;
        const uint32_t to_r = get_used(r);
        if (to_r == static_cast<uint32_t>(-1)) {
            add_path(r);
            // Loose acceptance: score не должен ухудшиться (consider-style).
            // Empirically v2 loose (>=) дал best total +6%, v2 strict (>+0.01)
            // +4%, v3 strict (>+1.0) -4%. Loose wins.
            //
            // Maze maps регрессируют сильно (-46% maze-B) при любом
            // threshold — score не perfectly correlates с maze throughput.
            // Большие maps (rand) выигрывают сильнее → net positive.
            if (cur_score >= old_score_local - 1e-6) {
                continue;// accept
            }
            // not strictly better — revert.
            remove_path(r);
        }
        // Conflict or not strictly better — revert.
        desires[r] = old_desired;
        add_path(r);
    }
}

void EPIBTX_MICRO::clone_state_from(const EPIBTX_MICRO &source) {
    // Импортируем все поля состояния (кроме robots — они per-thread).
    // smart_dist_dp + robot_desires тоже копируем — возможно были изменены
    // (на самом деле они read-only в solve(), но безопаснее копировать).
    desires = source.desires;
    used_pos = source.used_pos;
    used_edge = source.used_edge;
    cur_score = source.cur_score;
    old_score = source.old_score;
    skipped_init_ = source.skipped_init_;
    visited = source.visited;
    visited_num = source.visited_num;
    curr_visited = source.curr_visited;
    visited_counter = source.visited_counter;
    order = source.order;
    robot_power = source.robot_power;
    objective_power = source.objective_power;
    inheritance_priority = source.inheritance_priority;
    inherited_effective_ = source.inherited_effective_;
    // smart_dist_dp + robot_desires остаются (shared init сделал copy в ctor).
}

} // namespace straple
