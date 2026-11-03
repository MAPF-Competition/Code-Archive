#include <planner/epibtx_tick/epibtx_tick_micro.hpp>

#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>


namespace straple {

std::vector<uint32_t> EPIBTX_TICK_MICRO::compute_effective_seed(
        const Robots &robots,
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
        if (!primitive_lock_allows(robots[r], inh)) {
            continue;
        }
        const auto &poses_path = oneshot_poses_path(robots[r].node, inh);
        if (poses_path.empty() || poses_path[0] == 0) {
            continue;
        }
        effective_seed[r] = inh;
    }
    return effective_seed;
}

EPIBTX_TICK_MICRO::EPIBTX_TICK_MICRO(Robots &robots, TimePoint end_time,
                                     const std::vector<uint32_t> &operations)
    : EPIBTX_TICK(robots, end_time, operations) {
}

EPIBTX_TICK_MICRO::EPIBTX_TICK_MICRO(Robots &robots, TimePoint end_time,
                                     const std::vector<uint32_t> &operations,
                                     const std::vector<uint32_t> &inherited_desires,
                                     const std::vector<int> &prev_loc,
                                     const std::vector<int> &prev_ori)
    : EPIBTX_TICK(robots, end_time, operations),
      inherited_effective_(compute_effective_seed(robots, operations,
                                                   inherited_desires,
                                                   prev_loc, prev_ori)) {
}

EPIBTX_TICK_MICRO::EPIBTX_TICK_MICRO(Robots &robots, TimePoint end_time,
                                     const std::vector<uint32_t> &operations,
                                     const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                                     const std::vector<std::vector<uint32_t>> &shared_robot_desires)
    : EPIBTX_TICK(robots, end_time, operations,
                   shared_smart_dist_dp, shared_robot_desires) {
}

void EPIBTX_TICK_MICRO::try_apply_inherited() {
    if (inherited_effective_.size() != robots.size()) {
        return;
    }
    for (const uint32_t r : order) {
        if (r < skipped_init_.size() && skipped_init_[r]) {
            continue;
        }
        const uint32_t inh = inherited_effective_[r];
        if (inh == desires[r]) {
            continue;
        }
        if (inh >= get_operations().size()) {
            continue;
        }
        if (!primitive_lock_allows(robots[r], inh)) {
            continue;
        }
        const uint32_t old_desired = desires[r];
        const double old_score_local = cur_score;
        remove_path(r);
        desires[r] = inh;
        const uint32_t to_r = get_used(r);
        if (to_r == static_cast<uint32_t>(-1)) {
            add_path(r);
            if (cur_score >= old_score_local - 1e-6) {
                continue;
            }
            remove_path(r);
        }
        desires[r] = old_desired;
        add_path(r);
    }
}

} // namespace straple
