#pragma once

#include <environment/robot.hpp>
#include <planner/epibt/operations.hpp>
#include <utils/time.hpp>
#include <cstdint>

namespace straple {

// Enhanced Priority Inheritance with BackTracking
class EPIBT {
protected:
    Robots& robots;

    TimePoint end_time;

    double cur_score = 0;

    double old_score = 0;

    uint32_t visited_counter = 1;

    uint32_t recursion_counter = 0;

    uint32_t inheritance_priority = 0;

    std::vector<uint32_t> desires;

    std::vector<uint32_t> curr_visited;

    std::vector<uint32_t> visited;

    std::vector<uint32_t> visited_num;

    std::vector<uint32_t> order;

    std::vector<double> robot_power;

    // smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired)
    std::vector<std::vector<int64_t>> smart_dist_dp;

    // robot_desires[r] = { desired }
    std::vector<std::vector<uint32_t>> robot_desires;

    // used_edge[edge][depth] = robot id (depth = straple::get_config().planner.epibt.depth)
    std::vector<std::vector<uint32_t>> used_edge;

    // used_pos[pos][depth] = robot id (depth = straple::get_config().planner.epibt.depth)
    std::vector<std::vector<uint32_t>> used_pos;

    uint64_t op_considered_run_ = 0;
    uint64_t op_accepted_run_ = 0;
    uint64_t op_multi_conflict_skip_run_ = 0;

    [[nodiscard]] bool validate_path(uint32_t r, uint32_t desired) const;

    [[nodiscard]] uint32_t get_used(uint32_t r) const;

    [[nodiscard]] int64_t get_smart_dist_IMPL(uint32_t r, uint32_t desired) const;

    [[nodiscard]] int64_t get_smart_dist(uint32_t r, uint32_t desired) const;

    void update_score(uint32_t r, uint32_t desired, int sign);

    void add_path(uint32_t r);

    void remove_path(uint32_t r);

    enum class RetType {
        FAILED,
        ACCEPTED,// success + accepted
        REJECTED,// success + not accepted
    };

    RetType build_impl(uint32_t r);

    void build(uint32_t r);

public:
    EPIBT(Robots& robots, TimePoint end_time, const std::vector<uint32_t> &operations);

    void solve();

    [[nodiscard]] double get_score() const;

    [[nodiscard]] std::vector<uint32_t> get_desires() const;

    [[nodiscard]] std::vector<ActionType> get_actions() const;

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;

    // Диагностика солвера за окно (накапливаются в solve(); plain-счётчики, всегда
    // считаются). Поднимаются в metrics.planner.epibt.* через fill_family_diag.
    [[nodiscard]] uint64_t get_op_considered() const { return op_considered_run_; }
    [[nodiscard]] uint64_t get_op_accepted() const { return op_accepted_run_; }
};

} // namespace straple
