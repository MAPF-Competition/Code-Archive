#pragma once

#include <Objects/Basic/time.hpp>
#include <Objects/Environment/operations.hpp>
#include <Objects/Environment/robot_handler.hpp>

// Enhanced Priority Inheritance with BackTracking
class EPIBT {
protected:
    TimePoint end_time;

    double cur_score = 0;

    uint32_t epibt_step = 0;

    uint32_t available_operation_depth = 0;

    uint32_t visited_counter = 1;

    const std::vector<Robot> &robots;

    std::vector<uint32_t> desires;

    std::vector<uint32_t> visited;

    std::vector<uint32_t> order;

    std::vector<double> robot_power;

    std::vector<uint32_t> blocker_hits;

    // smart_dist_dp[r][desired] = get_smart_dist_IMPL(r, desired)
    std::vector<std::vector<int64_t>> smart_dist_dp;

    // robot_desires[r] = { desired }
    std::vector<std::vector<uint32_t>> robot_desires;

    // used_edge[edge][depth] = robot id
    std::vector<std::array<uint32_t, DEPTH>> used_edge;

    // used_pos[pos][depth] = robot id
    std::vector<std::array<uint32_t, DEPTH>> used_pos;

    [[nodiscard]] bool validate_path(uint32_t r, uint32_t desired) const;

    [[nodiscard]] uint32_t get_used(uint32_t r) const;

    [[nodiscard]] int64_t get_smart_dist_IMPL(uint32_t r, uint32_t desired) const;

    [[nodiscard]] int64_t get_smart_dist(uint32_t r, uint32_t desired) const;

    void update_score(uint32_t r, uint32_t desired, int sign);

    void add_path(uint32_t r);

    void remove_path(uint32_t r);

    [[nodiscard]] bool try_push_aside(uint32_t blocker, uint32_t old_desired);

    void load_persistent_blocker_hits();

    enum class RetType {
        FAILED,
        ACCEPTED,// success + accepted
        REJECTED,// success + not accepted
    };

    RetType build(uint32_t r, uint32_t &counter);

    void build(uint32_t r);

public:
    EPIBT(const std::vector<Robot> &robots, TimePoint end_time);

    void solve();

    [[nodiscard]] double get_score() const;

    [[nodiscard]] std::vector<Action> get_actions() const;

    [[nodiscard]] std::vector<std::vector<Action>> get_action_plans(uint32_t horizon) const;

    [[nodiscard]] uint32_t get_epibt_steps() const;

    void sync_persistent_blocker_hits() const;
};
