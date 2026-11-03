#pragma once

#include <environment/robot.hpp>
#include <planner/epibt/operations.hpp>
#include <utils/time.hpp>

#include <cstdint>
#include <limits>


namespace straple {

class TICK_DIJKSTRA {
public:
    static constexpr uint32_t kPrimitiveFree = 0;
    static constexpr uint32_t kPrimitiveF = 1;
    static constexpr uint32_t kPrimitiveRCW = 2;
    static constexpr uint32_t kPrimitiveRCCW = 3;

    static constexpr uint32_t kNoOwner = static_cast<uint32_t>(-1);

    // Public Step type для persistent state в namespace (Idea 9).
    struct Step {
        uint32_t action;
        uint32_t tick;
        uint32_t node_after;
        uint8_t primitive;
        uint8_t progress;
    };

    TICK_DIJKSTRA(Robots &new_robots, TimePoint end_time, const std::vector<uint32_t> &seed);

    void solve();

    [[nodiscard]] std::vector<std::vector<ActionType>> get_action_horizon() const;

    [[nodiscard]] std::vector<ActionType> get_actions() const;

    [[nodiscard]] double get_score() const { return cur_score_; }

    // Side-channel: устанавливается из executor_dispatch перед solve() для
    // tick-gap detection в inheritance механизме. -1 = unknown (cold).
    static void set_sim_tick(int64_t tick);

protected:

    Robots &robots_;
    TimePoint end_time_;

    uint32_t n_;
    uint32_t action_cost_;
    uint32_t tick_depth_;
    uint32_t time_slots_;
    uint32_t max_visits_per_solve_ = 50;
    uint32_t max_expansions_ = 1000;
    // Priority оригинального r у которого начался chain push (set в solve()).
    // can_displace проверяет priority(k) > inheritance_priority_ — это
    // позволяет глубокие chain pushes (как EPIBTX::build).
    uint32_t inheritance_priority_ = 0;

    std::vector<uint32_t> order_;
    std::vector<double> robot_power_;
    std::vector<uint32_t> visit_count_;
    std::vector<bool> in_chain_;
    std::vector<bool> skipped_init_;
    std::vector<bool> planned_;
    std::vector<uint32_t> targets_;

    std::vector<std::vector<uint32_t>> used_pos_;
    std::vector<std::vector<uint32_t>> used_edge_;
    // S1: owner_initial_[cell] = r для FREE-not-planned агентов r (Pass-2).
    // Cell-level marker (для всех t∈[0,T_max)). Заменяет Pass-2 placeholder
    // path-records. accumulate_pos/range применяют этот marker когда
    // used_pos_[cell][t] == kNoOwner.
    std::vector<uint32_t> owner_initial_;

    std::vector<std::vector<Step>> paths_;
    std::vector<uint32_t> first_action_;

    double cur_score_ = 0.0;

    void init_order();
    void init_targets();
    void init_state();

    uint32_t infer_action_cost() const;

    [[nodiscard]] uint32_t node_cell(uint32_t node) const;

    [[nodiscard]] uint32_t hm_dist(uint32_t node, uint32_t target) const;

    bool try_plan_agent(uint32_t r);

    void add_path(uint32_t r, const std::vector<Step> &path);
    void remove_path(uint32_t r);

    [[nodiscard]] uint32_t reservation_owner_pos(uint32_t pos, uint32_t tick) const;
    [[nodiscard]] uint32_t reservation_owner_edge(uint32_t edge, uint32_t tick) const;

    [[nodiscard]] bool can_displace(uint32_t r, uint32_t k) const;

    void pad_path_to_horizon(std::vector<Step> &path, uint32_t start_node) const;
};

} // namespace straple
