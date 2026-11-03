#pragma once

#include <Objects/Basic/randomizer.hpp>
#include <Planner/epibt.hpp>

// Enhanced Priority Inheritance with BackTracking + Large Neighborhood Search
class EPIBT_LNS : public EPIBT {

    struct ParallelPlannerSnapshot {
        double cur_score = 0;
        uint32_t epibt_step = 0;
        uint32_t available_operation_depth = 0;
        uint32_t visited_counter = 1;
        double old_score = 0;
        double temp = 1;
        uint32_t lns_step = 0;
        std::vector<uint32_t> desires;
        std::vector<uint32_t> visited;
        std::vector<uint32_t> order;
        std::vector<double> robot_power;
        std::vector<std::vector<int64_t>> smart_dist_dp;
        std::vector<std::vector<uint32_t>> robot_desires;
        std::vector<std::array<uint32_t, DEPTH>> used_edge;
        std::vector<std::array<uint32_t, DEPTH>> used_pos;
    };

    double old_score = 0;

    double temp = 1;

    uint32_t lns_step = 0;

    Randomizer rnd;

    bool consider();

    RetType try_build(uint32_t r, uint32_t &counter);

    void try_build(uint32_t r);

    [[nodiscard]] ParallelPlannerSnapshot capture_snapshot();

    void restore_snapshot(const ParallelPlannerSnapshot &snapshot);

public:
    EPIBT_LNS(const std::vector<Robot> &robots, TimePoint end_time);

    void solve(uint64_t seed);

    void parallel_solve(uint64_t seed, bool include_serial_candidate = true);

    [[nodiscard]] uint32_t get_lns_steps() const;
};
