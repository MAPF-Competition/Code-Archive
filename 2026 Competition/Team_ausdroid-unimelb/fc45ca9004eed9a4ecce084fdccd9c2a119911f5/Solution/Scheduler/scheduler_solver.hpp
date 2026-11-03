#pragma once

#include <SharedEnv.h>

#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

struct SchedulerSolver {
    double cur_score = 0;
    std::vector<int> desires;
    std::unordered_map<int, int> task_to_robot;
    std::vector<int> free_robots;
    std::vector<int> free_tasks;
    std::vector<std::vector<std::pair<int, int>>> dp;
    std::vector<int> timestep_updated;
    SharedEnvironment *env = nullptr;

    SchedulerSolver() = default;
    explicit SchedulerSolver(SharedEnvironment *env);

    void update();
    void rebuild_dp(int r);
    void triv_solve(TimePoint end_time);
    void solve(TimePoint end_time);
    [[nodiscard]] std::vector<int> get_schedule(TimePoint end_time) const;
    [[nodiscard]] double get_score() const;

private:
    [[nodiscard]] int get_dist(int r, int t) const;
};