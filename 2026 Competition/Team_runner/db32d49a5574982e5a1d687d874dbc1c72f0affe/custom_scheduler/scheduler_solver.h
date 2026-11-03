#pragma once

#include <cstdint>
#include <utility>
#include <vector>

#include "SharedEnv.h"

namespace CustomScheduler {

struct AgentFeedbackSnapshot {
    double recent_stop_score = 0.0;
    double delay_score = 0.0;
    double prefix_pressure_score = 0.0;
    double blockage_proxy = 0.0;
    double instability_score = 0.0;
    uint32_t cooldown_ticks = 0;
};

struct ReassignmentGuardrailSnapshot {
    int incumbent_task_id = -1;
    uint32_t cooldown_ticks = 0;
    uint32_t reassignment_count = 0;
    uint32_t allowed_reassignment_count = 0;
    uint32_t blocked_by_margin_count = 0;
    uint32_t blocked_by_cooldown_count = 0;
    double last_required_gain = 0.0;
    double last_start_advantage = 0.0;
    double last_instability_bonus = 0.0;
    double last_recent_reassignment_penalty = 0.0;
};

struct SchedulerSolver {
    SchedulerSolver() = default;
    explicit SchedulerSolver(SharedEnvironment* env) : env(env) {}

    void update();
    void rebuild_dp(TimePoint end_time);
    void lazy_solve(TimePoint end_time);
    void lns_solve(TimePoint end_time);

    std::vector<int> get_schedule() const;
    uint64_t get_dist(uint32_t robot_id, uint32_t task_id) const;
    AgentFeedbackSnapshot get_feedback_snapshot(uint32_t robot_id) const;
    ReassignmentGuardrailSnapshot get_reassignment_guardrail_snapshot(uint32_t robot_id) const;
    const std::vector<AgentFeedbackSnapshot>& get_feedback_snapshots() const { return feedback_snapshots; }
    const std::vector<ReassignmentGuardrailSnapshot>& get_reassignment_guardrail_snapshots() const
    {
        return reassignment_guardrail_snapshots;
    }
    bool allows_reassignment(uint32_t robot_id, uint32_t task_id);

    const std::vector<uint32_t>& get_free_robots() const { return free_robots; }
    const std::vector<uint32_t>& get_free_tasks() const { return free_tasks; }

    SharedEnvironment* env = nullptr;

private:
    void rebuild_dp(uint32_t robot_id);
    void assign(uint32_t robot_id, uint32_t task_id);
    void unassign(uint32_t robot_id);
    uint64_t get_start_phase_ticks(uint32_t robot_id, uint32_t task_id) const;

    std::vector<int> desires;
    std::vector<int> task_to_robot;
    std::vector<std::vector<std::pair<uint64_t, uint32_t>>> dp;
    std::vector<uint32_t> free_robots;
    std::vector<uint32_t> free_tasks;
    std::vector<uint64_t> prefix_ticks;
    std::vector<uint64_t> task_metric;
    std::vector<int> task_target;
    std::vector<double> assignment_instability_basis;
    double round_min_assignment_instability = 0.0;
    std::vector<AgentFeedbackSnapshot> feedback_snapshots;
    std::vector<ReassignmentGuardrailSnapshot> reassignment_guardrail_snapshots;
    std::vector<uint32_t> reassignment_cooldown_ticks;
    std::vector<int> unopened_task_incumbents;
    std::vector<int> previous_unopened_task_incumbents;
    std::vector<uint64_t> unopened_task_incumbent_start_ticks;
    std::vector<State> previous_system_states;
    std::vector<uint64_t> previous_prefix_ticks;
    int last_system_timestep = -1;
};

} // namespace CustomScheduler
