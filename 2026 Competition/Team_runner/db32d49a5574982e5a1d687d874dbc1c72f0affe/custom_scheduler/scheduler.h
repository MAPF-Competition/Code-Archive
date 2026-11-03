#pragma once

#include <cstdint>
#include <vector>

#include "SharedEnv.h"
#include "settings.h"
#include "scheduler_solver.h"

namespace CustomScheduler {

enum class SchedulerBudgetMode {
    FAST_RETURN,
    REBUILD_ONLY,
    REBUILD_AND_LAZY,
};

enum class SchedulerBudgetReason {
    NONE,
    INSTABILITY,
    LOW_REMAINING_BUDGET,
    PLANNER_DEADLINE,
};

struct SchedulerBudgetSnapshot {
    bool policy_applied = false;
    SchedulerBudgetMode mode = SchedulerBudgetMode::FAST_RETURN;
    SchedulerBudgetReason reason = SchedulerBudgetReason::NONE;
    bool early_return = false;
    bool rebuild_ran = false;
    bool lazy_ran = false;
    bool lns_ran = false;
    int remaining_budget_ms = 0;
    double max_instability_score = 0.0;
    double max_prefix_pressure_score = 0.0;
    uint32_t active_guardrail_cooldowns = 0;
};

struct MyScheduler {
    MyScheduler() = default;
    explicit MyScheduler(SharedEnvironment* env);

    void initialize();
    void plan(TimePoint end_time, std::vector<int>& proposed_schedule);
    void solver_schedule(TimePoint end_time, std::vector<int>& proposed_schedule);
    void hungarian_schedule(TimePoint end_time, std::vector<int>& proposed_schedule);
    const SchedulerBudgetSnapshot& get_budget_snapshot() const { return budget_snapshot; }
    AblationMode get_current_ablation_mode() const { return get_ablation_mode(); }
    void record_budget_short_circuit(
        SchedulerBudgetMode mode,
        SchedulerBudgetReason reason,
        int remaining_budget_ms);

    SharedEnvironment* env = nullptr;
    SchedulerSolver solver;
    SchedulerBudgetSnapshot budget_snapshot;
};

} // namespace CustomScheduler
