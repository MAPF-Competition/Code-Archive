#pragma once

#include "SchedulerUtils.h"
#include "SharedEnv.h"
#include "Tasks.h"

#include <chrono>
#include <unordered_map>
#include <vector>

class TaskScheduler
{
public:
    SharedEnvironment* env;

    explicit TaskScheduler(SharedEnvironment* env): env(env), owns_env(false) {}
    TaskScheduler(): env(new SharedEnvironment()), owns_env(true) {}
    virtual ~TaskScheduler() { if (owns_env) delete env; }

    virtual void initialize(int preprocess_time_limit);
    virtual void plan(int time_limit, std::vector<int>& proposed_schedule);

private:
    using TimePoint = std::chrono::steady_clock::time_point;

    SchedulerUtils::SchedulerMapAnalysis analysis;
    SchedulerUtils::SchedulerRuntimeConfig config;
    std::unordered_map<uint64_t, SchedulerUtils::TaskPatternInfo> task_info_cache;
    bool initialized = false;
    bool owns_env = false;

    void configure_runtime();
    const SchedulerUtils::TaskPatternInfo& get_task_info(const Task& task);
    bool use_static_mode() const;
    void build_online_context(SchedulerUtils::OnlineTaskContext& context,
                              std::vector<SchedulerUtils::AgentAssignmentState>& flexible_agents);
    void build_online_context_static(SchedulerUtils::OnlineTaskContext& context,
                                     std::vector<int>& free_agents);
    double estimate_task_age_bonus(const Task& task) const;
    void build_candidates_for_agent(
        const SchedulerUtils::AgentAssignmentState& agent_ctx,
        const SchedulerUtils::OnlineTaskContext& context,
        std::vector<SchedulerUtils::CandidateTask>& candidates,
        const TimePoint& deadline,
        bool allow_exact_refine) const;
    void build_candidates_for_agent_static(
        int agent_id,
        const SchedulerUtils::OnlineTaskContext& context,
        std::vector<SchedulerUtils::CandidateTask>& candidates,
        const TimePoint& deadline,
        bool allow_exact_refine) const;
    double dynamic_penalty(
        const SchedulerUtils::CandidateTask& candidate,
        const SchedulerUtils::OnlineTaskContext& context,
        const std::vector<int>& projected_tile_assignments,
        const std::unordered_map<int, int>& projected_location_assignments) const;
    int bucket_assignment_cap(
        const SchedulerUtils::LocationBucket& bucket,
        const SchedulerUtils::OnlineTaskContext& context) const;
    int compute_scheduler_budget_ms(
        int total_time_limit,
        int num_free_agents,
        int num_free_tasks) const;
    double switching_penalty(const SchedulerUtils::AgentAssignmentState& agent_ctx,
                             int task_id,
                             const SchedulerUtils::TaskPatternInfo& info) const;
    double static_cost_for_task(const SchedulerUtils::AgentAssignmentState& agent_ctx,
                                const SchedulerUtils::CandidateTask& candidate,
                                const Task& task,
                                const SchedulerUtils::TaskPatternInfo& info) const;
    void plan_static(int time_limit, std::vector<int>& proposed_schedule);
};
