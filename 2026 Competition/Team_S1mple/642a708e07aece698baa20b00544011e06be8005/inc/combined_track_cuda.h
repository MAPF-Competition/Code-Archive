#pragma once

#include "SharedEnv.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace CombinedTrackCuda {

struct SearchConfig
{
    int num_agents = 0;
    int horizon = 0;
    int map_cells = 0;
};

struct SchedulerFrontierScores
{
    std::size_t num_agents = 0;
    std::size_t num_tasks = 0;
    std::vector<int> lower_bounds;
};

struct SchedulerTargetCosts
{
    std::size_t num_agents = 0;
    std::size_t num_targets = 0;
    std::vector<int> costs;
};

struct PlannerGoalScores
{
    std::size_t num_agents = 0;
    std::vector<int> lower_bounds;
};

struct PlannerPathBatch
{
    std::size_t num_agents = 0;
    std::size_t num_goals = 0;
    std::vector<int> exact_distances;
    std::vector<int> next_locations;
};

struct FinalLegRepairProposalScores
{
    std::size_t num_candidates = 0;
    std::size_t num_proposals = 0;
    std::vector<int> scores;
    std::vector<int> distance_deltas;
};

struct RelaxDiagnostics
{
    std::int64_t fused_chunks = 0;
    std::int64_t fallback_chunks = 0;
    std::int64_t fused_kernel_launches = 0;
    std::int64_t fallback_kernel_launches = 0;
    std::int64_t fused_target_batch_hits = 0;
    std::int64_t fused_target_batch_sum = 0;
    std::int64_t fused_target_batch_max = 0;
};

bool runtime_available();
void initialize_runtime(const SharedEnvironment& env);
SchedulerTargetCosts batch_plan_scheduler_targets_guided(
    const SharedEnvironment& env,
    const std::vector<int>& agent_locations,
    const std::vector<int>& target_locations);
SchedulerFrontierScores batch_score_scheduler_frontier(
    const std::vector<int>& agent_to_target_costs,
    std::size_t num_agents,
    std::size_t num_targets,
    const std::vector<int>& task_first_target_index,
    const std::vector<int>& task_suffix_costs);
PlannerGoalScores batch_score_planner_goals(
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    int cols);
PlannerPathBatch batch_plan_static_paths(
    const SharedEnvironment& env,
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices);
PlannerPathBatch batch_plan_guided_paths(
    const SharedEnvironment& env,
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices);
FinalLegRepairProposalScores batch_score_final_leg_repair_proposals(
    const SharedEnvironment& env,
    const std::vector<int>& current_locations,
    const std::vector<int>& target_locations,
    const std::vector<int>& proposal_next_locations,
    const std::vector<int>& proposal_candidate_indices,
    int local_window_radius);
bool get_cached_guided_path_batch(
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices,
    PlannerPathBatch& batch);
RelaxDiagnostics take_relax_diagnostics_delta();
void score_planner_frontier(const SharedEnvironment& env, int time_limit, int min_plan_steps);
void score_executor_frontier(const SharedEnvironment& env, int window_size);

} // namespace CombinedTrackCuda
