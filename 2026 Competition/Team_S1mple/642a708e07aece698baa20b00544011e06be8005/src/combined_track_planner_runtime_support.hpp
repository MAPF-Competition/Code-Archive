#pragma once

#include <string>

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {

bool env_flag_enabled(const char* name, bool default_value);
bool env_override_int(const char* name, int& value);
bool env_override_double(const char* name, double& value);
std::string env_override_string(const char* name);
bool env_scoped_flag_enabled(
    const SharedEnvironment& env,
    const std::string& suffix,
    bool default_value);
bool env_scoped_override_int(
    const SharedEnvironment& env,
    const std::string& suffix,
    int& value);
std::string normalize_map_name(const SharedEnvironment& env);
double map_obstacle_ratio(const SharedEnvironment& env);
bool is_low_risk_open_candidate(
    const std::string& map_name,
    int map_cells,
    int initial_active_agents,
    double obstacle_ratio,
    double active_agent_density);
bool is_sparse_open_candidate(
    const std::string& map_name,
    int map_cells,
    int initial_active_agents,
    double obstacle_ratio,
    double active_agent_density);
bool external_planner_enabled();
bool external_planner_enabled(const SharedEnvironment& env);
bool planner_benchmark_diag_enabled();
bool planner_frontier_score_enabled();
int arbitration_rollout_apply_steps();
int arbitration_rollout_admission_steps();
bool arbitration_actionful_preserved_or_supported_by_accepted_yield(
    int reference_actionful,
    int repair_actionful,
    int accepted_forward_gain);
bool arbitration_proposal_metrics_no_regression_with_gain(
    const ExternalPlannerProposal& candidate,
    const ExternalPlannerProposal& current);
int arbitration_secondary_low_quality_min_combined_accepted_gain();
int arbitration_secondary_low_quality_min_combined_blocked_reduction();
bool arena_cheap_mode_enabled();
bool arena_episode_cooldown_enabled();
void planner_debug_marker(const char* stage);
bool room_windowed_primary_subset_repair_enabled(const SharedEnvironment& env);
bool city_default_planner_flow_budget_cap_enabled(const SharedEnvironment& env);
int city_default_planner_flow_budget_cap_ms(const SharedEnvironment& env);
int default_planner_limit_for_flow_budget_cap(
    const SharedEnvironment& env,
    int limit,
    int min_plan_steps,
    int flow_budget_cap_ms);
void prewarm_planner_heuristics(
    SharedEnvironment& env,
    int time_limit,
    int min_plan_steps);
int sanitize_default_pipeline_actions(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions);

}  // namespace CombinedTrackPlanner
