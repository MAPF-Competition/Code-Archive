#pragma once

#include <set>
#include <utility>

#include "combined_track_planner_internal.hpp"

namespace CombinedTrackPlanner {
namespace FacadeSupport {

int count_initial_active_agents(const SharedEnvironment& env);
std::vector<PlannerFrontierCandidate> collect_active_frontier(const SharedEnvironment& env);
std::vector<PlannerFrontierCandidate> collect_active_frontier(
    const SharedEnvironment& env,
    const std::vector<State>& states);
bool is_generic_open_family_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env);
bool is_sparse_open_map(const SharedEnvironment& env);
bool arena_guided_batch_cache_enabled();
bool try_plan_local_cluster_terminal_controller(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal);
bool try_plan_windowed_subset_repair(
    SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal);
bool should_use_open_structured_shadow_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal);
OpenStructuredRepairShapeSummary analyze_open_structured_repair_shape(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& base_proposal);
OpenStructuredRolloutShadowSummary evaluate_open_structured_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& repair_proposal);
OpenStructuredRolloutShadowSummary evaluate_epibt_macro_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& macro_proposal);
int planner_remaining_budget_ms(
    const SharedEnvironment& env,
    int planner_time_limit_ms);
bool try_plan_windowed_primary_subset_repair(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal,
    bool* attempted = nullptr);
bool epibt_macro_diagnostics_enabled();
int epibt_macro_diagnostics_max_depth();
bool is_epibt_macro_primary_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env);
PrimaryPlannerFrame make_primary_planner_frame(
    const SharedEnvironment& env,
    int min_plan_steps);
void record_primary_pipeline_build_result(
    PrimaryPlannerFrame& frame,
    bool build_succeeded);
void record_epibt_macro_diagnostic(
    const SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result);
bool is_epibt_macro_diagnostic_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env);
bool should_admit_city_strict_short_horizon_local_cluster(
    int frontier_size,
    const LocalFocusClusterSummary& summary);
bool is_step0_contested_only_selector_candidate(
    const ShortHorizonSubsetContext& context,
    std::size_t candidate_index);
bool should_admit_city_strict_contested_pair_selector(
    const ShortHorizonSubsetContext& context);
Step0FrontierStats analyze_step0_frontier(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts);
State rollout_next_state_simple(
    const State& state,
    Action action,
    const SharedEnvironment& env);
bool try_resolve_action_for_next_location(
    const State& prev_state,
    int next_location,
    const SharedEnvironment& env,
    Action& action);
Action base_window_action_for_step(
    const ExternalPlannerProposal& base_proposal,
    int agent_id,
    int step);
double blocked_forward_penalty_weight(int step, int horizon);
bool uses_weighted_blocked_forward_penalty(const ExternalPlannerPolicy& policy);
double raw_blocked_cluster_tier_multiplier(int cluster_size);
double raw_blocked_forward_ratio_cap(
    const ExternalPlannerPolicy& policy,
    double mean_blocked_cluster_size);
DetourChoice try_find_generic_open_detour(
    const State& prev_state,
    int goal_location,
    int requested_next_location,
    const SharedEnvironment& env,
    bool sparse_mode,
    int frontier_conflict_size,
    const std::unordered_map<int, int>& next_request_counts,
    const std::set<int>& reserved_locations,
    const std::set<std::pair<int, int>>& accepted_edges);
double sparse_actionful_ratio_floor(const ExternalPlannerPolicy& policy);
double sparse_step0_early_actionful_floor();
double sparse_step0_early_acceptance_floor();
std::string low_actionful_reason_for_step0(const Step0FrontierStats& stats);
void set_primary_planner_lane(
    ExternalPlannerProposal& proposal,
    PrimaryPlannerLane lane);
void snapshot_short_horizon_subset_context(
    ShortHorizonSubsetContext& context,
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts,
    const ExternalPlannerProposal& base_proposal,
    int step);
void finalize_short_horizon_subset_context(
    ShortHorizonSubsetContext& context,
    const ExternalPlannerProposal& base_proposal);
void record_short_horizon_subset_primary_selector_diagnostics(
    const ShortHorizonSubsetContext& context,
    int selector_pair_plus_one_selected_count,
    int selector_contested_pair_selected_count);
void record_sparse_step0_shadow_probe(
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env);
bool should_choose_repair_candidate_over_local_cluster(
    const ExternalPlannerProposal& repair_candidate,
    const ExternalPlannerProposal& local_cluster);
bool should_choose_city_subset_primary_over_local_cluster(
    const ExternalPlannerProposal& subset_primary,
    const ExternalPlannerProposal& local_cluster);
void mark_city_subset_primary_lost_to_local_cluster_arbitration();
void emit_city_strict_subset_primary_arbitration_trace(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& subset_primary,
    const ExternalPlannerProposal& local_cluster,
    const char* winner);
void copy_city_strict_builder_bridge_to_proposal(
    ExternalPlannerProposal& proposal,
    const ExternalFacadeBuildResult& build_result,
    bool build_succeeded,
    const CitySubsetPrimarySelection& selector_preview,
    const std::string& selector_skip_reason);
void emit_city_strict_builder_bridge_trace(
    const SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result,
    bool build_succeeded,
    const CitySubsetPrimarySelection& selector_preview,
    const std::string& selector_skip_reason);
void record_destroy_repair_shadow_probe(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal);
bool should_commit_goal_close_bypass(const ExternalPlannerProposal& proposal);
GoalCloseTerminalDecision choose_goal_close_terminal_decision(
    const ExternalPlannerProposal& proposal);
bool should_probe_blocked_forward_shadow(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& proposal);
void record_blocked_forward_shadow_probe(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal);
bool should_commit_open_blocked_bypass(
    const ExternalPlannerProposal& proposal,
    const SharedEnvironment& env);
bool should_commit_sparse_step0_bypass(
    const ExternalPlannerProposal& proposal,
    const SharedEnvironment& env);
bool should_commit_dense_structured_shadow_window(
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& proposal);
int sanitize_invalid_forward_actions(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions);
int proposal_arbitration_windowed_primary_min_remaining_ms();
int proposal_arbitration_windowed_subset_min_remaining_ms();
int proposal_arbitration_local_cluster_min_remaining_ms();
bool should_skip_low_priority_arbitration_proposal_for_budget(
    const SharedEnvironment& env,
    int planner_time_limit_ms,
    int required_remaining_ms,
    int& remaining_ms);
ProposalArbitrationRolloutBaseCache make_proposal_arbitration_rollout_base_cache(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal);
ProposalArbitrationCandidate make_budget_skipped_arbitration_candidate(
    const ExternalPlannerProposal& base_proposal,
    const std::string& source,
    int remaining_ms,
    int required_ms,
    const std::string& reason);
ProposalArbitrationCandidate make_proposal_arbitration_candidate(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& proposal,
    const std::string& source,
    bool is_base_window,
    const ProposalArbitrationRolloutBaseCache* base_cache = nullptr);
bool proposal_arbitration_candidate_better(
    const ProposalArbitrationCandidate& lhs,
    const ProposalArbitrationCandidate& rhs);
void emit_proposal_arbitration_trace(
    const SharedEnvironment& env,
    const std::vector<ProposalArbitrationCandidate>& candidates,
    const std::string& selected_source);
bool try_plan_epibt_macro_primary(
    SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result,
    const ExternalPlannerProposal& evaluated_base_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal);
void record_short_horizon_subset_primary_attempt(
    const std::string& profile,
    bool committed,
    const std::string& reason,
    int frontier_size,
    int subset_size,
    int horizon,
    int base_accepted_forward,
    int final_accepted_forward,
    int base_blocked_forward,
    int final_blocked_forward,
    int base_actionful_slots,
    int final_actionful_slots,
    int changed_agents,
    int changed_slots,
    int solved_clusters,
    const LocalFocusClusterSummary& summary);
std::pair<int, int> count_short_horizon_subset_primary_deltas(
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& proposal,
    const std::unordered_set<int>& selected_agent_ids,
    int horizon);
std::vector<std::vector<LocalClusterAgent>> build_selected_local_clusters(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_set<int>& selected_agent_ids,
    const std::unordered_set<int>& dependency_target_agent_ids,
    int step,
    const ExternalPlannerProposal& base_proposal,
    std::unordered_set<int>* expanded_agent_ids);
bool solve_local_cluster_joint_step(
    const std::vector<LocalClusterAgent>& cluster,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    bool sparse_mode,
    const std::unordered_map<int, int>& next_request_counts,
    const std::set<int>& external_reserved_locations,
    const std::set<std::pair<int, int>>& external_accepted_edges,
    std::unordered_map<int, LocalActionOption>& chosen_options,
    const LocalClusterShadowEvaluation* global_base_objective_baseline = nullptr,
    int max_cluster_size = 4,
    int option_limit = 5);
std::vector<std::vector<int>> collect_short_horizon_subset_primary_executor_pair_plus_one_clusters(
    const std::vector<std::vector<LocalClusterAgent>>& clusters,
    const std::unordered_set<int>& dependency_target_agent_ids);
void record_short_horizon_subset_primary_executor_diagnostics(
    int executor_pair_plus_one_expanded_count);
void emit_short_horizon_subset_primary_trace(
    const SharedEnvironment& env,
    const ShortHorizonSubsetContext& context,
    const CitySubsetPrimarySelection& selection,
    const std::vector<std::vector<int>>& executor_pair_plus_one_clusters,
    bool force_trace = false,
    const std::string& trigger = "auto");

}  // namespace FacadeSupport
}  // namespace CombinedTrackPlanner
