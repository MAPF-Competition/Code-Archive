#include "combined_track_planner.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <climits>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <functional>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <queue>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "Entry.h"
#include "Profile.h"
#include "combined_track_cuda.h"
#include "combined_track_guidance.h"
#include "combined_track_iron_architecture.hpp"
#include "combined_track_planner_default_pipeline_entry.hpp"
#include "combined_track_planner_facade_support.hpp"
#include "combined_track_planner_internal.hpp"
#include "combined_track_planner_external_policy.hpp"
#include "combined_track_planner_primary_pipeline_entry.hpp"
#include "combined_track_planner_scoped_env.hpp"
#include "combined_track_profile.h"
#include "const.h"
#include "heuristics.h"
#include "pibt.h"
#include "planner.h"
#include "utils.h"

namespace CombinedTrackPlanner {

ExternalPlannerDiagnostics external_planner_diagnostics_accumulator;
int current_planner_cycle_value = 0;
int next_planner_cycle_value = 0;
int arena_external_facade_cooldown_remaining = 0;
HugeInstanceProfile active_huge_instance_profile = HugeInstanceProfile::generic;
bool last_huge_instance_bounded_quality_rejected = false;
std::vector<LargeInstanceYieldConversionProbe> large_instance_yield_conversion_probes;
std::unordered_map<int, LargeInstanceRequesterCorridor> large_instance_requester_corridors;
std::unordered_map<int, LargeInstanceOptimisticTaskFrontier>
    large_instance_optimistic_task_frontiers;
std::unordered_map<int, LargeInstanceOpenedFrontierWait>
    large_instance_opened_frontier_waits;
std::unordered_map<int, LargeInstanceOpenedWaitGuidedFollow>
    large_instance_opened_wait_guided_follows;
std::unordered_map<std::uint64_t, int>
    large_instance_opened_wait_guided_next_location_cache;
std::unordered_map<std::uint64_t, int> large_instance_exact_eta_cache;
int large_instance_exact_eta_cache_map_size = 0;
std::unordered_map<int, int> large_instance_last_task_indices;
int large_instance_last_any_task_event_timestep = -1;
bool large_instance_task_progress_observer_initialized = false;
int huge_instance_planner_active_cap_override = -1;
int huge_instance_planner_horizon_cap_override = -1;
int huge_instance_planner_final_close_filter_distance_override = -1;
int huge_instance_planner_final_close_filter_neighbor_radius_override = 0;
int huge_instance_planner_final_close_filter_max_kept_override = 0;
int huge_instance_planner_final_close_filter_dependency_depth_override = 0;
int huge_instance_planner_final_close_priority_first_override = 0;
int huge_instance_planner_final_close_require_blocked_override = 0;

struct IronBoundedConditionalExtensionCooldownState
{
    int cooldown_remaining = 0;
    int last_checked_timestep = -1;
    int used_calls = 0;
};

struct IronFinalLegLaneIntent
{
    int task_id = -1;
    int target_location = -1;
    int desired_orientation = -1;
    int last_seen_timestep = -1;
    int stable_ticks = 0;
};

std::unordered_map<const SharedEnvironment*,
                   IronBoundedConditionalExtensionCooldownState>
    iron_bounded_conditional_extension_cooldowns;
std::unordered_map<const SharedEnvironment*,
                   std::vector<IronFinalLegLaneIntent>>
    iron_final_leg_lane_intents;
std::unordered_map<const SharedEnvironment*,
                   std::vector<IronFinalLegLaneIntent>>
    iron_final_leg_stable_route_slot_intents;
std::unordered_map<const SharedEnvironment*,
                   std::vector<IronFinalLegLaneIntent>>
    iron_final_leg_lane_owner_queue_intents;
std::unordered_map<const SharedEnvironment*,
                   std::vector<IronFinalLegLaneIntent>>
    iron_final_leg_short_segment_intents;

bool should_use_open_structured_shadow_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal);
bool try_plan_windowed_subset_repair_impl(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal,
    const std::string& profile_suffix,
    PrimaryPlannerLane lane,
    bool record_sparse_diagnostics,
    const ExternalPlannerProposal* action_reference_proposal);
bool should_try_windowed_primary_subset_repair(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal);
OpenStructuredRepairShapeSummary analyze_open_structured_repair_shape(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& base_proposal);
std::vector<State> rollout_proposal_prefix_for_shadow(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& proposal,
    int apply_steps);
OpenStructuredRolloutShadowMetrics project_downstream_frontier_shadow(
    const SharedEnvironment& env,
    const std::vector<State>& initial_states,
    int rollout_steps);
OpenStructuredRolloutShadowSummary evaluate_open_structured_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& repair_proposal);
OpenStructuredRolloutShadowSummary evaluate_epibt_macro_rollout_admission(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& macro_proposal);
bool should_skip_proposal_arbitration_rollout_pre_gate(
    const std::string& source,
    int immediate_accepted_gain,
    int immediate_blocked_reduction,
    int immediate_actionful_gain);
ProposalArbitrationRolloutBaseCache make_proposal_arbitration_rollout_base_cache(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal);
int planner_remaining_budget_ms(
    const SharedEnvironment& env,
    int planner_time_limit_ms);
bool should_skip_low_priority_arbitration_proposal_for_budget(
    const SharedEnvironment& env,
    int planner_time_limit_ms,
    int required_remaining_ms,
    int& remaining_ms);

namespace {

std::vector<PlannerFrontierCandidate> collect_active_frontier(
    const SharedEnvironment& env,
    const std::vector<State>& states);
State rollout_next_state_simple(
    const State& state,
    Action action,
    const SharedEnvironment& env);
bool try_resolve_action_for_next_location(
    const State& prev_state,
    int next_location,
    const SharedEnvironment& env,
    Action& action);
int large_instance_manhattan_distance(
    const SharedEnvironment& env,
    int lhs,
    int rhs);
Action base_window_action_for_step(
    const ExternalPlannerProposal& base_proposal,
    int agent_id,
    int step);
std::vector<std::vector<LocalClusterAgent>> build_local_focus_clusters(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts);
LocalFocusClusterSummary summarize_local_focus_clusters(
    const std::vector<std::vector<LocalClusterAgent>>& clusters);
WindowedSubsetFocusStats summarize_windowed_subset_focus(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const ExternalPlannerProposal& base_proposal,
    int step);
bool city_subset_blocker_neighbor_connected(
    const LocalClusterAgent& selected_agent,
    const LocalClusterAgent& candidate,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env);
CityStep0PairCandidateSummary analyze_city_step0_pair_candidates(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<std::vector<LocalClusterAgent>>& local_clusters,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env);
void record_epibt_macro_diagnostic(
    const SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result);
bool is_epibt_macro_open_map_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env);
bool is_epibt_macro_diagnostic_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env);
bool is_epibt_macro_primary_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env);
EpibtMacroBaseAdmissionSummary evaluate_epibt_macro_base_admission(
    const ExternalPlannerProposal& evaluated_base_proposal);
EpibtMacroPreRolloutAdmissionSummary evaluate_epibt_macro_pre_rollout_admission(
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& evaluated_base_proposal,
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& macro_proposal);
EpibtMacroSecondaryAdmissionSummary evaluate_epibt_macro_secondary_admission(
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& evaluated_base_proposal,
    const OpenStructuredRolloutShadowSummary& rollout_summary);
bool try_plan_epibt_macro_primary(
    SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result,
    const ExternalPlannerProposal& evaluated_base_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal);
bool env_flag_enabled(const char* name, bool default_value);
bool env_override_int(const char* name, int& value);
int huge_instance_bounded_planner_max_timestep(const SharedEnvironment& env);
HugeInstancePhasePolicy select_huge_instance_phase_policy(
    const SharedEnvironment& env);
bool huge_instance_warehouse_early_bounded_relaxed_phase(
    const SharedEnvironment& env);
int large_instance_manhattan_distance(
    const SharedEnvironment& env,
    int from_location,
    int target_location);

LargeInstanceTaskFrontierInfo large_instance_task_frontier_info(
    const SharedEnvironment& env,
    int agent_id,
    const State& state);

bool huge_instance_dynamic_fresh_handoff_budget_enabled(
    const SharedEnvironment& env);
int huge_instance_dynamic_fresh_handoff_budget(
    int active_cap,
    int critical_requesters,
    int opened_wait_requesters);
int large_instance_fresh_handoff_proposal_score(
    const LargeInstanceTaskFrontierInfo& info,
    int staged_nonwait);
int huge_instance_planner_active_cap(const SharedEnvironment& env);
int large_instance_agent_staged_nonwait_count(
    const SharedEnvironment& env,
    int agent_id,
    int early_exit_limit);

std::vector<PlannerFrontierCandidate> collect_active_frontier(const SharedEnvironment& env)
{
    if (env_flag_enabled(
            "LORR_HUGE_BOUNDED_SYSTEM_FRONTIER_STATE_ENABLE", false) &&
        env.system_states.size() == env.curr_states.size())
    {
        return collect_active_frontier(env, env.system_states);
    }
    return collect_active_frontier(env, env.curr_states);
}

std::vector<PlannerFrontierCandidate> collect_active_frontier(
    const SharedEnvironment& env,
    const std::vector<State>& states)
{
    std::vector<PlannerFrontierCandidate> frontier;
    frontier.reserve(env.num_of_agents);
    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    const HugeInstancePhasePolicy huge_phase_policy =
        select_huge_instance_phase_policy(env);
    int task_frontier_handoff_relaxed_until_timestep =
        huge_phase_policy.task_frontier_handoff_relaxed_until_timestep;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_UNTIL_TIMESTEP",
        task_frontier_handoff_relaxed_until_timestep);
    task_frontier_handoff_relaxed_until_timestep = std::max(
        0,
        std::min(2000, task_frontier_handoff_relaxed_until_timestep));
    const bool task_frontier_handoff_relaxed =
        huge_phase_policy.task_frontier_handoff_enabled_default &&
        observed_timestep <= task_frontier_handoff_relaxed_until_timestep;
    const bool task_frontier_handoff_enabled = env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_ENABLE",
        huge_phase_policy.task_frontier_handoff_enabled_default);
    int task_frontier_handoff_max_staged_nonwait = task_frontier_handoff_relaxed
                                                       ? huge_phase_policy
                                                             .task_frontier_handoff_relaxed_max_staged_nonwait
                                                       : huge_phase_policy
                                                             .task_frontier_handoff_steady_max_staged_nonwait;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_MAX_STAGED_NONWAIT",
        task_frontier_handoff_max_staged_nonwait);
    task_frontier_handoff_max_staged_nonwait =
        std::max(-1, std::min(16, task_frontier_handoff_max_staged_nonwait));
    int task_frontier_handoff_max_projected_system_distance = -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_MAX_PROJECTED_SYSTEM_DISTANCE",
        task_frontier_handoff_max_projected_system_distance);
    task_frontier_handoff_max_projected_system_distance = std::max(
        -1,
        std::min(256, task_frontier_handoff_max_projected_system_distance));
    const bool task_frontier_handoff_system_at_next_enabled =
        env_flag_enabled(
            "LORR_HUGE_TASK_FRONTIER_HANDOFF_SYSTEM_AT_NEXT_ENABLE",
            huge_phase_policy.kind ==
                HugeInstancePhasePolicyKind::iron_harvest);
    int task_frontier_handoff_ttl = 40;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_TTL",
        task_frontier_handoff_ttl);
    task_frontier_handoff_ttl =
        std::max(1, std::min(120, task_frontier_handoff_ttl));
    int task_frontier_handoff_system_eta_ticks = 18;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_SYSTEM_ETA_TICKS",
        task_frontier_handoff_system_eta_ticks);
    task_frontier_handoff_system_eta_ticks =
        std::max(-1, std::min(120, task_frontier_handoff_system_eta_ticks));
    int task_frontier_handoff_carryover_max_age =
        huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest ? 12
                                                                            : 24;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_CARRYOVER_MAX_AGE",
        task_frontier_handoff_carryover_max_age);
    task_frontier_handoff_carryover_max_age =
        std::max(1, std::min(120, task_frontier_handoff_carryover_max_age));
    int task_frontier_handoff_carryover_max_target_span =
        huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest ? 1
                                                                            : 2;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_CARRYOVER_MAX_TARGET_SPAN",
        task_frontier_handoff_carryover_max_target_span);
    task_frontier_handoff_carryover_max_target_span = std::max(
        1,
        std::min(4, task_frontier_handoff_carryover_max_target_span));
    int task_frontier_handoff_carryover_max_source_distance =
        huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest ? 3
                                                                            : 6;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_CARRYOVER_MAX_SOURCE_DISTANCE",
        task_frontier_handoff_carryover_max_source_distance);
    task_frontier_handoff_carryover_max_source_distance = std::max(
        0,
        std::min(32, task_frontier_handoff_carryover_max_source_distance));
    const bool dynamic_fresh_handoff_budget_enabled =
        task_frontier_handoff_enabled &&
        huge_instance_dynamic_fresh_handoff_budget_enabled(env);
    const bool task_frontier_handoff_reverse_heading_gate_enabled =
        huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest &&
        env_flag_enabled(
            "LORR_IRON_TASK_FRONTIER_HANDOFF_REVERSE_HEADING_GATE_ENABLE",
            false);
    const bool task_frontier_handoff_reverse_heading_gate_stdout =
        env_flag_enabled(
            "LORR_IRON_TASK_FRONTIER_HANDOFF_REVERSE_HEADING_GATE_STDOUT",
            false);
    int task_frontier_handoff_reverse_heading_gate_until_timestep = 1000;
    env_override_int(
        "LORR_IRON_TASK_FRONTIER_HANDOFF_REVERSE_HEADING_GATE_UNTIL_TIMESTEP",
        task_frontier_handoff_reverse_heading_gate_until_timestep);
    task_frontier_handoff_reverse_heading_gate_until_timestep =
        std::max(
            -1,
            std::min(
                20000,
                task_frontier_handoff_reverse_heading_gate_until_timestep));
    std::vector<LargeInstanceTaskFrontierInfo> frontier_info_by_agent(
        dynamic_fresh_handoff_budget_enabled ? env.num_of_agents : 0);
    int critical_requesters = 0;
    int opened_wait_requesters = 0;
    int optimistic_handoffs_reused = 0;
    int direct_fresh_handoff_bypass = 0;
    int direct_opened_bypass = 0;
    int direct_final_leg_bypass = 0;
    int frontier_ready_handoffs = 0;
    int goal_mismatch_handoffs = 0;
    int no_next_leg_handoffs = 0;
    int blocked_staged_slack_handoffs = 0;
    int blocked_system_eta_handoffs = 0;
    int dynamic_fresh_handoff_proposals = 0;
    int dynamic_fresh_handoff_admitted = 0;
    int reverse_heading_gate_checked = 0;
    int reverse_heading_gate_final_leg = 0;
    int reverse_heading_gate_forward = 0;
    int reverse_heading_gate_single_turn = 0;
    int reverse_heading_gate_reverse_turn = 0;
    int reverse_heading_gate_unknown = 0;
    int reverse_heading_gate_rejected = 0;
    int unopened_nonfinal_requesters = 0;
    int unopened_nonfinal_close_to_next = 0;
    int unopened_nonfinal_requesters_goal_present = 0;
    int unopened_nonfinal_requesters_goal_missing = 0;
    int unopened_nonfinal_seen = 0;
    int unopened_nonfinal_seen_at_next = 0;
    int unopened_nonfinal_seen_not_at_next = 0;
    int unopened_nonfinal_carryover_queued = 0;
    int unopened_nonfinal_preexisting_frontier_handoff = 0;
    int unopened_nonfinal_not_at_next = 0;
    int unopened_nonfinal_frontier_ready = 0;
    int unopened_nonfinal_blocked_staged_slack = 0;
    int unopened_nonfinal_blocked_system_eta = 0;
    int unopened_nonfinal_proposals = 0;
    int unopened_nonfinal_admitted = 0;
    int two_leg_first_requesters = 0;
    int two_leg_first_close_to_next = 0;
    int two_leg_first_at_next = 0;
    int two_leg_first_goal_pickup = 0;
    int two_leg_first_goal_delivery = 0;
    int two_leg_first_goal_other = 0;
    int two_leg_first_goal_delivery_close_to_next = 0;
    int two_leg_first_goal_delivery_at_next = 0;
    int two_leg_first_at_next_carryover_queued = 0;
    int two_leg_first_at_next_carryover_origin_carryover = 0;
    int two_leg_first_at_next_carryover_origin_direct_bypass = 0;
    int two_leg_first_at_next_carryover_origin_legacy_direct = 0;
    int two_leg_first_at_next_carryover_origin_other = 0;
    int two_leg_first_at_next_carryover_age_le2 = 0;
    int two_leg_first_at_next_carryover_age_3_5 = 0;
    int two_leg_first_at_next_carryover_age_6_12 = 0;
    int two_leg_first_at_next_carryover_age_ge13 = 0;
    int two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq1 = 0;
    int two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq2 = 0;
    int two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_ge3 = 0;
    int two_leg_first_at_next_carryover_origin_carryover_age_le2_same_source_goal_refresh_ge2 = 0;
    int two_leg_first_at_next_carryover_origin_carryover_age_le2_origin_breakpoint = 0;
    int two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_carryover = 0;
    int two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_direct_bypass = 0;
    int two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_other = 0;
    int two_leg_first_at_next_blocked_carryover_origin_carryover_age_le2_prev_direct_bypass = 0;
    int two_leg_first_at_next_rebuilt_carryover = 0;
    int two_leg_first_at_next_rebuilt_prev_direct_bypass = 0;
    std::int64_t two_leg_first_at_next_carryover_score_sum = 0;
    std::int64_t two_leg_first_at_next_carryover_priority_sum = 0;
    std::int64_t two_leg_first_at_next_carryover_staged_nonwait_sum = 0;
    int two_leg_first_at_next_carryover_source_distance_le1 = 0;
    int two_leg_first_at_next_carryover_source_distance_2_3 = 0;
    int two_leg_first_at_next_carryover_source_distance_ge4 = 0;
    int two_leg_first_at_next_preexisting_frontier_handoff = 0;
    int two_leg_first_at_next_blocked_system_eta = 0;
    int two_leg_first_at_next_blocked_staged_slack = 0;
    int two_leg_first_at_next_direct_bypass_candidates = 0;
    std::int64_t two_leg_first_at_next_direct_bypass_score_sum = 0;
    std::int64_t two_leg_first_at_next_direct_bypass_priority_sum = 0;
    std::int64_t two_leg_first_at_next_direct_bypass_staged_nonwait_sum = 0;
    int two_leg_first_at_next_direct_bypass_source_distance_le1 = 0;
    int two_leg_first_at_next_direct_bypass_source_distance_2_3 = 0;
    int two_leg_first_at_next_direct_bypass_source_distance_ge4 = 0;
    int carryover_pool_candidates = 0;
    int carryover_pool_admitted = 0;
    int carryover_pool_blocked_staged_slack = 0;
    int carryover_pool_blocked_system_eta = 0;
    int carryover_pool_blocked_system_eta_at_next = 0;
    int carryover_pool_blocked_system_eta_target_ready = 0;
    int carryover_pool_blocked_system_eta_direct_bypass_shape = 0;
    int carryover_pool_blocked_system_eta_target_distance_not_worse = 0;
    int carryover_pool_blocked_system_eta_target_distance_worse = 0;
    int carryover_pool_goal_mismatch = 0;
    int carryover_pool_stale_age = 0;
    int carryover_pool_stale_target_span = 0;
    int carryover_pool_stale_source_distance = 0;
    int carryover_pool_refresh_blocked_stale_round_trip = 0;
    int carryover_switch_blocked_prev_direct_bypass_same_source_goal = 0;
    int carryover_switch_from_direct_bypass_same_source_goal = 0;
    int carryover_switch_from_direct_bypass_same_source_goal_prev_age_le2 = 0;
    int carryover_switch_from_direct_bypass_same_source_goal_prev_age_3_5 = 0;
    int carryover_switch_from_direct_bypass_same_source_goal_prev_age_ge6 = 0;
    int carryover_switch_from_direct_bypass_same_source_goal_forward_aligned = 0;
    int carryover_switch_from_direct_bypass_same_source_goal_single_turn = 0;
    int carryover_switch_from_direct_bypass_same_source_goal_source_distance_le1 = 0;
    int carryover_switch_from_direct_bypass_same_source_goal_critical = 0;
    int carryover_switch_from_direct_bypass_same_source_goal_close_to_next = 0;
    int carryover_switch_from_direct_bypass_same_source_goal_unopened_nonfinal = 0;
    int carryover_pool_system_eta_promoted_to_fresh = 0;
    struct RelaxedCarryoverScoreProbe
    {
        std::int64_t score_sum = 0;
        std::int64_t priority_sum = 0;
        std::int64_t staged_nonwait_sum = 0;
        std::int64_t critical_count = 0;
        std::int64_t opened_wait_priority_count = 0;
        std::int64_t opened_wait_guided_follow_count = 0;
        std::int64_t close_to_next_count = 0;
    };
    int carryover_pool_relaxed_system_eta_final_leg_at_next_candidates = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_admitted = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_forward_progress = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_only = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_backward_progress = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_eq1 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_ge2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_relaxed = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_direct_bypass = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_opened_task = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_unopened_middle = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_other = 0;
    std::int64_t
        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_refresh_count_sum = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_same_source_goal_refresh_ge2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_origin_breakpoint = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_carryover = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_other = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_blocked_cycles = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_carryover = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_direct_bypass = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_other = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_carryover = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_direct_bypass = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_other = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_stale_round_trip = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_expired_stale_round_trip = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_expired_retention_decay = 0;
    RelaxedCarryoverScoreProbe
        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_score_probe;
    RelaxedCarryoverScoreProbe
        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_score_probe;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_score = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_noncritical = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_not_close = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_critical = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_priority = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_guided_follow = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_close_to_next = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_le1 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_2_3 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_ge4 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq0 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq1 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_span1 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_span2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_span_ge3 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_le2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_3_5 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_ge6 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_on_target_corridor = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_off_target_corridor = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_forward_aligned = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_relaxed = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_direct_bypass = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_opened_task = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_unopened_middle = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_other = 0;
    std::int64_t
        carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_refresh_count_sum = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_same_source_goal_refresh_ge2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_origin_breakpoint = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_carryover = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_other = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_le4 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_5_8 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_9_12 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_ge13 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_forward = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_single_turn = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_reverse = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_unknown = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_le2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_3_5 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_ge6 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_eq0 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_1_2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_ge3 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_reverse_turn = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_unknown = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_forward_progress = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_only = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_backward_progress = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_eq1 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_ge2 = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_any = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_agent = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_target = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_any = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_agent = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_target = 0;
    RelaxedCarryoverScoreProbe carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_probe;
    RelaxedCarryoverScoreProbe
        carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_probe;
    RelaxedCarryoverScoreProbe
        carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_probe;
    std::int64_t
        carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_blocked_cycles_sum = 0;
    RelaxedCarryoverScoreProbe
        carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_probe;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_forward_aligned_count = 0;
    int carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_single_turn_count = 0;
    std::int64_t
        carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_blocked_cycles_sum = 0;
    const auto accumulate_relaxed_carryover_score_probe =
        [](RelaxedCarryoverScoreProbe& probe,
           const LargeInstanceFreshHandoffProposal& proposal) {
            probe.score_sum += proposal.score;
            probe.priority_sum += proposal.priority_score;
            probe.staged_nonwait_sum += proposal.staged_nonwait;
            if (proposal.critical)
                probe.critical_count += 1;
            if (proposal.opened_wait_priority)
                probe.opened_wait_priority_count += 1;
            if (proposal.opened_wait_guided_follow)
                probe.opened_wait_guided_follow_count += 1;
            if (proposal.close_to_next)
                probe.close_to_next_count += 1;
        };
    int direct_bypass_pool_candidates = 0;
    int direct_bypass_pool_admitted = 0;
    int opened_task_pool_candidates = 0;
    int opened_task_pool_admitted = 0;
    int unopened_middle_pool_candidates = 0;
    int unopened_middle_pool_admitted = 0;
    int unopened_middle_pool_shared_target_candidates = 0;
    int unopened_middle_pool_shared_source_candidates = 0;
    int unopened_middle_pool_target_conflict_sum = 0;
    int unopened_middle_pool_source_conflict_sum = 0;
    if (dynamic_fresh_handoff_budget_enabled)
    {
        for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
        {
            if (agent_id >= static_cast<int>(states.size()))
                continue;
            LargeInstanceTaskFrontierInfo& info = frontier_info_by_agent[agent_id];
            info = large_instance_task_frontier_info(env, agent_id, states[agent_id]);
            if (!info.assigned)
                continue;
            if (info.critical)
                critical_requesters += 1;
            if (info.opened_wait_priority || info.opened_wait_guided_follow)
                opened_wait_requesters += 1;
            if (info.next_index == 0 && !info.final_leg)
            {
                unopened_nonfinal_requesters += 1;
                if (info.close_to_next)
                    unopened_nonfinal_close_to_next += 1;
                if (agent_id >= 0 &&
                    agent_id < static_cast<int>(env.goal_locations.size()) &&
                    !env.goal_locations[agent_id].empty())
                {
                    unopened_nonfinal_requesters_goal_present += 1;
                }
                else
                {
                    unopened_nonfinal_requesters_goal_missing += 1;
                }
            }
        }
    }
    std::vector<LargeInstanceFreshHandoffProposal> carryover_fresh_handoff_pool;
    std::vector<LargeInstanceFreshHandoffProposal>
        carryover_relaxed_system_eta_fresh_handoff_pool;
    std::vector<LargeInstanceFreshHandoffProposal> direct_bypass_fresh_handoff_pool;
    std::vector<LargeInstanceFreshHandoffProposal> opened_task_fresh_handoff_pool;
    std::vector<LargeInstanceFreshHandoffProposal> unopened_middle_fresh_handoff_pool;
    if (dynamic_fresh_handoff_budget_enabled)
    {
        carryover_fresh_handoff_pool.reserve(128);
        carryover_relaxed_system_eta_fresh_handoff_pool.reserve(64);
        direct_bypass_fresh_handoff_pool.reserve(128);
        opened_task_fresh_handoff_pool.reserve(128);
        unopened_middle_fresh_handoff_pool.reserve(256);
    }
    constexpr int kFreshHandoffOriginUnknown = 0;
    constexpr int kFreshHandoffOriginCarryover = 1;
    constexpr int kFreshHandoffOriginRelaxed = 2;
    constexpr int kFreshHandoffOriginDirectBypass = 3;
    constexpr int kFreshHandoffOriginOpenedTask = 4;
    constexpr int kFreshHandoffOriginUnopenedMiddle = 5;
    constexpr int kFreshHandoffOriginLegacyDirect = 6;
    const auto increment_relaxed_single_turn_origin_counter =
        [&](int origin_bucket,
            int& carryover_count,
            int& relaxed_count,
            int& direct_bypass_count,
            int& opened_task_count,
            int& unopened_middle_count,
            int& other_count) {
            switch (origin_bucket)
            {
            case kFreshHandoffOriginCarryover:
                carryover_count += 1;
                break;
            case kFreshHandoffOriginRelaxed:
                relaxed_count += 1;
                break;
            case kFreshHandoffOriginDirectBypass:
            case kFreshHandoffOriginLegacyDirect:
                direct_bypass_count += 1;
                break;
            case kFreshHandoffOriginOpenedTask:
                opened_task_count += 1;
                break;
            case kFreshHandoffOriginUnopenedMiddle:
                unopened_middle_count += 1;
                break;
            default:
                other_count += 1;
                break;
            }
        };
    int task_frontier_handoff_relaxed_final_leg_carryover_max_age =
        huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest ? 12
                                                                            : 8;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_MAX_AGE",
        task_frontier_handoff_relaxed_final_leg_carryover_max_age);
    task_frontier_handoff_relaxed_final_leg_carryover_max_age = std::max(
        0,
        std::min(120, task_frontier_handoff_relaxed_final_leg_carryover_max_age));
    int task_frontier_handoff_relaxed_final_leg_carryover_min_score = 800;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_MIN_SCORE",
        task_frontier_handoff_relaxed_final_leg_carryover_min_score);
    task_frontier_handoff_relaxed_final_leg_carryover_min_score = std::max(
        -100000,
        std::min(100000, task_frontier_handoff_relaxed_final_leg_carryover_min_score));
    int task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode =
        huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest ? 0
                                                                            : -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_TARGET_HEADING_MODE",
        task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode);
    task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode = std::max(
        -1,
        std::min(1, task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode));
    int task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode_until_timestep =
        huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest ? 1000
                                                                            : -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_TARGET_HEADING_MODE_UNTIL_TIMESTEP",
        task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode_until_timestep);
    task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode_until_timestep =
        std::max(
            -1,
            std::min(
                20000,
                task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode_until_timestep));
    int task_frontier_handoff_relaxed_final_leg_carryover_single_turn_max_blocked_system_eta_cycles =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_SINGLE_TURN_MAX_BLOCKED_SYSTEM_ETA_CYCLES",
        task_frontier_handoff_relaxed_final_leg_carryover_single_turn_max_blocked_system_eta_cycles);
    task_frontier_handoff_relaxed_final_leg_carryover_single_turn_max_blocked_system_eta_cycles =
        std::max(
            -1,
            std::min(
                120,
                task_frontier_handoff_relaxed_final_leg_carryover_single_turn_max_blocked_system_eta_cycles));
    int task_frontier_handoff_relaxed_final_leg_carryover_single_turn_origin_filter_mode =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_SINGLE_TURN_ORIGIN_FILTER_MODE",
        task_frontier_handoff_relaxed_final_leg_carryover_single_turn_origin_filter_mode);
    task_frontier_handoff_relaxed_final_leg_carryover_single_turn_origin_filter_mode =
        std::max(
            -1,
            std::min(
                3,
                task_frontier_handoff_relaxed_final_leg_carryover_single_turn_origin_filter_mode));
    int task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_origin_filter_mode =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_SINGLE_TURN_PREV_ORIGIN_FILTER_MODE",
        task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_origin_filter_mode);
    task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_origin_filter_mode =
        std::max(
            -1,
            std::min(
                3,
                task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_origin_filter_mode));
    int task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_direct_bypass_same_source_goal_min_switch_age =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_SINGLE_TURN_PREV_DIRECT_BYPASS_SAME_SOURCE_GOAL_MIN_SWITCH_AGE",
        task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_direct_bypass_same_source_goal_min_switch_age);
    task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_direct_bypass_same_source_goal_min_switch_age =
        std::max(
            -1,
            std::min(
                120,
                task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_direct_bypass_same_source_goal_min_switch_age));
    int task_frontier_handoff_carryover_refresh_block_stale_round_trip_min_switch_age =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_CARRYOVER_REFRESH_BLOCK_STALE_ROUND_TRIP_MIN_SWITCH_AGE",
        task_frontier_handoff_carryover_refresh_block_stale_round_trip_min_switch_age);
    task_frontier_handoff_carryover_refresh_block_stale_round_trip_min_switch_age =
        std::max(
            -1,
            std::min(
                120,
                task_frontier_handoff_carryover_refresh_block_stale_round_trip_min_switch_age));
    int task_frontier_handoff_carryover_switch_gate_prev_direct_bypass_same_source_goal_min_age =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_CARRYOVER_SWITCH_GATE_PREV_DIRECT_BYPASS_SAME_SOURCE_GOAL_MIN_AGE",
        task_frontier_handoff_carryover_switch_gate_prev_direct_bypass_same_source_goal_min_age);
    task_frontier_handoff_carryover_switch_gate_prev_direct_bypass_same_source_goal_min_age =
        std::max(
            -1,
            std::min(
                120,
                task_frontier_handoff_carryover_switch_gate_prev_direct_bypass_same_source_goal_min_age));
    int task_frontier_handoff_two_leg_pickup_rebuild_prev_direct_bypass_max_age =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_TWO_LEG_PICKUP_REBUILD_PREV_DIRECT_BYPASS_MAX_AGE",
        task_frontier_handoff_two_leg_pickup_rebuild_prev_direct_bypass_max_age);
    task_frontier_handoff_two_leg_pickup_rebuild_prev_direct_bypass_max_age =
        std::max(
            -1,
            std::min(
                50,
                task_frontier_handoff_two_leg_pickup_rebuild_prev_direct_bypass_max_age));
    int task_frontier_handoff_two_leg_pickup_rebuild_carryover_max_age = -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_TWO_LEG_PICKUP_REBUILD_CARRYOVER_MAX_AGE",
        task_frontier_handoff_two_leg_pickup_rebuild_carryover_max_age);
    task_frontier_handoff_two_leg_pickup_rebuild_carryover_max_age =
        std::max(
            -1,
            std::min(
                50,
                task_frontier_handoff_two_leg_pickup_rebuild_carryover_max_age));
    const bool task_frontier_handoff_two_leg_pickup_block_carryover_origin_carryover_age_le2_prev_direct_bypass =
        env_flag_enabled(
            "LORR_HUGE_TASK_FRONTIER_HANDOFF_TWO_LEG_PICKUP_BLOCK_CARRYOVER_ORIGIN_CARRYOVER_AGE_LE2_PREV_DIRECT_BYPASS",
            false);
    int task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_min_age =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_PREV_DIRECT_BYPASS_SAME_SOURCE_GOAL_RETENTION_DECAY_MIN_AGE",
        task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_min_age);
    task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_min_age =
        std::max(
            -1,
            std::min(
                120,
                task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_min_age));
    int task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_refresh =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_PREV_DIRECT_BYPASS_SAME_SOURCE_GOAL_RETENTION_DECAY_MAX_REFRESH",
        task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_refresh);
    task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_refresh =
        std::max(
            -1,
            std::min(
                64,
                task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_refresh));
    int task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_blocked_cycles =
        -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_PREV_DIRECT_BYPASS_SAME_SOURCE_GOAL_RETENTION_DECAY_MAX_BLOCKED_CYCLES",
        task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_blocked_cycles);
    task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_blocked_cycles =
        std::max(
            -1,
            std::min(
                64,
                task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_blocked_cycles));
    const bool task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_enabled =
        env_flag_enabled(
            "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_HEADING_SOFT_BIAS_ENABLE",
            huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest);
    int task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_until_timestep =
        huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest ? 2000
                                                                             : -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_HANDOFF_RELAXED_FINAL_LEG_CARRYOVER_HEADING_SOFT_BIAS_UNTIL_TIMESTEP",
        task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_until_timestep);
    task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_until_timestep =
        std::max(
            -1,
            std::min(
                20000,
                task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_until_timestep));
    const auto build_dynamic_fresh_handoff_proposal =
        [&](int frontier_index,
            int agent_id,
            int task_id,
            int official_index,
            int target_index,
            int goal_location,
            int source_goal_location) {
            LargeInstanceFreshHandoffProposal proposal;
            proposal.frontier_index = frontier_index;
            proposal.agent_id = agent_id;
            proposal.task_id = task_id;
            proposal.official_index = official_index;
            proposal.target_index = target_index;
            proposal.goal_location = goal_location;
            proposal.source_goal_location = source_goal_location;
            if (agent_id >= 0 &&
                agent_id < static_cast<int>(frontier_info_by_agent.size()))
            {
                const LargeInstanceTaskFrontierInfo& info =
                    frontier_info_by_agent[agent_id];
                const int staged_nonwait =
                    agent_id < static_cast<int>(env.staged_actions.size())
                        ? large_instance_agent_staged_nonwait_count(
                              env,
                              agent_id,
                              task_frontier_handoff_max_staged_nonwait < 0
                                  ? 16
                                  : task_frontier_handoff_max_staged_nonwait)
                        : 0;
                proposal.priority_score = info.priority_score;
                proposal.staged_nonwait = staged_nonwait;
                proposal.critical = info.critical;
                proposal.opened_wait_priority = info.opened_wait_priority;
                proposal.opened_wait_guided_follow =
                    info.opened_wait_guided_follow;
                proposal.close_to_next = info.close_to_next;
                proposal.score = large_instance_fresh_handoff_proposal_score(
                    info, staged_nonwait);
            }
            return proposal;
        };
    const auto queue_dynamic_fresh_handoff_pool =
        [&](std::vector<LargeInstanceFreshHandoffProposal>& pool,
            LargeInstanceFreshHandoffProposal proposal,
            int& pool_candidates) {
            pool_candidates += 1;
            dynamic_fresh_handoff_proposals += 1;
            pool.push_back(std::move(proposal));
        };
    const auto proposal_target_heading_bucket =
        [&](const LargeInstanceFreshHandoffProposal& proposal,
            const PlannerFrontierCandidate& candidate) {
            if (proposal.agent_id < 0 ||
                proposal.agent_id >= static_cast<int>(states.size()) ||
                candidate.agent_location < 0 ||
                candidate.agent_location >= static_cast<int>(env.map.size()) ||
                proposal.goal_location < 0 ||
                proposal.goal_location >= static_cast<int>(env.map.size()) ||
                env.cols <= 0)
            {
                return 3;
            }
            const State& state = states[proposal.agent_id];
            if (state.orientation < 0 || state.orientation >= 4)
                return 3;
            const int curr_row = candidate.agent_location / env.cols;
            const int curr_col = candidate.agent_location % env.cols;
            const int target_row = proposal.goal_location / env.cols;
            const int target_col = proposal.goal_location % env.cols;
            std::array<bool, 4> desired_orientation = {
                target_col > curr_col,
                target_row > curr_row,
                target_col < curr_col,
                target_row < curr_row};
            if (desired_orientation[state.orientation])
                return 0;
            if (desired_orientation[(state.orientation + 1) % 4] ||
                desired_orientation[(state.orientation + 3) % 4])
            {
                return 1;
            }
            if (desired_orientation[(state.orientation + 2) % 4])
                return 2;
            return 3;
        };
    const auto commit_dynamic_fresh_handoff_proposal =
        [&](const LargeInstanceFreshHandoffProposal& proposal) {
            if (proposal.frontier_index < 0 ||
                proposal.frontier_index >= static_cast<int>(frontier.size()))
            {
                return false;
            }
            PlannerFrontierCandidate& candidate =
                frontier[proposal.frontier_index];
            if (task_frontier_handoff_reverse_heading_gate_enabled &&
                (task_frontier_handoff_reverse_heading_gate_until_timestep < 0 ||
                 observed_timestep <=
                     task_frontier_handoff_reverse_heading_gate_until_timestep))
            {
                reverse_heading_gate_checked += 1;
                const auto task_it = env.task_pool.find(proposal.task_id);
                const bool final_leg_target =
                    task_it != env.task_pool.end() &&
                    proposal.target_index >= 0 &&
                    proposal.target_index <
                        static_cast<int>(task_it->second.locations.size()) &&
                    proposal.target_index + 1 >=
                        static_cast<int>(task_it->second.locations.size());
                if (final_leg_target)
                {
                    reverse_heading_gate_final_leg += 1;
                    int heading_bucket =
                        proposal_target_heading_bucket(proposal, candidate);
                    if (heading_bucket == 3 && proposal.heading_bucket >= 0 &&
                        proposal.heading_bucket <= 2)
                    {
                        heading_bucket = proposal.heading_bucket;
                    }
                    if (heading_bucket == 0)
                    {
                        reverse_heading_gate_forward += 1;
                    }
                    else if (heading_bucket == 1)
                    {
                        reverse_heading_gate_single_turn += 1;
                    }
                    else if (heading_bucket == 2)
                    {
                        reverse_heading_gate_reverse_turn += 1;
                        reverse_heading_gate_rejected += 1;
                        return false;
                    }
                    else
                    {
                        reverse_heading_gate_unknown += 1;
                    }
                }
            }
            candidate.goal_location = proposal.goal_location;
            candidate.task_frontier_handoff = true;
            candidate.task_frontier_two_leg_first_at_next =
                proposal.two_leg_first_at_next;
            candidate.task_frontier_origin_bucket = proposal.origin_bucket;
            candidate.task_frontier_carryover_age = proposal.carryover_age;
            int refresh_count = 1;
            int same_source_goal_refresh_streak = 1;
            int origin_breakpoint_count = 0;
            int previous_origin_bucket = 0;
            int last_origin_switch_timestep = -1;
            int last_origin_switch_from_bucket = 0;
            int last_origin_switch_same_source_goal = 0;
            auto optimistic_it =
                large_instance_optimistic_task_frontiers.find(proposal.agent_id);
            if (optimistic_it != large_instance_optimistic_task_frontiers.end())
            {
                const LargeInstanceOptimisticTaskFrontier& prev =
                    optimistic_it->second;
                previous_origin_bucket = prev.origin_bucket;
                last_origin_switch_timestep = prev.last_origin_switch_timestep;
                last_origin_switch_from_bucket = prev.last_origin_switch_from_bucket;
                last_origin_switch_same_source_goal =
                    prev.last_origin_switch_same_source_goal;
                refresh_count = std::max(1, prev.refresh_count + 1);
                same_source_goal_refresh_streak =
                    (prev.task_id == proposal.task_id &&
                     prev.source_goal_location >= 0 &&
                     prev.source_goal_location == proposal.source_goal_location)
                        ? std::max(1, prev.same_source_goal_refresh_streak + 1)
                        : 1;
                origin_breakpoint_count =
                    prev.origin_breakpoint_count +
                    ((prev.origin_bucket > 0 &&
                      prev.origin_bucket != proposal.origin_bucket)
                         ? 1
                         : 0);
                if (prev.origin_bucket > 0 &&
                    prev.origin_bucket != proposal.origin_bucket)
                {
                    last_origin_switch_timestep = observed_timestep;
                    last_origin_switch_from_bucket = prev.origin_bucket;
                    last_origin_switch_same_source_goal =
                        (prev.source_goal_location >= 0 &&
                         prev.source_goal_location == proposal.source_goal_location)
                            ? 1
                            : 0;
                }
                const bool switch_from_direct_bypass_same_source_goal =
                    proposal.origin_bucket == kFreshHandoffOriginCarryover &&
                    prev.origin_bucket == kFreshHandoffOriginDirectBypass &&
                    prev.source_goal_location >= 0 &&
                    prev.source_goal_location == proposal.source_goal_location;
                if (switch_from_direct_bypass_same_source_goal)
                {
                    carryover_switch_from_direct_bypass_same_source_goal += 1;
                    const int prev_age_before_switch = std::max(
                        0, observed_timestep - prev.created_timestep);
                    if (prev_age_before_switch <= 2)
                    {
                        carryover_switch_from_direct_bypass_same_source_goal_prev_age_le2 +=
                            1;
                    }
                    else if (prev_age_before_switch <= 5)
                    {
                        carryover_switch_from_direct_bypass_same_source_goal_prev_age_3_5 +=
                            1;
                    }
                    else
                    {
                        carryover_switch_from_direct_bypass_same_source_goal_prev_age_ge6 +=
                            1;
                    }
                    if (proposal.heading_bucket == 0)
                    {
                        carryover_switch_from_direct_bypass_same_source_goal_forward_aligned +=
                            1;
                    }
                    else if (proposal.heading_bucket == 1)
                    {
                        carryover_switch_from_direct_bypass_same_source_goal_single_turn +=
                            1;
                    }
                    if (proposal.source_distance <= 1)
                    {
                        carryover_switch_from_direct_bypass_same_source_goal_source_distance_le1 +=
                            1;
                    }
                    if (proposal.critical)
                    {
                        carryover_switch_from_direct_bypass_same_source_goal_critical +=
                            1;
                    }
                    if (proposal.close_to_next)
                    {
                        carryover_switch_from_direct_bypass_same_source_goal_close_to_next +=
                            1;
                    }
                    if (proposal.unopened_nonfinal)
                    {
                        carryover_switch_from_direct_bypass_same_source_goal_unopened_nonfinal +=
                            1;
                    }
                }
            }
            candidate.task_frontier_refresh_count = refresh_count;
            candidate.task_frontier_same_source_goal_refresh_streak =
                same_source_goal_refresh_streak;
            candidate.task_frontier_origin_breakpoint_count =
                origin_breakpoint_count;
            candidate.task_frontier_previous_origin_bucket =
                previous_origin_bucket;
            large_instance_optimistic_task_frontiers[proposal.agent_id] = {
                proposal.task_id,
                proposal.official_index,
                proposal.target_index,
                proposal.source_goal_location,
                observed_timestep,
                observed_timestep + task_frontier_handoff_ttl,
                0,
                observed_timestep,
                proposal.origin_bucket,
                refresh_count,
                same_source_goal_refresh_streak,
                origin_breakpoint_count,
                previous_origin_bucket,
                last_origin_switch_timestep,
                last_origin_switch_from_bucket,
                last_origin_switch_same_source_goal};
            dynamic_fresh_handoff_admitted += 1;
            return true;
        };
    const auto handoff_system_eta_ready_for_goal =
        [&](int agent_id, int goal_location) {
            if (task_frontier_handoff_system_eta_ticks < 0)
                return true;
            if (agent_id < 0 ||
                agent_id >= static_cast<int>(env.system_states.size()))
            {
                return true;
            }
            const State& system_state = env.system_states[agent_id];
            if (system_state.delay.inDelay ||
                system_state.location < 0 ||
                system_state.location >= static_cast<int>(env.map.size()) ||
                env.cols <= 0 ||
                goal_location < 0 ||
                goal_location >= static_cast<int>(env.map.size()))
            {
                return false;
            }
            const int lhs_row = system_state.location / env.cols;
            const int lhs_col = system_state.location % env.cols;
            const int rhs_row = goal_location / env.cols;
            const int rhs_col = goal_location % env.cols;
            const int min_eta_ticks =
                (std::abs(lhs_row - rhs_row) +
                 std::abs(lhs_col - rhs_col)) *
                std::max(1, env.max_counter);
            return min_eta_ticks <= task_frontier_handoff_system_eta_ticks;
        };
    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        if (agent_id >= static_cast<int>(env.goal_locations.size()) ||
            env.goal_locations[agent_id].empty())
        {
            continue;
        }

        PlannerFrontierCandidate candidate;
        candidate.agent_id = agent_id;
        candidate.agent_location = states.at(agent_id).location;
        candidate.goal_location = env.goal_locations[agent_id].front().first;
        int task_frontier_handoff_at_next_location = candidate.agent_location;
        if (task_frontier_handoff_system_at_next_enabled &&
            agent_id >= 0 &&
            agent_id < static_cast<int>(env.system_states.size()))
        {
            const int system_location = env.system_states[agent_id].location;
            if (system_location >= 0 &&
                system_location < static_cast<int>(env.map.size()))
            {
                task_frontier_handoff_at_next_location = system_location;
            }
        }
        bool handoff_projected_system_distance_ok = true;
        if (task_frontier_handoff_max_projected_system_distance >= 0 &&
            agent_id >= 0 &&
            agent_id < static_cast<int>(env.system_states.size()))
        {
            const int projected_system_distance =
                large_instance_manhattan_distance(
                    env,
                    candidate.agent_location,
                    env.system_states[agent_id].location);
            handoff_projected_system_distance_ok =
                projected_system_distance <=
                task_frontier_handoff_max_projected_system_distance;
        }
        const bool source_handoff_system_ready =
            handoff_system_eta_ready_for_goal(agent_id, candidate.goal_location);
        bool handoff_has_staged_slack = true;
        if (task_frontier_handoff_max_staged_nonwait >= 0 &&
            agent_id < static_cast<int>(env.staged_actions.size()))
        {
            int staged_nonwait = 0;
            for (Action action : env.staged_actions[agent_id])
            {
                if (action != Action::W && action != Action::NA)
                    staged_nonwait += 1;
            }
            handoff_has_staged_slack =
                staged_nonwait <= task_frontier_handoff_max_staged_nonwait;
        }
        if (task_frontier_handoff_enabled &&
            handoff_projected_system_distance_ok &&
            agent_id < static_cast<int>(env.curr_task_schedule.size()))
        {
            const int task_id = env.curr_task_schedule[agent_id];
            const auto task_it = env.task_pool.find(task_id);
            if (task_id >= 0 && task_it != env.task_pool.end())
            {
                const Task& task = task_it->second;
                const int next_index = task.idx_next_loc;
                const bool candidate_at_next_location =
                    next_index >= 0 &&
                    next_index < static_cast<int>(task.locations.size()) &&
                    task.locations[next_index] ==
                        task_frontier_handoff_at_next_location;
                const bool two_leg_first_candidate =
                    dynamic_fresh_handoff_budget_enabled &&
                    next_index == 0 &&
                    static_cast<int>(task.locations.size()) == 2;
                const bool unopened_nonfinal_candidate =
                    dynamic_fresh_handoff_budget_enabled &&
                    next_index == 0 &&
                    next_index + 1 < static_cast<int>(task.locations.size()) &&
                    next_index + 2 < static_cast<int>(task.locations.size());
                if (two_leg_first_candidate)
                {
                    two_leg_first_requesters += 1;
                    if (candidate_at_next_location)
                        two_leg_first_at_next += 1;
                    if (agent_id >= 0 &&
                        agent_id < static_cast<int>(frontier_info_by_agent.size()) &&
                        frontier_info_by_agent[agent_id].close_to_next)
                    {
                        two_leg_first_close_to_next += 1;
                    }
                    if (candidate.goal_location == task.locations[next_index])
                    {
                        two_leg_first_goal_pickup += 1;
                    }
                    else if (candidate.goal_location == task.locations[next_index + 1])
                    {
                        two_leg_first_goal_delivery += 1;
                        if (agent_id >= 0 &&
                            agent_id < static_cast<int>(frontier_info_by_agent.size()) &&
                            frontier_info_by_agent[agent_id].close_to_next)
                        {
                            two_leg_first_goal_delivery_close_to_next += 1;
                        }
                        if (candidate_at_next_location)
                        {
                            two_leg_first_goal_delivery_at_next += 1;
                        }
                    }
                    else
                    {
                        two_leg_first_goal_other += 1;
                    }
                }
                if (unopened_nonfinal_candidate)
                {
                    unopened_nonfinal_seen += 1;
                    if (candidate_at_next_location)
                    {
                        unopened_nonfinal_seen_at_next += 1;
                    }
                    else
                    {
                        unopened_nonfinal_seen_not_at_next += 1;
                    }
                }
                bool warehouse_far_misaligned_current_target_enabled =
                    huge_instance_warehouse_early_bounded_relaxed_phase(env) &&
                    env_flag_enabled(
                        "LORR_HUGE_UNOPENED_FAR_MISALIGNED_CURRENT_TARGET_ENABLE",
                        true);
                bool warehouse_close_rest_misaligned_current_target_enabled =
                    huge_instance_warehouse_early_bounded_relaxed_phase(env) &&
                    env_flag_enabled(
                        "LORR_HUGE_UNOPENED_CLOSE_REST_MISALIGNED_CURRENT_TARGET_ENABLE",
                        true);
                if (warehouse_far_misaligned_current_target_enabled &&
                    !candidate.task_frontier_handoff &&
                    dynamic_fresh_handoff_budget_enabled &&
                    agent_id >= 0 &&
                    agent_id < static_cast<int>(frontier_info_by_agent.size()) &&
                    next_index >= 0 &&
                    next_index < static_cast<int>(task.locations.size()) &&
                    next_index + 2 < static_cast<int>(task.locations.size()))
                {
                    const LargeInstanceTaskFrontierInfo& info =
                        frontier_info_by_agent[agent_id];
                    if (info.assigned &&
                        info.next_index == 0 &&
                        !info.final_leg &&
                        !info.close_to_next)
                    {
                        const int next_location = task.locations[next_index];
                        const int direct_distance =
                            large_instance_manhattan_distance(
                                env,
                                candidate.agent_location,
                                candidate.goal_location);
                        const int via_next_distance =
                            large_instance_manhattan_distance(
                                env,
                                candidate.agent_location,
                                next_location) +
                            large_instance_manhattan_distance(
                                env,
                                next_location,
                                candidate.goal_location);
                        if (direct_distance >= std::numeric_limits<int>::max() / 8 ||
                            via_next_distance >= std::numeric_limits<int>::max() / 8 ||
                            via_next_distance > direct_distance + 1)
                        {
                            candidate.goal_location = next_location;
                        }
                    }
                }
                if (warehouse_close_rest_misaligned_current_target_enabled &&
                    !candidate.task_frontier_handoff &&
                    dynamic_fresh_handoff_budget_enabled &&
                    agent_id >= 0 &&
                    agent_id < static_cast<int>(frontier_info_by_agent.size()) &&
                    next_index >= 0 &&
                    next_index < static_cast<int>(task.locations.size()) &&
                    next_index + 2 < static_cast<int>(task.locations.size()))
                {
                    const LargeInstanceTaskFrontierInfo& info =
                        frontier_info_by_agent[agent_id];
                    if (info.assigned &&
                        info.next_index == 0 &&
                        !info.final_leg &&
                        info.close_to_next &&
                        info.distance_to_next > 1)
                    {
                        const int next_location = task.locations[next_index];
                        const int direct_distance =
                            large_instance_manhattan_distance(
                                env,
                                candidate.agent_location,
                                candidate.goal_location);
                        const int via_next_distance =
                            large_instance_manhattan_distance(
                                env,
                                candidate.agent_location,
                                next_location) +
                            large_instance_manhattan_distance(
                                env,
                                next_location,
                                candidate.goal_location);
                        if (direct_distance >= std::numeric_limits<int>::max() / 8 ||
                            via_next_distance >= std::numeric_limits<int>::max() / 8 ||
                            via_next_distance > direct_distance + 1)
                        {
                            candidate.goal_location = next_location;
                        }
                    }
                }
                auto optimistic_it =
                    large_instance_optimistic_task_frontiers.find(agent_id);
                bool carryover_queued = false;
                bool carryover_promoted_to_fresh = false;
                int queued_optimistic_origin_bucket = 0;
                int queued_optimistic_age = -1;
                int queued_optimistic_refresh_count = 0;
                int queued_optimistic_same_source_goal_refresh_streak = 0;
                int queued_optimistic_origin_breakpoint_count = 0;
                int queued_optimistic_previous_origin_bucket = 0;
                if (optimistic_it !=
                    large_instance_optimistic_task_frontiers.end())
                {
                    LargeInstanceOptimisticTaskFrontier& optimistic =
                        optimistic_it->second;
                    if (optimistic.task_id != task_id ||
                        optimistic.official_index != next_index ||
                        optimistic.target_index <= next_index ||
                        optimistic.target_index >=
                            static_cast<int>(task.locations.size()) ||
                        optimistic.expire_timestep < observed_timestep)
                    {
                        large_instance_optimistic_task_frontiers.erase(
                            optimistic_it);
                    }
                    else
                    {
                        optimistic_handoffs_reused += 1;
                        if (dynamic_fresh_handoff_budget_enabled)
                        {
                            const int carryover_age =
                                std::max(
                                    0,
                                    observed_timestep -
                                        optimistic.created_timestep);
                            const int carryover_span =
                                optimistic.target_index - next_index;
                            const int carryover_source_distance =
                                large_instance_manhattan_distance(
                                    env,
                                    candidate.agent_location,
                                    candidate.goal_location);
                            const int carryover_target_distance =
                                large_instance_manhattan_distance(
                                    env,
                                    candidate.agent_location,
                                    task.locations[optimistic.target_index]);
                            const bool carryover_goal_matches =
                                optimistic.source_goal_location < 0 ||
                                optimistic.source_goal_location ==
                                    candidate.goal_location;
                            const bool carryover_span_fresh =
                                carryover_span > 0 &&
                                carryover_span <=
                                    task_frontier_handoff_carryover_max_target_span;
                            const bool carryover_age_fresh =
                                carryover_age <=
                                task_frontier_handoff_carryover_max_age;
                            const bool carryover_source_distance_fresh =
                                carryover_source_distance <=
                                task_frontier_handoff_carryover_max_source_distance;
                            const bool agent_at_next_location =
                                candidate_at_next_location;
                            const bool carryover_target_system_ready =
                                handoff_system_eta_ready_for_goal(
                                    agent_id,
                                    task.locations[optimistic.target_index]);
                            const bool carryover_seen_this_timestep =
                                optimistic.last_seen_timestep >=
                                observed_timestep;
                            const int carryover_blocked_system_eta_cycles =
                                optimistic.blocked_source_system_eta_cycles +
                                ((!source_handoff_system_ready &&
                                  !carryover_seen_this_timestep)
                                     ? 1
                                     : 0);
                            const bool carryover_fresh =
                                carryover_goal_matches &&
                                carryover_span_fresh &&
                                (carryover_age_fresh ||
                                 carryover_source_distance_fresh);
                            if (!carryover_fresh)
                            {
                                if (!carryover_goal_matches)
                                    carryover_pool_goal_mismatch += 1;
                                if (!carryover_span_fresh)
                                    carryover_pool_stale_target_span += 1;
                                if (!carryover_age_fresh)
                                    carryover_pool_stale_age += 1;
                                if (!carryover_source_distance_fresh)
                                {
                                    carryover_pool_stale_source_distance += 1;
                                }
                                large_instance_optimistic_task_frontiers.erase(
                                    optimistic_it);
                            }
                            else if (!handoff_has_staged_slack)
                            {
                                carryover_pool_blocked_staged_slack += 1;
                            }
                            else if (!source_handoff_system_ready)
                            {
                                const bool carryover_direct_bypass_target =
                                    optimistic.target_index > next_index + 1 ||
                                    optimistic.target_index + 1 >=
                                        static_cast<int>(task.locations.size());
                                const bool carryover_final_leg_target =
                                    optimistic.target_index + 1 >=
                                    static_cast<int>(task.locations.size());
                                if (agent_at_next_location &&
                                    carryover_final_leg_target)
                                {
                                    const LargeInstanceTaskFrontierInfo&
                                        relaxed_info =
                                            frontier_info_by_agent[agent_id];
                                    if (relaxed_info.critical)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_critical +=
                                            1;
                                    }
                                    if (relaxed_info.opened_wait_priority)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_priority +=
                                            1;
                                    }
                                    if (relaxed_info.opened_wait_guided_follow)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_guided_follow +=
                                            1;
                                    }
                                    if (relaxed_info.close_to_next)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_close_to_next +=
                                            1;
                                    }
                                    if (carryover_source_distance <= 1)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_le1 +=
                                            1;
                                        if (carryover_source_distance == 0)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq0 +=
                                                1;
                                        }
                                        else
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq1 +=
                                                1;
                                        }
                                    }
                                    else if (carryover_source_distance <= 3)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_2_3 +=
                                            1;
                                    }
                                    else
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_ge4 +=
                                            1;
                                    }
                                    if (carryover_span <= 1)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_span1 +=
                                            1;
                                    }
                                    else if (carryover_span == 2)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_span2 +=
                                            1;
                                    }
                                    else
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_span_ge3 +=
                                            1;
                                    }
                                    if (carryover_target_distance <= 2)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_le2 +=
                                            1;
                                    }
                                    else if (carryover_target_distance <= 5)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_3_5 +=
                                            1;
                                    }
                                    else
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_ge6 +=
                                            1;
                                    }
                                    const int target_location =
                                        task.locations[optimistic.target_index];
                                    const int via_source_goal_distance =
                                        large_instance_manhattan_distance(
                                            env,
                                            candidate.agent_location,
                                            candidate.goal_location) +
                                        large_instance_manhattan_distance(
                                            env,
                                            candidate.goal_location,
                                            target_location);
                                    const bool source_goal_on_target_corridor =
                                        carryover_target_distance <
                                            std::numeric_limits<int>::max() / 8 &&
                                        via_source_goal_distance <
                                            std::numeric_limits<int>::max() / 8 &&
                                        via_source_goal_distance <=
                                            carryover_target_distance;
                                    if (source_goal_on_target_corridor)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_on_target_corridor +=
                                            1;
                                    }
                                    else
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_off_target_corridor +=
                                            1;
                                    }
                                    int target_heading_bucket = 3;
                                    int target_forward_projection = 0;
                                    int target_lateral_abs = 0;
                                    if (candidate.agent_location >= 0 &&
                                        candidate.agent_location < static_cast<int>(env.map.size()) &&
                                        target_location >= 0 &&
                                        target_location < static_cast<int>(env.map.size()) &&
                                        env.cols > 0 &&
                                        states[agent_id].orientation >= 0 &&
                                        states[agent_id].orientation < 4)
                                    {
                                        const int curr_row =
                                            candidate.agent_location / env.cols;
                                        const int curr_col =
                                            candidate.agent_location % env.cols;
                                        const int target_row =
                                            target_location / env.cols;
                                        const int target_col =
                                            target_location % env.cols;
                                        const int row_delta = target_row - curr_row;
                                        const int col_delta = target_col - curr_col;
                                        std::array<bool, 4> desired_orientation = {
                                            target_col > curr_col,
                                            target_row > curr_row,
                                            target_col < curr_col,
                                            target_row < curr_row};
                                        const int orientation =
                                            states[agent_id].orientation;
                                        if (desired_orientation[orientation])
                                        {
                                            target_heading_bucket = 0;
                                        }
                                        else if (desired_orientation[(orientation + 1) % 4] ||
                                                 desired_orientation[(orientation + 3) % 4])
                                        {
                                            target_heading_bucket = 1;
                                        }
                                        else if (desired_orientation[(orientation + 2) % 4])
                                        {
                                            target_heading_bucket = 2;
                                        }
                                        switch (orientation)
                                        {
                                        case 0:
                                            target_forward_projection = col_delta;
                                            target_lateral_abs = std::abs(row_delta);
                                            break;
                                        case 1:
                                            target_forward_projection = row_delta;
                                            target_lateral_abs = std::abs(col_delta);
                                            break;
                                        case 2:
                                            target_forward_projection = -col_delta;
                                            target_lateral_abs = std::abs(row_delta);
                                            break;
                                        case 3:
                                            target_forward_projection = -row_delta;
                                            target_lateral_abs = std::abs(col_delta);
                                            break;
                                        default:
                                            break;
                                        }
                                    }
                                    if (target_heading_bucket == 0)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_forward_aligned +=
                                            1;
                                    }
                                    else if (target_heading_bucket == 1)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn +=
                                            1;
                                        increment_relaxed_single_turn_origin_counter(
                                            optimistic.origin_bucket,
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover,
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_relaxed,
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_direct_bypass,
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_opened_task,
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_unopened_middle,
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_other);
                                        if (optimistic.origin_bucket ==
                                            kFreshHandoffOriginCarryover)
                                        {
                                            const int switch_age =
                                                optimistic.last_origin_switch_timestep >=
                                                        0
                                                    ? std::max(
                                                          0,
                                                          observed_timestep -
                                                              optimistic.last_origin_switch_timestep)
                                                    : std::numeric_limits<int>::max() /
                                                          4;
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_refresh_count_sum +=
                                                optimistic.refresh_count;
                                            if (optimistic.same_source_goal_refresh_streak >=
                                                2)
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_same_source_goal_refresh_ge2 +=
                                                    1;
                                            }
                                            if (optimistic.origin_breakpoint_count >
                                                0)
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_origin_breakpoint +=
                                                    1;
                                            }
                                            if (optimistic.previous_origin_bucket ==
                                                kFreshHandoffOriginCarryover)
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_carryover +=
                                                    1;
                                            }
                                            else if (
                                                optimistic.previous_origin_bucket ==
                                                kFreshHandoffOriginDirectBypass)
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass +=
                                                    1;
                                                if (switch_age <= 2)
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2 +=
                                                        1;
                                                }
                                                else if (switch_age <= 5)
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5 +=
                                                        1;
                                                }
                                                else
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6 +=
                                                        1;
                                                }
                                                if (optimistic.last_origin_switch_same_source_goal >
                                                    0)
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal +=
                                                        1;
                                                }
                                                else
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal +=
                                                        1;
                                                }
                                            }
                                            else
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_other +=
                                                    1;
                                            }
                                        }
                                        if (target_forward_projection > 0)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_forward_progress +=
                                                1;
                                        }
                                        else if (target_forward_projection == 0)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_only +=
                                                1;
                                        }
                                        else
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_backward_progress +=
                                                1;
                                        }
                                        if (target_lateral_abs <= 1)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_eq1 +=
                                                1;
                                        }
                                        else
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_ge2 +=
                                                1;
                                        }
                                    }
                                    else if (target_heading_bucket == 2)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_reverse_turn +=
                                            1;
                                    }
                                    else
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_unknown +=
                                            1;
                                    }
                                    const int stale_round_trip_switch_age =
                                        optimistic.last_origin_switch_timestep >=
                                                0
                                            ? std::max(
                                                  0,
                                                  observed_timestep -
                                                      optimistic.last_origin_switch_timestep)
                                            : std::numeric_limits<int>::max() / 4;
                                    const bool switched_from_direct_bypass_same_source_goal =
                                        optimistic.origin_bucket ==
                                            kFreshHandoffOriginCarryover &&
                                        optimistic.previous_origin_bucket ==
                                            kFreshHandoffOriginDirectBypass &&
                                        optimistic.last_origin_switch_same_source_goal >
                                            0;
                                    if (switched_from_direct_bypass_same_source_goal)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal +=
                                            1;
                                        if (carryover_age <= 4)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_le4 +=
                                                1;
                                        }
                                        else if (carryover_age <= 8)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_5_8 +=
                                                1;
                                        }
                                        else if (carryover_age <= 12)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_9_12 +=
                                                1;
                                        }
                                        else
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_ge13 +=
                                                1;
                                        }
                                        if (target_heading_bucket == 0)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_forward +=
                                                1;
                                        }
                                        else if (target_heading_bucket == 1)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_single_turn +=
                                                1;
                                        }
                                        else if (target_heading_bucket == 2)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_reverse +=
                                                1;
                                        }
                                        else
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_unknown +=
                                                1;
                                        }
                                        if (optimistic.refresh_count <= 2)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_le2 +=
                                                1;
                                        }
                                        else if (optimistic.refresh_count <= 5)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_3_5 +=
                                                1;
                                        }
                                        else
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_ge6 +=
                                                1;
                                        }
                                        if (carryover_blocked_system_eta_cycles <= 0)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_eq0 +=
                                                1;
                                        }
                                        else if (carryover_blocked_system_eta_cycles <= 2)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_1_2 +=
                                                1;
                                        }
                                        else
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_ge3 +=
                                                1;
                                        }
                                    }
                                    const bool stale_round_trip_lineage =
                                        target_heading_bucket == 1 &&
                                        optimistic.origin_bucket ==
                                            kFreshHandoffOriginCarryover &&
                                        optimistic.previous_origin_bucket ==
                                            kFreshHandoffOriginDirectBypass &&
                                        optimistic.last_origin_switch_same_source_goal >
                                            0 &&
                                        task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_direct_bypass_same_source_goal_min_switch_age >=
                                            0 &&
                                        stale_round_trip_switch_age >=
                                            task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_direct_bypass_same_source_goal_min_switch_age;
                                    const bool retention_decay_lineage =
                                        target_heading_bucket == 1 &&
                                        switched_from_direct_bypass_same_source_goal &&
                                        task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_min_age >=
                                            0 &&
                                        carryover_age >=
                                            task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_min_age &&
                                        (task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_refresh <
                                             0 ||
                                         optimistic.refresh_count <=
                                             task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_refresh) &&
                                        (task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_blocked_cycles <
                                             0 ||
                                         carryover_blocked_system_eta_cycles <=
                                             task_frontier_handoff_relaxed_final_leg_carryover_prev_direct_bypass_same_source_goal_retention_decay_max_blocked_cycles);
                                    if (stale_round_trip_lineage)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_expired_stale_round_trip +=
                                            1;
                                        large_instance_optimistic_task_frontiers.erase(
                                            optimistic_it);
                                    }
                                    else if (retention_decay_lineage)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_expired_retention_decay +=
                                            1;
                                        large_instance_optimistic_task_frontiers.erase(
                                            optimistic_it);
                                    }
                                    else
                                    {
                                    LargeInstanceFreshHandoffProposal proposal =
                                        build_dynamic_fresh_handoff_proposal(
                                            static_cast<int>(frontier.size()),
                                            agent_id,
                                            task_id,
                                            next_index,
                                            optimistic.target_index,
                                            task.locations[optimistic.target_index],
                                            candidate.goal_location);
                                    proposal.source_distance =
                                        carryover_source_distance;
                                    proposal.carryover_age = carryover_age;
                                    proposal.carryover_span = carryover_span;
                                    proposal.blocked_source_system_eta_cycles =
                                        carryover_blocked_system_eta_cycles;
                                    proposal.origin_bucket =
                                        kFreshHandoffOriginRelaxed;
                                    proposal.heading_bucket = target_heading_bucket;
                                    if (carryover_age >
                                        task_frontier_handoff_relaxed_final_leg_carryover_max_age)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age +=
                                            1;
                                        if (proposal.heading_bucket == 0)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned +=
                                                1;
                                            accumulate_relaxed_carryover_score_probe(
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_score_probe,
                                                proposal);
                                        }
                                        else if (proposal.heading_bucket == 1)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn +=
                                                1;
                                            if (target_forward_projection > 0)
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_forward_progress +=
                                                    1;
                                            }
                                            else if (target_forward_projection == 0)
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_only +=
                                                    1;
                                            }
                                            else
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_backward_progress +=
                                                    1;
                                            }
                                            if (target_lateral_abs <= 1)
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_eq1 +=
                                                    1;
                                            }
                                            else
                                            {
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_ge2 +=
                                                    1;
                                            }
                                            accumulate_relaxed_carryover_score_probe(
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_score_probe,
                                                proposal);
                                            increment_relaxed_single_turn_origin_counter(
                                                optimistic.origin_bucket,
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover,
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_relaxed,
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_direct_bypass,
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_opened_task,
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_unopened_middle,
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_other);
                                            if (optimistic.origin_bucket ==
                                                kFreshHandoffOriginCarryover)
                                            {
                                                const int switch_age =
                                                    optimistic.last_origin_switch_timestep >=
                                                            0
                                                        ? std::max(
                                                              0,
                                                              observed_timestep -
                                                                  optimistic.last_origin_switch_timestep)
                                                        : std::numeric_limits<int>::max() /
                                                              4;
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_refresh_count_sum +=
                                                    optimistic.refresh_count;
                                                if (optimistic.same_source_goal_refresh_streak >=
                                                    2)
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_same_source_goal_refresh_ge2 +=
                                                        1;
                                                }
                                                if (optimistic.origin_breakpoint_count >
                                                    0)
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_origin_breakpoint +=
                                                        1;
                                                }
                                                if (optimistic.previous_origin_bucket ==
                                                    kFreshHandoffOriginCarryover)
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_carryover +=
                                                        1;
                                                }
                                                else if (
                                                    optimistic.previous_origin_bucket ==
                                                    kFreshHandoffOriginDirectBypass)
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass +=
                                                        1;
                                                    if (switch_age <= 2)
                                                    {
                                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2 +=
                                                            1;
                                                    }
                                                    else if (switch_age <= 5)
                                                    {
                                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5 +=
                                                            1;
                                                    }
                                                    else
                                                    {
                                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6 +=
                                                            1;
                                                    }
                                                    if (optimistic.last_origin_switch_same_source_goal >
                                                        0)
                                                    {
                                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal +=
                                                            1;
                                                    }
                                                    else
                                                    {
                                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal +=
                                                            1;
                                                    }
                                                }
                                                else
                                                {
                                                    carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_other +=
                                                        1;
                                                }
                                            }
                                        }
                                    }
                                    else if (!relaxed_info.critical)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_noncritical +=
                                            1;
                                    }
                                    else if (!relaxed_info.close_to_next)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_not_close +=
                                            1;
                                    }
                                    else if (
                                        proposal.heading_bucket == 1 &&
                                        task_frontier_handoff_relaxed_final_leg_carryover_single_turn_max_blocked_system_eta_cycles >=
                                            0 &&
                                        proposal.blocked_source_system_eta_cycles >
                                            task_frontier_handoff_relaxed_final_leg_carryover_single_turn_max_blocked_system_eta_cycles)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_blocked_cycles +=
                                            1;
                                    }
                                    else if (
                                        proposal.heading_bucket == 1 &&
                                        task_frontier_handoff_relaxed_final_leg_carryover_single_turn_origin_filter_mode >=
                                            0 &&
                                        ((task_frontier_handoff_relaxed_final_leg_carryover_single_turn_origin_filter_mode &
                                          1) &&
                                         optimistic.origin_bucket ==
                                             kFreshHandoffOriginCarryover ||
                                         (task_frontier_handoff_relaxed_final_leg_carryover_single_turn_origin_filter_mode &
                                          2) &&
                                         optimistic.origin_bucket ==
                                             kFreshHandoffOriginDirectBypass))
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate +=
                                            1;
                                        if (optimistic.origin_bucket ==
                                            kFreshHandoffOriginCarryover)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_carryover +=
                                                1;
                                        }
                                        else if (
                                            optimistic.origin_bucket ==
                                            kFreshHandoffOriginDirectBypass)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_direct_bypass +=
                                                1;
                                        }
                                        else
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_other +=
                                                1;
                                        }
                                    }
                                    else if (
                                        proposal.heading_bucket == 1 &&
                                        optimistic.origin_bucket ==
                                            kFreshHandoffOriginCarryover &&
                                        optimistic.previous_origin_bucket ==
                                            kFreshHandoffOriginDirectBypass &&
                                        optimistic.last_origin_switch_same_source_goal >
                                            0 &&
                                        task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_direct_bypass_same_source_goal_min_switch_age >=
                                            0 &&
                                        optimistic.last_origin_switch_timestep >= 0 &&
                                        std::max(
                                            0,
                                            observed_timestep -
                                                optimistic.last_origin_switch_timestep) >=
                                            task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_direct_bypass_same_source_goal_min_switch_age)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_stale_round_trip +=
                                            1;
                                    }
                                    else if (
                                        proposal.heading_bucket == 1 &&
                                        optimistic.origin_bucket ==
                                            kFreshHandoffOriginCarryover &&
                                        task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_origin_filter_mode >=
                                            0 &&
                                        ((task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_origin_filter_mode &
                                          1) &&
                                         optimistic.previous_origin_bucket ==
                                             kFreshHandoffOriginCarryover ||
                                         (task_frontier_handoff_relaxed_final_leg_carryover_single_turn_prev_origin_filter_mode &
                                          2) &&
                                         optimistic.previous_origin_bucket ==
                                             kFreshHandoffOriginDirectBypass))
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate +=
                                            1;
                                        if (optimistic.previous_origin_bucket ==
                                            kFreshHandoffOriginCarryover)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_carryover +=
                                                1;
                                        }
                                        else if (
                                            optimistic.previous_origin_bucket ==
                                            kFreshHandoffOriginDirectBypass)
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_direct_bypass +=
                                                1;
                                        }
                                        else
                                        {
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_other +=
                                                1;
                                        }
                                    }
                                    else if (
                                        task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode >=
                                            0 &&
                                        (task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode_until_timestep <
                                             0 ||
                                         observed_timestep <=
                                             task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode_until_timestep) &&
                                        target_heading_bucket !=
                                            task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode)
                                    {
                                        continue;
                                    }
                                    else if (proposal.score <
                                             task_frontier_handoff_relaxed_final_leg_carryover_min_score)
                                    {
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_score +=
                                            1;
                                    }
                                    else
                                    {
                                        queue_dynamic_fresh_handoff_pool(
                                            carryover_relaxed_system_eta_fresh_handoff_pool,
                                            std::move(proposal),
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_candidates);
                                        if (two_leg_first_candidate &&
                                            candidate_at_next_location)
                                        {
                                            two_leg_first_at_next_carryover_score_sum +=
                                                carryover_relaxed_system_eta_fresh_handoff_pool.back().score;
                                            two_leg_first_at_next_carryover_priority_sum +=
                                                carryover_relaxed_system_eta_fresh_handoff_pool.back().priority_score;
                                            two_leg_first_at_next_carryover_staged_nonwait_sum +=
                                                carryover_relaxed_system_eta_fresh_handoff_pool.back().staged_nonwait;
                                            if (carryover_source_distance <= 1)
                                            {
                                                two_leg_first_at_next_carryover_source_distance_le1 += 1;
                                            }
                                            else if (carryover_source_distance <= 3)
                                            {
                                                two_leg_first_at_next_carryover_source_distance_2_3 += 1;
                                            }
                                            else
                                            {
                                                two_leg_first_at_next_carryover_source_distance_ge4 += 1;
                                            }
                                        }
                                        queued_optimistic_origin_bucket =
                                            optimistic.origin_bucket;
                                        queued_optimistic_age = carryover_age;
                                        queued_optimistic_refresh_count =
                                            optimistic.refresh_count;
                                        queued_optimistic_same_source_goal_refresh_streak =
                                            optimistic.same_source_goal_refresh_streak;
                                        queued_optimistic_origin_breakpoint_count =
                                            optimistic.origin_breakpoint_count;
                                        queued_optimistic_previous_origin_bucket =
                                            optimistic.previous_origin_bucket;
                                        const LargeInstanceFreshHandoffProposal&
                                            queued_proposal =
                                                carryover_relaxed_system_eta_fresh_handoff_pool.back();
                                        accumulate_relaxed_carryover_score_probe(
                                            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_probe,
                                            queued_proposal);
                                        if (queued_proposal.heading_bucket == 0)
                                        {
                                            accumulate_relaxed_carryover_score_probe(
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_probe,
                                                queued_proposal);
                                        }
                                        else if (
                                            queued_proposal.heading_bucket == 1)
                                        {
                                            accumulate_relaxed_carryover_score_probe(
                                                carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_probe,
                                                queued_proposal);
                                        }
                                        carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_blocked_cycles_sum +=
                                            queued_proposal.blocked_source_system_eta_cycles;
                                        carryover_queued = true;
                                        large_instance_optimistic_task_frontiers.erase(
                                            optimistic_it);
                                    }
                                    }
                                }
                                else if (agent_at_next_location &&
                                    carryover_target_system_ready &&
                                    carryover_direct_bypass_target)
                                {
                                    LargeInstanceFreshHandoffProposal proposal =
                                        build_dynamic_fresh_handoff_proposal(
                                            static_cast<int>(frontier.size()),
                                            agent_id,
                                            task_id,
                                            next_index,
                                            optimistic.target_index,
                                            task.locations[optimistic.target_index],
                                            candidate.goal_location);
                                    proposal.source_distance =
                                        carryover_source_distance;
                                    proposal.carryover_age = carryover_age;
                                    proposal.carryover_span = carryover_span;
                                    proposal.blocked_source_system_eta_cycles =
                                        carryover_blocked_system_eta_cycles;
                                    proposal.origin_bucket =
                                        kFreshHandoffOriginDirectBypass;
                                    proposal.promoted_from_carryover_system_eta =
                                        true;
                                    queue_dynamic_fresh_handoff_pool(
                                        direct_bypass_fresh_handoff_pool,
                                        std::move(proposal),
                                        direct_bypass_pool_candidates);
                                    queued_optimistic_origin_bucket =
                                        optimistic.origin_bucket;
                                    queued_optimistic_age = carryover_age;
                                    queued_optimistic_refresh_count =
                                        optimistic.refresh_count;
                                    queued_optimistic_same_source_goal_refresh_streak =
                                        optimistic.same_source_goal_refresh_streak;
                                    queued_optimistic_origin_breakpoint_count =
                                        optimistic.origin_breakpoint_count;
                                    queued_optimistic_previous_origin_bucket =
                                        optimistic.previous_origin_bucket;
                                    carryover_pool_system_eta_promoted_to_fresh +=
                                        1;
                                    direct_fresh_handoff_bypass += 1;
                                    if (next_index > 0)
                                        direct_opened_bypass += 1;
                                    if (optimistic.target_index + 1 >=
                                        static_cast<int>(task.locations.size()))
                                    {
                                        direct_final_leg_bypass += 1;
                                    }
                                    carryover_queued = true;
                                    large_instance_optimistic_task_frontiers.erase(
                                        optimistic_it);
                                }
                                else if (agent_at_next_location &&
                                         carryover_span == 1 &&
                                         carryover_target_system_ready)
                                {
                                    carryover_pool_system_eta_promoted_to_fresh +=
                                        1;
                                    carryover_promoted_to_fresh = true;
                                    large_instance_optimistic_task_frontiers.erase(
                                        optimistic_it);
                                }
                                else
                                {
                                    optimistic.blocked_source_system_eta_cycles =
                                        carryover_blocked_system_eta_cycles;
                                    optimistic.last_seen_timestep =
                                        observed_timestep;
                                    carryover_pool_blocked_system_eta += 1;
                                    if (agent_at_next_location)
                                    {
                                        carryover_pool_blocked_system_eta_at_next +=
                                            1;
                                    }
                                    if (carryover_target_system_ready)
                                    {
                                        carryover_pool_blocked_system_eta_target_ready +=
                                            1;
                                    }
                                    if (carryover_direct_bypass_target)
                                    {
                                        carryover_pool_blocked_system_eta_direct_bypass_shape +=
                                            1;
                                    }
                                    if (carryover_target_distance <
                                            std::numeric_limits<int>::max() / 8 &&
                                        carryover_target_distance <=
                                            carryover_source_distance + 1)
                                    {
                                        carryover_pool_blocked_system_eta_target_distance_not_worse +=
                                            1;
                                    }
                                    else
                                    {
                                        carryover_pool_blocked_system_eta_target_distance_worse +=
                                            1;
                                    }
                                }
                            }
                            else
                            {
                                const bool carryover_unopened_nonfinal =
                                    next_index == 0 &&
                                    optimistic.target_index == 1 &&
                                    optimistic.target_index + 1 <
                                        static_cast<int>(task.locations.size());
                                const int carryover_prev_age =
                                    std::max(
                                        0, observed_timestep - optimistic.created_timestep);
                                const int carryover_switch_age =
                                    optimistic.last_origin_switch_timestep >= 0
                                        ? std::max(
                                              0,
                                              observed_timestep -
                                                  optimistic.last_origin_switch_timestep)
                                        : std::numeric_limits<int>::max() / 4;
                                const bool gate_prev_direct_bypass_same_source_goal_switch =
                                    task_frontier_handoff_carryover_switch_gate_prev_direct_bypass_same_source_goal_min_age >=
                                        0 &&
                                    optimistic.origin_bucket ==
                                        kFreshHandoffOriginDirectBypass &&
                                    optimistic.source_goal_location >= 0 &&
                                    optimistic.source_goal_location ==
                                        candidate.goal_location &&
                                    carryover_source_distance <= 1 &&
                                    frontier_info_by_agent[agent_id].critical &&
                                    frontier_info_by_agent[agent_id].close_to_next &&
                                    carryover_prev_age >=
                                        task_frontier_handoff_carryover_switch_gate_prev_direct_bypass_same_source_goal_min_age;
                                const bool rebuild_two_leg_pickup_prev_direct_bypass =
                                    task_frontier_handoff_two_leg_pickup_rebuild_prev_direct_bypass_max_age >=
                                        0 &&
                                    two_leg_first_candidate &&
                                    candidate_at_next_location &&
                                    optimistic.origin_bucket ==
                                        kFreshHandoffOriginDirectBypass &&
                                    carryover_prev_age <=
                                        task_frontier_handoff_two_leg_pickup_rebuild_prev_direct_bypass_max_age;
                                const bool rebuild_two_leg_pickup_carryover =
                                    task_frontier_handoff_two_leg_pickup_rebuild_carryover_max_age >=
                                        0 &&
                                    two_leg_first_candidate &&
                                    candidate_at_next_location &&
                                    optimistic.origin_bucket ==
                                        kFreshHandoffOriginCarryover &&
                                    carryover_prev_age <=
                                        task_frontier_handoff_two_leg_pickup_rebuild_carryover_max_age;
                                const bool block_two_leg_pickup_carryover_origin_carryover_age_le2_prev_direct_bypass =
                                    task_frontier_handoff_two_leg_pickup_block_carryover_origin_carryover_age_le2_prev_direct_bypass &&
                                    two_leg_first_candidate &&
                                    candidate_at_next_location &&
                                    optimistic.origin_bucket ==
                                        kFreshHandoffOriginCarryover &&
                                    carryover_prev_age <= 2 &&
                                    optimistic.same_source_goal_refresh_streak >= 2 &&
                                    optimistic.origin_breakpoint_count > 0 &&
                                    optimistic.previous_origin_bucket ==
                                        kFreshHandoffOriginDirectBypass;
                                const bool block_stale_round_trip_refresh =
                                    task_frontier_handoff_carryover_refresh_block_stale_round_trip_min_switch_age >=
                                        0 &&
                                    optimistic.origin_bucket ==
                                        kFreshHandoffOriginCarryover &&
                                    optimistic.previous_origin_bucket ==
                                        kFreshHandoffOriginDirectBypass &&
                                    optimistic.last_origin_switch_same_source_goal >
                                        0 &&
                                    carryover_switch_age >=
                                        task_frontier_handoff_carryover_refresh_block_stale_round_trip_min_switch_age;
                                if (block_stale_round_trip_refresh)
                                {
                                    carryover_pool_refresh_blocked_stale_round_trip +=
                                        1;
                                    large_instance_optimistic_task_frontiers.erase(
                                        optimistic_it);
                                }
                                else if (block_two_leg_pickup_carryover_origin_carryover_age_le2_prev_direct_bypass)
                                {
                                    two_leg_first_at_next_blocked_carryover_origin_carryover_age_le2_prev_direct_bypass +=
                                        1;
                                    large_instance_optimistic_task_frontiers.erase(
                                        optimistic_it);
                                }
                                else if (rebuild_two_leg_pickup_carryover)
                                {
                                    two_leg_first_at_next_rebuilt_carryover += 1;
                                    large_instance_optimistic_task_frontiers.erase(
                                        optimistic_it);
                                }
                                else if (rebuild_two_leg_pickup_prev_direct_bypass)
                                {
                                    two_leg_first_at_next_rebuilt_prev_direct_bypass +=
                                        1;
                                    large_instance_optimistic_task_frontiers.erase(
                                        optimistic_it);
                                }
                                else if (gate_prev_direct_bypass_same_source_goal_switch)
                                {
                                    carryover_switch_blocked_prev_direct_bypass_same_source_goal +=
                                        1;
                                    large_instance_optimistic_task_frontiers.erase(
                                        optimistic_it);
                                }
                                else
                                {
                                LargeInstanceFreshHandoffProposal proposal =
                                    build_dynamic_fresh_handoff_proposal(
                                        static_cast<int>(frontier.size()),
                                        agent_id,
                                        task_id,
                                        next_index,
                                        optimistic.target_index,
                                        task.locations[optimistic.target_index],
                                        candidate.goal_location);
                                proposal.unopened_nonfinal =
                                    carryover_unopened_nonfinal;
                                proposal.source_distance =
                                    carryover_source_distance;
                                proposal.carryover_age = carryover_age;
                                proposal.carryover_span = carryover_span;
                                proposal.blocked_source_system_eta_cycles =
                                    optimistic.blocked_source_system_eta_cycles;
                                proposal.origin_bucket =
                                    kFreshHandoffOriginCarryover;
                                proposal.two_leg_first_at_next =
                                    two_leg_first_candidate &&
                                    candidate_at_next_location;
                                proposal.promoted_from_carryover_system_eta = false;
                                queue_dynamic_fresh_handoff_pool(
                                    carryover_fresh_handoff_pool,
                                    std::move(proposal),
                                    carryover_pool_candidates);
                                if (two_leg_first_candidate &&
                                    candidate_at_next_location)
                                {
                                    two_leg_first_at_next_carryover_score_sum +=
                                        carryover_fresh_handoff_pool.back().score;
                                    two_leg_first_at_next_carryover_priority_sum +=
                                        carryover_fresh_handoff_pool.back().priority_score;
                                    two_leg_first_at_next_carryover_staged_nonwait_sum +=
                                        carryover_fresh_handoff_pool.back().staged_nonwait;
                                    if (carryover_source_distance <= 1)
                                    {
                                        two_leg_first_at_next_carryover_source_distance_le1 += 1;
                                    }
                                    else if (carryover_source_distance <= 3)
                                    {
                                        two_leg_first_at_next_carryover_source_distance_2_3 += 1;
                                    }
                                    else
                                    {
                                        two_leg_first_at_next_carryover_source_distance_ge4 += 1;
                                    }
                                }
                                queued_optimistic_origin_bucket =
                                    optimistic.origin_bucket;
                                queued_optimistic_age = carryover_age;
                                queued_optimistic_refresh_count =
                                    optimistic.refresh_count;
                                queued_optimistic_same_source_goal_refresh_streak =
                                    optimistic.same_source_goal_refresh_streak;
                                queued_optimistic_origin_breakpoint_count =
                                    optimistic.origin_breakpoint_count;
                                queued_optimistic_previous_origin_bucket =
                                    optimistic.previous_origin_bucket;
                                if (carryover_unopened_nonfinal)
                                    unopened_nonfinal_proposals += 1;
                                carryover_queued = true;
                                }
                            }
                        }
                        else
                        {
                            candidate.goal_location =
                                task.locations[optimistic.target_index];
                            candidate.task_frontier_handoff = true;
                        }
                    }
                }
                if (unopened_nonfinal_candidate && carryover_queued)
                {
                    unopened_nonfinal_carryover_queued += 1;
                }
                if (unopened_nonfinal_candidate && candidate.task_frontier_handoff)
                {
                    unopened_nonfinal_preexisting_frontier_handoff += 1;
                }
                if (two_leg_first_candidate &&
                    candidate_at_next_location)
                {
                    if (carryover_queued)
                    {
                        two_leg_first_at_next_carryover_queued += 1;
                        switch (queued_optimistic_origin_bucket)
                        {
                        case kFreshHandoffOriginCarryover:
                            two_leg_first_at_next_carryover_origin_carryover += 1;
                            break;
                        case kFreshHandoffOriginDirectBypass:
                            two_leg_first_at_next_carryover_origin_direct_bypass += 1;
                            break;
                        case kFreshHandoffOriginLegacyDirect:
                            two_leg_first_at_next_carryover_origin_legacy_direct += 1;
                            break;
                        default:
                            two_leg_first_at_next_carryover_origin_other += 1;
                            break;
                        }
                        if (queued_optimistic_age >= 0)
                        {
                            if (queued_optimistic_age <= 2)
                            {
                                two_leg_first_at_next_carryover_age_le2 += 1;
                                if (queued_optimistic_origin_bucket ==
                                    kFreshHandoffOriginCarryover)
                                {
                                    if (queued_optimistic_refresh_count <= 1)
                                    {
                                        two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq1 +=
                                            1;
                                    }
                                    else if (queued_optimistic_refresh_count == 2)
                                    {
                                        two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq2 +=
                                            1;
                                    }
                                    else
                                    {
                                        two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_ge3 +=
                                            1;
                                    }
                                    if (queued_optimistic_same_source_goal_refresh_streak >= 2)
                                    {
                                        two_leg_first_at_next_carryover_origin_carryover_age_le2_same_source_goal_refresh_ge2 +=
                                            1;
                                    }
                                    if (queued_optimistic_origin_breakpoint_count > 0)
                                    {
                                        two_leg_first_at_next_carryover_origin_carryover_age_le2_origin_breakpoint +=
                                            1;
                                    }
                                    if (queued_optimistic_previous_origin_bucket ==
                                        kFreshHandoffOriginCarryover)
                                    {
                                        two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_carryover +=
                                            1;
                                    }
                                    else if (queued_optimistic_previous_origin_bucket ==
                                             kFreshHandoffOriginDirectBypass)
                                    {
                                        two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_direct_bypass +=
                                            1;
                                    }
                                    else
                                    {
                                        two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_other +=
                                            1;
                                    }
                                }
                            }
                            else if (queued_optimistic_age <= 5)
                            {
                                two_leg_first_at_next_carryover_age_3_5 += 1;
                            }
                            else if (queued_optimistic_age <= 12)
                            {
                                two_leg_first_at_next_carryover_age_6_12 += 1;
                            }
                            else
                            {
                                two_leg_first_at_next_carryover_age_ge13 += 1;
                            }
                        }
                    }
                    if (candidate.task_frontier_handoff)
                        two_leg_first_at_next_preexisting_frontier_handoff += 1;
                }
                if (!carryover_queued &&
                    !candidate.task_frontier_handoff &&
                    candidate_at_next_location)
                {
                    const bool unopened_nonfinal = unopened_nonfinal_candidate;
                    if (candidate.agent_location != candidate.goal_location)
                    {
                        goal_mismatch_handoffs += 1;
                    }
                    else if (next_index + 1 >=
                             static_cast<int>(task.locations.size()))
                    {
                        no_next_leg_handoffs += 1;
                    }
                    else if (!handoff_has_staged_slack)
                    {
                        blocked_staged_slack_handoffs += 1;
                        if (two_leg_first_candidate)
                            two_leg_first_at_next_blocked_staged_slack += 1;
                        if (unopened_nonfinal)
                            unopened_nonfinal_blocked_staged_slack += 1;
                    }
                    else
                    {
                        frontier_ready_handoffs += 1;
                        if (unopened_nonfinal)
                            unopened_nonfinal_frontier_ready += 1;
                        const int target_index = next_index + 1;
                        const bool opened_task = next_index > 0;
                        const bool final_leg_target =
                            target_index + 1 >=
                            static_cast<int>(task.locations.size());
                        if (!source_handoff_system_ready &&
                            !carryover_promoted_to_fresh)
                        {
                            blocked_system_eta_handoffs += 1;
                            if (two_leg_first_candidate)
                                two_leg_first_at_next_blocked_system_eta += 1;
                            if (unopened_nonfinal)
                                unopened_nonfinal_blocked_system_eta += 1;
                        }
                        else if (dynamic_fresh_handoff_budget_enabled)
                        {
                            LargeInstanceFreshHandoffProposal proposal =
                                build_dynamic_fresh_handoff_proposal(
                                    static_cast<int>(frontier.size()),
                                    agent_id,
                                    task_id,
                                    next_index,
                                    target_index,
                                    task.locations[target_index],
                                    candidate.goal_location);
                            proposal.unopened_nonfinal = unopened_nonfinal;
                            proposal.promoted_from_carryover_system_eta =
                                carryover_promoted_to_fresh;
                            if (opened_task && !final_leg_target)
                            {
                                proposal.origin_bucket =
                                    kFreshHandoffOriginOpenedTask;
                                queue_dynamic_fresh_handoff_pool(
                                    opened_task_fresh_handoff_pool,
                                    std::move(proposal),
                                    opened_task_pool_candidates);
                            }
                            else if (!opened_task && !final_leg_target)
                            {
                                proposal.origin_bucket =
                                    kFreshHandoffOriginUnopenedMiddle;
                                queue_dynamic_fresh_handoff_pool(
                                    unopened_middle_fresh_handoff_pool,
                                    std::move(proposal),
                                    unopened_middle_pool_candidates);
                                if (unopened_nonfinal)
                                    unopened_nonfinal_proposals += 1;
                            }
                            else
                            {
                                proposal.origin_bucket =
                                    kFreshHandoffOriginDirectBypass;
                                proposal.two_leg_first_at_next =
                                    two_leg_first_candidate;
                                if (two_leg_first_candidate)
                                {
                                    two_leg_first_at_next_direct_bypass_candidates += 1;
                                    const int pickup_source_distance =
                                        large_instance_manhattan_distance(
                                            env,
                                            candidate.agent_location,
                                            candidate.goal_location);
                                    two_leg_first_at_next_direct_bypass_score_sum +=
                                        proposal.score;
                                    two_leg_first_at_next_direct_bypass_priority_sum +=
                                        proposal.priority_score;
                                    two_leg_first_at_next_direct_bypass_staged_nonwait_sum +=
                                        proposal.staged_nonwait;
                                    if (pickup_source_distance <= 1)
                                    {
                                        two_leg_first_at_next_direct_bypass_source_distance_le1 += 1;
                                    }
                                    else if (pickup_source_distance <= 3)
                                    {
                                        two_leg_first_at_next_direct_bypass_source_distance_2_3 += 1;
                                    }
                                    else
                                    {
                                        two_leg_first_at_next_direct_bypass_source_distance_ge4 += 1;
                                    }
                                }
                                queue_dynamic_fresh_handoff_pool(
                                    direct_bypass_fresh_handoff_pool,
                                    std::move(proposal),
                                    direct_bypass_pool_candidates);
                                direct_fresh_handoff_bypass += 1;
                                if (opened_task)
                                    direct_opened_bypass += 1;
                                else if (final_leg_target)
                                    direct_final_leg_bypass += 1;
                            }
                        }
                        else
                        {
                            candidate.goal_location = task.locations[target_index];
                            candidate.task_frontier_handoff = true;
                            candidate.task_frontier_two_leg_first_at_next =
                                two_leg_first_candidate;
                            candidate.task_frontier_origin_bucket =
                                kFreshHandoffOriginLegacyDirect;
                            candidate.task_frontier_carryover_age = 0;
                            direct_fresh_handoff_bypass += 1;
                            if (opened_task)
                                direct_opened_bypass += 1;
                            else if (final_leg_target)
                                direct_final_leg_bypass += 1;
                            int refresh_count = 1;
                            int same_source_goal_refresh_streak = 1;
                            int origin_breakpoint_count = 0;
                            int previous_origin_bucket = 0;
                            int last_origin_switch_timestep = -1;
                            int last_origin_switch_from_bucket = 0;
                            int last_origin_switch_same_source_goal = 0;
                            auto optimistic_it =
                                large_instance_optimistic_task_frontiers.find(agent_id);
                            if (optimistic_it !=
                                large_instance_optimistic_task_frontiers.end())
                            {
                                const LargeInstanceOptimisticTaskFrontier& prev =
                                    optimistic_it->second;
                                previous_origin_bucket = prev.origin_bucket;
                                last_origin_switch_timestep =
                                    prev.last_origin_switch_timestep;
                                last_origin_switch_from_bucket =
                                    prev.last_origin_switch_from_bucket;
                                last_origin_switch_same_source_goal =
                                    prev.last_origin_switch_same_source_goal;
                                refresh_count = std::max(1, prev.refresh_count + 1);
                                same_source_goal_refresh_streak =
                                    (prev.task_id == task_id &&
                                     prev.source_goal_location >= 0 &&
                                     prev.source_goal_location ==
                                         candidate.goal_location)
                                        ? std::max(
                                              1,
                                              prev.same_source_goal_refresh_streak +
                                                  1)
                                        : 1;
                                origin_breakpoint_count =
                                    prev.origin_breakpoint_count +
                                    ((prev.origin_bucket > 0 &&
                                      prev.origin_bucket !=
                                          kFreshHandoffOriginLegacyDirect)
                                         ? 1
                                         : 0);
                                if (prev.origin_bucket > 0 &&
                                    prev.origin_bucket !=
                                        kFreshHandoffOriginLegacyDirect)
                                {
                                    last_origin_switch_timestep =
                                        observed_timestep;
                                    last_origin_switch_from_bucket =
                                        prev.origin_bucket;
                                    last_origin_switch_same_source_goal =
                                        (prev.source_goal_location >= 0 &&
                                         prev.source_goal_location ==
                                             candidate.goal_location)
                                            ? 1
                                            : 0;
                                }
                            }
                            candidate.task_frontier_refresh_count = refresh_count;
                            candidate.task_frontier_same_source_goal_refresh_streak =
                                same_source_goal_refresh_streak;
                            candidate.task_frontier_origin_breakpoint_count =
                                origin_breakpoint_count;
                            candidate.task_frontier_previous_origin_bucket =
                                previous_origin_bucket;
                            large_instance_optimistic_task_frontiers[agent_id] = {
                                task_id,
                                next_index,
                                target_index,
                                candidate.goal_location,
                                observed_timestep,
                                observed_timestep + task_frontier_handoff_ttl,
                                0,
                                observed_timestep,
                                kFreshHandoffOriginLegacyDirect,
                                refresh_count,
                                same_source_goal_refresh_streak,
                                origin_breakpoint_count,
                                previous_origin_bucket,
                                last_origin_switch_timestep,
                                last_origin_switch_from_bucket,
                                last_origin_switch_same_source_goal};
                        }
                    }
                }
                else if (dynamic_fresh_handoff_budget_enabled &&
                         unopened_nonfinal_candidate)
                {
                    unopened_nonfinal_not_at_next += 1;
                }

            }
        }
        frontier.push_back(candidate);
    }
    if (dynamic_fresh_handoff_budget_enabled &&
        !carryover_fresh_handoff_pool.empty())
    {
        const auto compare_carryover_pool =
            [task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_enabled,
             task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode_until_timestep,
             task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_until_timestep,
             observed_timestep](
                const LargeInstanceFreshHandoffProposal& lhs,
                const LargeInstanceFreshHandoffProposal& rhs) {
                if (lhs.source_distance != rhs.source_distance)
                    return lhs.source_distance < rhs.source_distance;
                if (lhs.carryover_age != rhs.carryover_age)
                    return lhs.carryover_age < rhs.carryover_age;
                if (lhs.carryover_span != rhs.carryover_span)
                    return lhs.carryover_span < rhs.carryover_span;
                if (task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_enabled &&
                    observed_timestep >
                        task_frontier_handoff_relaxed_final_leg_carryover_target_heading_mode_until_timestep &&
                    (task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_until_timestep <
                         0 ||
                     observed_timestep <=
                         task_frontier_handoff_relaxed_final_leg_carryover_heading_soft_bias_until_timestep) &&
                    lhs.heading_bucket != rhs.heading_bucket)
                {
                    return lhs.heading_bucket < rhs.heading_bucket;
                }
                if (lhs.score != rhs.score)
                    return lhs.score > rhs.score;
                return lhs.agent_id < rhs.agent_id;
            };
        std::sort(
            carryover_fresh_handoff_pool.begin(),
            carryover_fresh_handoff_pool.end(),
            compare_carryover_pool);
        for (const LargeInstanceFreshHandoffProposal& proposal :
             carryover_fresh_handoff_pool)
        {
            if (!commit_dynamic_fresh_handoff_proposal(proposal))
                continue;
            carryover_pool_admitted += 1;
            if (proposal.unopened_nonfinal)
                unopened_nonfinal_admitted += 1;
        }
    }
    if (dynamic_fresh_handoff_budget_enabled &&
        !carryover_relaxed_system_eta_fresh_handoff_pool.empty())
    {
        std::unordered_set<int> carryover_agent_ids;
        std::unordered_set<int> carryover_target_locations;
        std::unordered_set<int> direct_bypass_agent_ids;
        std::unordered_set<int> direct_bypass_target_locations;
        carryover_agent_ids.reserve(carryover_fresh_handoff_pool.size() * 2 + 1);
        carryover_target_locations.reserve(carryover_fresh_handoff_pool.size() * 2 + 1);
        direct_bypass_agent_ids.reserve(direct_bypass_fresh_handoff_pool.size() * 2 + 1);
        direct_bypass_target_locations.reserve(direct_bypass_fresh_handoff_pool.size() * 2 + 1);
        for (const LargeInstanceFreshHandoffProposal& proposal :
             carryover_fresh_handoff_pool)
        {
            carryover_agent_ids.insert(proposal.agent_id);
            carryover_target_locations.insert(proposal.goal_location);
        }
        for (const LargeInstanceFreshHandoffProposal& proposal :
             direct_bypass_fresh_handoff_pool)
        {
            direct_bypass_agent_ids.insert(proposal.agent_id);
            direct_bypass_target_locations.insert(proposal.goal_location);
        }
        for (const LargeInstanceFreshHandoffProposal& proposal :
             carryover_relaxed_system_eta_fresh_handoff_pool)
        {
            const bool overlap_carryover_same_agent =
                carryover_agent_ids.find(proposal.agent_id) !=
                carryover_agent_ids.end();
            const bool overlap_carryover_same_target =
                carryover_target_locations.find(proposal.goal_location) !=
                carryover_target_locations.end();
            const bool overlap_direct_bypass_same_agent =
                direct_bypass_agent_ids.find(proposal.agent_id) !=
                direct_bypass_agent_ids.end();
            const bool overlap_direct_bypass_same_target =
                direct_bypass_target_locations.find(proposal.goal_location) !=
                direct_bypass_target_locations.end();
            if (overlap_carryover_same_agent || overlap_carryover_same_target)
            {
                carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_any +=
                    1;
            }
            if (overlap_carryover_same_agent)
            {
                carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_agent +=
                    1;
            }
            if (overlap_carryover_same_target)
            {
                carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_target +=
                    1;
            }
            if (overlap_direct_bypass_same_agent ||
                overlap_direct_bypass_same_target)
            {
                carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_any +=
                    1;
            }
            if (overlap_direct_bypass_same_agent)
            {
                carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_agent +=
                    1;
            }
            if (overlap_direct_bypass_same_target)
            {
                carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_target +=
                    1;
            }
        }
        const auto compare_carryover_pool =
            [](const LargeInstanceFreshHandoffProposal& lhs,
               const LargeInstanceFreshHandoffProposal& rhs) {
                if (lhs.source_distance != rhs.source_distance)
                    return lhs.source_distance < rhs.source_distance;
                if (lhs.carryover_age != rhs.carryover_age)
                    return lhs.carryover_age < rhs.carryover_age;
                if (lhs.carryover_span != rhs.carryover_span)
                    return lhs.carryover_span < rhs.carryover_span;
                if (lhs.score != rhs.score)
                    return lhs.score > rhs.score;
                return lhs.agent_id < rhs.agent_id;
            };
        std::sort(
            carryover_relaxed_system_eta_fresh_handoff_pool.begin(),
            carryover_relaxed_system_eta_fresh_handoff_pool.end(),
            compare_carryover_pool);
        for (const LargeInstanceFreshHandoffProposal& proposal :
             carryover_relaxed_system_eta_fresh_handoff_pool)
        {
            if (!commit_dynamic_fresh_handoff_proposal(proposal))
                continue;
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted += 1;
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_blocked_cycles_sum +=
                proposal.blocked_source_system_eta_cycles;
            accumulate_relaxed_carryover_score_probe(
                carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_probe,
                proposal);
            if (proposal.heading_bucket == 0)
            {
                carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_forward_aligned_count +=
                    1;
            }
            else if (proposal.heading_bucket == 1)
            {
                carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_single_turn_count +=
                    1;
            }
        }
    }
    if (dynamic_fresh_handoff_budget_enabled &&
        !direct_bypass_fresh_handoff_pool.empty())
    {
        const auto compare_direct_bypass_pool =
            [](const LargeInstanceFreshHandoffProposal& lhs,
               const LargeInstanceFreshHandoffProposal& rhs) {
                if (lhs.promoted_from_carryover_system_eta !=
                    rhs.promoted_from_carryover_system_eta)
                {
                    return lhs.promoted_from_carryover_system_eta >
                           rhs.promoted_from_carryover_system_eta;
                }
                if (lhs.source_distance != rhs.source_distance)
                    return lhs.source_distance < rhs.source_distance;
                if (lhs.score != rhs.score)
                    return lhs.score > rhs.score;
                return lhs.agent_id < rhs.agent_id;
            };
        std::sort(
            direct_bypass_fresh_handoff_pool.begin(),
            direct_bypass_fresh_handoff_pool.end(),
            compare_direct_bypass_pool);
        for (const LargeInstanceFreshHandoffProposal& proposal :
             direct_bypass_fresh_handoff_pool)
        {
            if (!commit_dynamic_fresh_handoff_proposal(proposal))
                continue;
            direct_bypass_pool_admitted += 1;
        }
    }
    if (dynamic_fresh_handoff_budget_enabled &&
        !opened_task_fresh_handoff_pool.empty())
    {
        const auto compare_opened_pool =
            [](const LargeInstanceFreshHandoffProposal& lhs,
               const LargeInstanceFreshHandoffProposal& rhs) {
                if (lhs.score != rhs.score)
                    return lhs.score > rhs.score;
                return lhs.agent_id < rhs.agent_id;
            };
        std::sort(
            opened_task_fresh_handoff_pool.begin(),
            opened_task_fresh_handoff_pool.end(),
            compare_opened_pool);
        for (const LargeInstanceFreshHandoffProposal& proposal :
             opened_task_fresh_handoff_pool)
        {
            if (!commit_dynamic_fresh_handoff_proposal(proposal))
                continue;
            opened_task_pool_admitted += 1;
        }
    }
    if (dynamic_fresh_handoff_budget_enabled &&
        !unopened_middle_fresh_handoff_pool.empty())
    {
        std::unordered_map<int, int> target_counts;
        std::unordered_map<int, int> source_counts;
        target_counts.reserve(unopened_middle_fresh_handoff_pool.size() * 2);
        source_counts.reserve(unopened_middle_fresh_handoff_pool.size() * 2);
        for (const LargeInstanceFreshHandoffProposal& proposal :
             unopened_middle_fresh_handoff_pool)
        {
            target_counts[proposal.goal_location] += 1;
            if (proposal.source_goal_location >= 0)
                source_counts[proposal.source_goal_location] += 1;
        }
        for (LargeInstanceFreshHandoffProposal& proposal :
             unopened_middle_fresh_handoff_pool)
        {
            proposal.target_conflict =
                std::max(0, target_counts[proposal.goal_location] - 1);
            if (proposal.target_conflict > 0)
                unopened_middle_pool_shared_target_candidates += 1;
            unopened_middle_pool_target_conflict_sum += proposal.target_conflict;

            if (proposal.source_goal_location >= 0)
            {
                proposal.source_conflict =
                    std::max(0, source_counts[proposal.source_goal_location] - 1);
            }
            if (proposal.source_conflict > 0)
                unopened_middle_pool_shared_source_candidates += 1;
            unopened_middle_pool_source_conflict_sum += proposal.source_conflict;
        }

        const int budget =
                huge_instance_dynamic_fresh_handoff_budget(
                huge_instance_planner_active_cap(env),
                critical_requesters,
                opened_wait_requesters);
        const int keep =
            std::min(budget, static_cast<int>(unopened_middle_fresh_handoff_pool.size()));
        if (keep > 0)
        {
            const auto compare_proposal =
                [](const LargeInstanceFreshHandoffProposal& lhs,
                   const LargeInstanceFreshHandoffProposal& rhs) {
                    if (lhs.target_conflict != rhs.target_conflict)
                        return lhs.target_conflict < rhs.target_conflict;
                    if (lhs.source_conflict != rhs.source_conflict)
                        return lhs.source_conflict < rhs.source_conflict;
                    if (lhs.score != rhs.score)
                        return lhs.score > rhs.score;
                    return lhs.agent_id < rhs.agent_id;
                };
            std::partial_sort(
                unopened_middle_fresh_handoff_pool.begin(),
                unopened_middle_fresh_handoff_pool.begin() + keep,
                unopened_middle_fresh_handoff_pool.end(),
                compare_proposal);
            for (int index = 0; index < keep; ++index)
            {
                const LargeInstanceFreshHandoffProposal& proposal =
                    unopened_middle_fresh_handoff_pool[index];
                if (!commit_dynamic_fresh_handoff_proposal(proposal))
                    continue;
                unopened_middle_pool_admitted += 1;
                if (proposal.unopened_nonfinal)
                    unopened_nonfinal_admitted += 1;
            }
        }
    }
    if (dynamic_fresh_handoff_budget_enabled)
    {
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_critical_requesters +=
            critical_requesters;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_opened_wait_requesters +=
            opened_wait_requesters;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_optimistic_reused +=
            optimistic_handoffs_reused;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_direct_bypass +=
            direct_fresh_handoff_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_direct_opened_bypass +=
            direct_opened_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_direct_final_leg_bypass +=
            direct_final_leg_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_frontier_ready +=
            frontier_ready_handoffs;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_goal_mismatch +=
            goal_mismatch_handoffs;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_no_next_leg +=
            no_next_leg_handoffs;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_blocked_staged_slack +=
            blocked_staged_slack_handoffs;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_blocked_system_eta +=
            blocked_system_eta_handoffs;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_proposals +=
            dynamic_fresh_handoff_proposals;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_admitted +=
            dynamic_fresh_handoff_admitted;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_rejected +=
            std::max(
                0,
                dynamic_fresh_handoff_proposals -
                    dynamic_fresh_handoff_admitted);
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_requesters +=
            unopened_nonfinal_requesters;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_close_to_next +=
            unopened_nonfinal_close_to_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_requesters_goal_present +=
            unopened_nonfinal_requesters_goal_present;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_requesters_goal_missing +=
            unopened_nonfinal_requesters_goal_missing;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_seen +=
            unopened_nonfinal_seen;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_seen_at_next +=
            unopened_nonfinal_seen_at_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_seen_not_at_next +=
            unopened_nonfinal_seen_not_at_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_carryover_queued +=
            unopened_nonfinal_carryover_queued;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_preexisting_frontier_handoff +=
            unopened_nonfinal_preexisting_frontier_handoff;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_not_at_next +=
            unopened_nonfinal_not_at_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_frontier_ready +=
            unopened_nonfinal_frontier_ready;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_blocked_staged_slack +=
            unopened_nonfinal_blocked_staged_slack;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_blocked_system_eta +=
            unopened_nonfinal_blocked_system_eta;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_proposals +=
            unopened_nonfinal_proposals;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_admitted +=
            unopened_nonfinal_admitted;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_requesters +=
            two_leg_first_requesters;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_close_to_next +=
            two_leg_first_close_to_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next +=
            two_leg_first_at_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_pickup +=
            two_leg_first_goal_pickup;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_delivery +=
            two_leg_first_goal_delivery;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_other +=
            two_leg_first_goal_other;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_delivery_close_to_next +=
            two_leg_first_goal_delivery_close_to_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_delivery_at_next +=
            two_leg_first_goal_delivery_at_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_queued +=
            two_leg_first_at_next_carryover_queued;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover +=
            two_leg_first_at_next_carryover_origin_carryover;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_direct_bypass +=
            two_leg_first_at_next_carryover_origin_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_legacy_direct +=
            two_leg_first_at_next_carryover_origin_legacy_direct;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_other +=
            two_leg_first_at_next_carryover_origin_other;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_le2 +=
            two_leg_first_at_next_carryover_age_le2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_3_5 +=
            two_leg_first_at_next_carryover_age_3_5;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_6_12 +=
            two_leg_first_at_next_carryover_age_6_12;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_ge13 +=
            two_leg_first_at_next_carryover_age_ge13;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq1 +=
            two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq1;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq2 +=
            two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_ge3 +=
            two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_ge3;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_same_source_goal_refresh_ge2 +=
            two_leg_first_at_next_carryover_origin_carryover_age_le2_same_source_goal_refresh_ge2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_origin_breakpoint +=
            two_leg_first_at_next_carryover_origin_carryover_age_le2_origin_breakpoint;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_carryover +=
            two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_carryover;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_direct_bypass +=
            two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_other +=
            two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_other;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_blocked_carryover_origin_carryover_age_le2_prev_direct_bypass +=
            two_leg_first_at_next_blocked_carryover_origin_carryover_age_le2_prev_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_rebuilt_carryover +=
            two_leg_first_at_next_rebuilt_carryover;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_rebuilt_prev_direct_bypass +=
            two_leg_first_at_next_rebuilt_prev_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_score_sum +=
            two_leg_first_at_next_carryover_score_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_priority_sum +=
            two_leg_first_at_next_carryover_priority_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_staged_nonwait_sum +=
            two_leg_first_at_next_carryover_staged_nonwait_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_source_distance_le1 +=
            two_leg_first_at_next_carryover_source_distance_le1;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_source_distance_2_3 +=
            two_leg_first_at_next_carryover_source_distance_2_3;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_source_distance_ge4 +=
            two_leg_first_at_next_carryover_source_distance_ge4;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_preexisting_frontier_handoff +=
            two_leg_first_at_next_preexisting_frontier_handoff;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_blocked_system_eta +=
            two_leg_first_at_next_blocked_system_eta;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_blocked_staged_slack +=
            two_leg_first_at_next_blocked_staged_slack;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_candidates +=
            two_leg_first_at_next_direct_bypass_candidates;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_score_sum +=
            two_leg_first_at_next_direct_bypass_score_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_priority_sum +=
            two_leg_first_at_next_direct_bypass_priority_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_staged_nonwait_sum +=
            two_leg_first_at_next_direct_bypass_staged_nonwait_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_source_distance_le1 +=
            two_leg_first_at_next_direct_bypass_source_distance_le1;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_source_distance_2_3 +=
            two_leg_first_at_next_direct_bypass_source_distance_2_3;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_source_distance_ge4 +=
            two_leg_first_at_next_direct_bypass_source_distance_ge4;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_candidates +=
            carryover_pool_candidates;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_admitted +=
            carryover_pool_admitted;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_staged_slack +=
            carryover_pool_blocked_staged_slack;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta +=
            carryover_pool_blocked_system_eta;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_at_next +=
            carryover_pool_blocked_system_eta_at_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_target_ready +=
            carryover_pool_blocked_system_eta_target_ready;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_direct_bypass_shape +=
            carryover_pool_blocked_system_eta_direct_bypass_shape;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_target_distance_not_worse +=
            carryover_pool_blocked_system_eta_target_distance_not_worse;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_target_distance_worse +=
            carryover_pool_blocked_system_eta_target_distance_worse;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_goal_mismatch +=
            carryover_pool_goal_mismatch;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_stale_age +=
            carryover_pool_stale_age;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_stale_target_span +=
            carryover_pool_stale_target_span;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_stale_source_distance +=
            carryover_pool_stale_source_distance;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_refresh_blocked_stale_round_trip +=
            carryover_pool_refresh_blocked_stale_round_trip;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_blocked_prev_direct_bypass_same_source_goal +=
            carryover_switch_blocked_prev_direct_bypass_same_source_goal;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal +=
            carryover_switch_from_direct_bypass_same_source_goal;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_prev_age_le2 +=
            carryover_switch_from_direct_bypass_same_source_goal_prev_age_le2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_prev_age_3_5 +=
            carryover_switch_from_direct_bypass_same_source_goal_prev_age_3_5;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_prev_age_ge6 +=
            carryover_switch_from_direct_bypass_same_source_goal_prev_age_ge6;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_forward_aligned +=
            carryover_switch_from_direct_bypass_same_source_goal_forward_aligned;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_single_turn +=
            carryover_switch_from_direct_bypass_same_source_goal_single_turn;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_source_distance_le1 +=
            carryover_switch_from_direct_bypass_same_source_goal_source_distance_le1;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_critical +=
            carryover_switch_from_direct_bypass_same_source_goal_critical;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_close_to_next +=
            carryover_switch_from_direct_bypass_same_source_goal_close_to_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_unopened_nonfinal +=
            carryover_switch_from_direct_bypass_same_source_goal_unopened_nonfinal;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_system_eta_promoted_to_fresh +=
            carryover_pool_system_eta_promoted_to_fresh;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidates +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidates;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_score_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_score_probe.score_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_score_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_score_probe.score_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_priority_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_score_probe.priority_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_priority_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_score_probe.priority_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_staged_nonwait_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_score_probe.staged_nonwait_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_staged_nonwait_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_score_probe.staged_nonwait_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_forward_progress +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_forward_progress;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_only +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_only;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_backward_progress +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_backward_progress;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_eq1 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_eq1;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_ge2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_ge2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_relaxed +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_relaxed;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_direct_bypass +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_opened_task +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_opened_task;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_unopened_middle +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_unopened_middle;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_other +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_other;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_refresh_count_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_refresh_count_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_same_source_goal_refresh_ge2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_same_source_goal_refresh_ge2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_origin_breakpoint +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_origin_breakpoint;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_carryover +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_carryover;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_other +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_other;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_blocked_cycles +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_blocked_cycles;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_carryover +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_carryover;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_direct_bypass +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_other +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_other;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_carryover +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_carryover;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_direct_bypass +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_other +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_other;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_stale_round_trip +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_stale_round_trip;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_expired_stale_round_trip +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_expired_stale_round_trip;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_expired_retention_decay +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_expired_retention_decay;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_score +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_score;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_noncritical +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_noncritical;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_not_close +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_not_close;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_critical +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_critical;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_priority +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_priority;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_guided_follow +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_guided_follow;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_close_to_next +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_close_to_next;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_le1 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_le1;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_2_3 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_2_3;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_ge4 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_ge4;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq0 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq0;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq1 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq1;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_span1 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_span1;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_span2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_span2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_span_ge3 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_span_ge3;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_le2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_le2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_3_5 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_3_5;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_ge6 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_ge6;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_on_target_corridor +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_on_target_corridor;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_off_target_corridor +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_off_target_corridor;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_forward_aligned +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_forward_aligned;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_relaxed +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_relaxed;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_direct_bypass +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_opened_task +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_opened_task;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_unopened_middle +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_unopened_middle;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_other +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_other;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_refresh_count_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_refresh_count_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_same_source_goal_refresh_ge2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_same_source_goal_refresh_ge2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_origin_breakpoint +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_origin_breakpoint;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_carryover +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_carryover;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_other +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_other;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_le4 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_le4;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_5_8 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_5_8;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_9_12 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_9_12;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_ge13 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_ge13;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_forward +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_forward;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_single_turn +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_single_turn;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_reverse +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_reverse;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_unknown +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_unknown;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_le2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_le2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_3_5 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_3_5;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_ge6 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_ge6;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_eq0 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_eq0;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_1_2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_1_2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_ge3 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_ge3;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_reverse_turn +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_reverse_turn;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_unknown +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_unknown;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_forward_progress +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_forward_progress;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_only +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_only;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_backward_progress +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_backward_progress;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_eq1 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_eq1;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_ge2 +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_ge2;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_any +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_any;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_agent +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_agent;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_target +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_target;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_any +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_any;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_agent +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_agent;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_target +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_target;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_probe.score_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_priority_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_probe.priority_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_staged_nonwait_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_probe.staged_nonwait_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_critical_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_probe.critical_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_opened_wait_priority_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_probe.opened_wait_priority_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_opened_wait_guided_follow_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_probe.opened_wait_guided_follow_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_close_to_next_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_probe.close_to_next_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_probe.score_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_priority_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_probe.priority_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_staged_nonwait_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_probe.staged_nonwait_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_critical_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_probe.critical_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_opened_wait_priority_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_probe.opened_wait_priority_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_opened_wait_guided_follow_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_probe.opened_wait_guided_follow_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_close_to_next_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_probe.close_to_next_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_probe.score_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_priority_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_probe.priority_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_staged_nonwait_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_probe.staged_nonwait_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_critical_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_probe.critical_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_opened_wait_priority_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_probe.opened_wait_priority_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_opened_wait_guided_follow_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_probe.opened_wait_guided_follow_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_close_to_next_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_probe.close_to_next_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_blocked_cycles_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_blocked_cycles_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_probe.score_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_priority_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_probe.priority_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_staged_nonwait_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_probe.staged_nonwait_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_critical_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_probe.critical_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_opened_wait_priority_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_probe.opened_wait_priority_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_opened_wait_guided_follow_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_probe.opened_wait_guided_follow_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_close_to_next_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_probe.close_to_next_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_forward_aligned_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_forward_aligned_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_single_turn_count +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_single_turn_count;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_blocked_cycles_sum +=
            carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_blocked_cycles_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_direct_bypass_pool_candidates +=
            direct_bypass_pool_candidates;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_direct_bypass_pool_admitted +=
            direct_bypass_pool_admitted;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_opened_task_pool_candidates +=
            opened_task_pool_candidates;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_opened_task_pool_admitted +=
            opened_task_pool_admitted;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_candidates +=
            unopened_middle_pool_candidates;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_admitted +=
            unopened_middle_pool_admitted;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_shared_target_candidates +=
            unopened_middle_pool_shared_target_candidates;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_shared_source_candidates +=
            unopened_middle_pool_shared_source_candidates;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_target_conflict_sum +=
            unopened_middle_pool_target_conflict_sum;
        external_planner_diagnostics_accumulator
            .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_source_conflict_sum +=
            unopened_middle_pool_source_conflict_sum;
    }
    if (task_frontier_handoff_reverse_heading_gate_stdout &&
        task_frontier_handoff_reverse_heading_gate_enabled &&
        observed_timestep % 100 == 0)
    {
        std::cout << "[IRON_HANDOFF_REVERSE_HEADING_GATE]"
                  << " t=" << observed_timestep
                  << " checked=" << reverse_heading_gate_checked
                  << " final_leg=" << reverse_heading_gate_final_leg
                  << " forward=" << reverse_heading_gate_forward
                  << " single_turn=" << reverse_heading_gate_single_turn
                  << " reverse_turn=" << reverse_heading_gate_reverse_turn
                  << " unknown=" << reverse_heading_gate_unknown
                  << " rejected=" << reverse_heading_gate_rejected
                  << " admitted=" << dynamic_fresh_handoff_admitted
                  << std::endl;
    }

    return frontier;
}

int count_initial_active_agents(const SharedEnvironment& env)
{
    int initial_active_agents = 0;
    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        if (agent_id < static_cast<int>(env.goal_locations.size()) &&
            !env.goal_locations[agent_id].empty())
        {
            initial_active_agents += 1;
        }
    }
    return initial_active_agents;
}

bool env_flag_enabled(const char* name, bool default_value)
{
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0')
        return default_value;
    return std::string(value) != "0";
}

bool combined_planner_enabled(const SharedEnvironment& env)
{
    const CombinedTrackProfile::ScenePolicy policy =
        CombinedTrackProfile::scene_policy(env);
    const bool profile_component_enabled =
        CombinedTrackProfile::component_enabled(
            env,
            "LORR_COMBINED_PLANNER_ENABLE",
            CombinedTrackProfile::Component::Planner);
    if (env_flag_enabled("LORR_COMBINED_PROFILE_DIAG", false))
    {
        static int diag_count = 0;
        if (diag_count < 8)
        {
            ++diag_count;
            std::cout << "[LORR_COMBINED_PROFILE]"
                      << " map=" << env.map_name
                      << " agents=" << env.num_of_agents
                      << " profile=" << policy.scene.profile_name
                      << " official=" << policy.scene.official_instance_name
                      << " profile_instance=" << policy.scene.profile_instance_name
                      << " default_planner=" << policy.default_planner_enabled
                      << " component_planner=" << profile_component_enabled
                      << " room_windowed="
                      << room_windowed_primary_subset_repair_enabled(env)
                      << std::endl;
        }
    }
    if (profile_component_enabled)
    {
        return true;
    }
    if (CombinedTrackIronArchitecture::planner_enabled_by_default(env))
    {
        return true;
    }
    return room_windowed_primary_subset_repair_enabled(env);
}

bool env_override_int(const char* name, int& value);

bool planner_benchmark_diag_enabled()
{
    return env_flag_enabled("LORR_ENTRY_TIMING_STDOUT", false);
}

struct IronLongRunPlannerRhythmState
{
    bool initialized = false;
    bool final_interval_emitted = false;
    int next_emit_timestep = 1000;
    int plan_calls = 0;
    long long plan_agents = 0;
    int plan_depth_max = 0;
    long long actionful_slots = 0;
    long long forward_slots = 0;
    long long step0_actionful = 0;
    long long step0_forward = 0;
    std::vector<int> last_task_id_by_agent;
    std::vector<int> last_task_index_by_agent;
    std::vector<int> last_distance_by_agent;
    std::vector<int> stalled_calls_by_agent;
    int active_assigned_agents = 0;
    int opened_assigned_agents = 0;
    int final_leg_assigned_agents = 0;
    int task_age_p50 = 0;
    int task_age_p90 = 0;
    int task_age_max = 0;
    int distance_p50 = 0;
    int distance_p90 = 0;
    int distance_max = 0;
    int stalled_ge_10 = 0;
    int stalled_ge_20 = 0;
    int stalled_ge_50 = 0;
    int distance_improved = 0;
    int distance_flat = 0;
    int distance_worse = 0;
};

std::unordered_map<const SharedEnvironment*, IronLongRunPlannerRhythmState>
    iron_long_run_planner_rhythm_states;

bool iron_long_run_rhythm_diagnostics_enabled(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::IronHarvest))
        return false;
    return CombinedTrackProfile::scene_scoped_env_int_or_default(
               env,
               "LONG_RUN_RHYTHM_DIAGNOSTICS_ENABLE",
               env_flag_enabled(
                   "LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_ENABLE",
                   false)
                   ? 1
                   : 0) != 0;
}

int iron_long_run_rhythm_diagnostics_interval(const SharedEnvironment& env)
{
    int interval = 1000;
    env_override_int("LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_INTERVAL", interval);
    interval = CombinedTrackProfile::scene_scoped_env_int_or_default(
        env,
        "LONG_RUN_RHYTHM_DIAGNOSTICS_INTERVAL",
        interval);
    return std::max(1, interval);
}

int iron_long_run_percentile(std::vector<int>& values, int pct)
{
    if (values.empty())
        return 0;
    std::sort(values.begin(), values.end());
    const int clamped_pct = std::max(0, std::min(100, pct));
    const std::size_t index =
        static_cast<std::size_t>(
            (static_cast<long long>(values.size() - 1) * clamped_pct + 50) /
            100);
    return values[index];
}

void update_iron_long_run_assignment_stall_snapshot(
    const SharedEnvironment& env,
    IronLongRunPlannerRhythmState& state,
    int timestep)
{
    const int agent_count =
        std::min(
            static_cast<int>(env.curr_task_schedule.size()),
            static_cast<int>(env.curr_states.size()));
    if (static_cast<int>(state.last_task_id_by_agent.size()) != agent_count)
    {
        state.last_task_id_by_agent.assign(agent_count, -1);
        state.last_task_index_by_agent.assign(agent_count, -1);
        state.last_distance_by_agent.assign(agent_count, -1);
        state.stalled_calls_by_agent.assign(agent_count, 0);
    }

    std::vector<int> task_ages;
    std::vector<int> distances;
    task_ages.reserve(agent_count);
    distances.reserve(agent_count);
    state.active_assigned_agents = 0;
    state.opened_assigned_agents = 0;
    state.final_leg_assigned_agents = 0;
    state.stalled_ge_10 = 0;
    state.stalled_ge_20 = 0;
    state.stalled_ge_50 = 0;
    state.distance_improved = 0;
    state.distance_flat = 0;
    state.distance_worse = 0;

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
        {
            state.last_task_id_by_agent[agent_id] = -1;
            state.last_task_index_by_agent[agent_id] = -1;
            state.last_distance_by_agent[agent_id] = -1;
            state.stalled_calls_by_agent[agent_id] = 0;
            continue;
        }

        const Task& task = task_it->second;
        if (task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            state.last_task_id_by_agent[agent_id] = -1;
            state.last_task_index_by_agent[agent_id] = -1;
            state.last_distance_by_agent[agent_id] = -1;
            state.stalled_calls_by_agent[agent_id] = 0;
            continue;
        }

        const int target_location = task.locations[task.idx_next_loc];
        const int distance =
            large_instance_manhattan_distance(
                env,
                env.curr_states[agent_id].location,
                target_location);
        const int task_age =
            task.t_revealed >= 0 ? std::max(0, timestep - task.t_revealed) : 0;
        state.active_assigned_agents += 1;
        if (task.idx_next_loc > 0)
            state.opened_assigned_agents += 1;
        if (task.idx_next_loc + 1 >= static_cast<int>(task.locations.size()))
            state.final_leg_assigned_agents += 1;
        task_ages.push_back(task_age);
        distances.push_back(distance);

        const bool same_frontier =
            state.last_task_id_by_agent[agent_id] == task_id &&
            state.last_task_index_by_agent[agent_id] == task.idx_next_loc &&
            state.last_distance_by_agent[agent_id] >= 0;
        if (same_frontier)
        {
            const int previous_distance = state.last_distance_by_agent[agent_id];
            if (distance < previous_distance)
            {
                state.stalled_calls_by_agent[agent_id] = 0;
                state.distance_improved += 1;
            }
            else
            {
                state.stalled_calls_by_agent[agent_id] += 1;
                if (distance == previous_distance)
                    state.distance_flat += 1;
                else
                    state.distance_worse += 1;
            }
        }
        else
        {
            state.stalled_calls_by_agent[agent_id] = 0;
        }

        const int stalled_calls = state.stalled_calls_by_agent[agent_id];
        if (stalled_calls >= 10)
            state.stalled_ge_10 += 1;
        if (stalled_calls >= 20)
            state.stalled_ge_20 += 1;
        if (stalled_calls >= 50)
            state.stalled_ge_50 += 1;

        state.last_task_id_by_agent[agent_id] = task_id;
        state.last_task_index_by_agent[agent_id] = task.idx_next_loc;
        state.last_distance_by_agent[agent_id] = distance;
    }

    state.task_age_p50 = iron_long_run_percentile(task_ages, 50);
    state.task_age_p90 = iron_long_run_percentile(task_ages, 90);
    state.task_age_max = task_ages.empty() ? 0 : task_ages.back();
    state.distance_p50 = iron_long_run_percentile(distances, 50);
    state.distance_p90 = iron_long_run_percentile(distances, 90);
    state.distance_max = distances.empty() ? 0 : distances.back();
}

void emit_iron_long_run_planner_rhythm_if_due(
    const SharedEnvironment& env,
    const std::vector<std::vector<Action>>& actions,
    int initial_active_agents,
    bool bounded_window_expired,
    const char* mode)
{
    if (!iron_long_run_rhythm_diagnostics_enabled(env))
        return;

    const int timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    const int interval = iron_long_run_rhythm_diagnostics_interval(env);
    IronLongRunPlannerRhythmState& state =
        iron_long_run_planner_rhythm_states[&env];
    if (!state.initialized)
    {
        state.initialized = true;
        state.next_emit_timestep = interval;
    }
    update_iron_long_run_assignment_stall_snapshot(env, state, timestep);

    int observed_plan_agents = 0;
    int observed_plan_depth_max = 0;
    int observed_actionful_slots = 0;
    int observed_forward_slots = 0;
    int observed_step0_actionful = 0;
    int observed_step0_forward = 0;
    for (const std::vector<Action>& agent_actions : actions)
    {
        if (agent_actions.empty())
            continue;
        observed_plan_agents += 1;
        observed_plan_depth_max =
            std::max(
                observed_plan_depth_max,
                static_cast<int>(agent_actions.size()));
        for (std::size_t step = 0; step < agent_actions.size(); ++step)
        {
            const Action action = agent_actions[step];
            if (action != Action::W)
            {
                observed_actionful_slots += 1;
                if (step == 0)
                    observed_step0_actionful += 1;
            }
            if (action == Action::FW)
            {
                observed_forward_slots += 1;
                if (step == 0)
                    observed_step0_forward += 1;
            }
        }
    }
    if (observed_plan_agents > 0)
    {
        state.plan_calls += 1;
        state.plan_agents += observed_plan_agents;
        state.plan_depth_max =
            std::max(state.plan_depth_max, observed_plan_depth_max);
        state.actionful_slots += observed_actionful_slots;
        state.forward_slots += observed_forward_slots;
        state.step0_actionful += observed_step0_actionful;
        state.step0_forward += observed_step0_forward;
    }

    while (timestep >= state.next_emit_timestep)
    {
        const int interval_end = state.next_emit_timestep;
        std::cout << "[LORR_IRON_LONG_RUN_RHYTHM]"
                  << " source=planner"
                  << " mode=" << mode
                  << " timestep=" << timestep
                  << " interval_start="
                  << (state.next_emit_timestep - interval)
                  << " interval_end=" << interval_end
                  << " cumulative_finished=unavailable"
                  << " task_pool_size="
                  << static_cast<int>(env.task_pool.size())
                  << " active_agents=" << initial_active_agents
                  << " bounded_window_expired="
                  << (bounded_window_expired ? 1 : 0)
                  << " bounded_max_timestep="
                  << huge_instance_bounded_planner_max_timestep(env)
                  << " plan_calls=" << state.plan_calls
                  << " plan_agents=" << state.plan_agents
                  << " plan_depth_max=" << state.plan_depth_max
                  << " actionful_slots=" << state.actionful_slots
                  << " forward_slots=" << state.forward_slots
                  << " step0_actionful=" << state.step0_actionful
                  << " step0_forward=" << state.step0_forward
                  << " active_assigned_agents="
                  << state.active_assigned_agents
                  << " opened_assigned_agents="
                  << state.opened_assigned_agents
                  << " final_leg_assigned_agents="
                  << state.final_leg_assigned_agents
                  << " task_age_p50=" << state.task_age_p50
                  << " task_age_p90=" << state.task_age_p90
                  << " task_age_max=" << state.task_age_max
                  << " distance_p50=" << state.distance_p50
                  << " distance_p90=" << state.distance_p90
                  << " distance_max=" << state.distance_max
                  << " stalled_ge_10=" << state.stalled_ge_10
                  << " stalled_ge_20=" << state.stalled_ge_20
                  << " stalled_ge_50=" << state.stalled_ge_50
                  << " distance_improved=" << state.distance_improved
                  << " distance_flat=" << state.distance_flat
                  << " distance_worse=" << state.distance_worse
                  << std::endl;
        state.next_emit_timestep += interval;
        state.plan_calls = 0;
        state.plan_agents = 0;
        state.plan_depth_max = 0;
        state.actionful_slots = 0;
        state.forward_slots = 0;
        state.step0_actionful = 0;
        state.step0_forward = 0;
    }
}

bool planner_debug_markers_enabled()
{
    if (env_flag_enabled("LORR_DEBUG_DIAGNOSTICS", false))
        return true;
    return env_flag_enabled("LORR_CUDA_DEBUG_MARKERS", false);
}

int observed_timestep(const SharedEnvironment& env)
{
    return env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
}

bool iron_observed_mid_or_long_phase(const SharedEnvironment& env)
{
    const int now = observed_timestep(env);
    return (now >= 6000 && now <= 7000) || now >= 10000;
}

bool huge_instance_safe_wait_mode(const SharedEnvironment& env)
{
    return env.num_of_agents >= 5000 && env.map.size() >= 1000000;
}

std::string lower_map_name_for_huge_profile(const SharedEnvironment& env)
{
    std::string name = env.map_name;
    std::transform(
        name.begin(),
        name.end(),
        name.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return name;
}

bool is_large_warehouse_planner_instance(const SharedEnvironment& env)
{
    return env.num_of_agents >= 1000 &&
           CombinedTrackProfile::scene_matches_profile(
               env,
               CombinedTrackProfile::SceneProfile::Warehouse);
}

bool large_warehouse_experimental_planner_enabled(const SharedEnvironment& env)
{
    if (!is_large_warehouse_planner_instance(env))
        return true;
    return env_scoped_flag_enabled(env, "EXPERIMENTAL_PLANNER_ENABLE", false);
}

HugeInstancePhasePolicy select_huge_instance_phase_policy(
    const SharedEnvironment& env)
{
    HugeInstancePhasePolicy policy;
    if (!huge_instance_safe_wait_mode(env))
        return policy;

    if (CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::IronHarvest))
    {
        policy.kind = HugeInstancePhasePolicyKind::iron_harvest;
        policy.bounded_planner_max_timestep_default =
            CombinedTrackIronArchitecture::enabled(env)
                ? CombinedTrackIronArchitecture::rolling_horizon_window(env)
                : 50;
        policy.bounded_window_fallback_to_default_default = true;
        policy.task_frontier_handoff_enabled_default = true;
        return policy;
    }

    if (CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Warehouse) &&
        large_warehouse_experimental_planner_enabled(env))
    {
        policy.kind = HugeInstancePhasePolicyKind::warehouse_early_bounded;
        policy.bounded_planner_max_timestep_default = 1;
        policy.bounded_window_fallback_to_default_default = true;
        policy.task_frontier_handoff_enabled_default = true;
        policy.task_frontier_handoff_relaxed_until_timestep = 100;
        policy.task_frontier_handoff_relaxed_max_staged_nonwait = -1;
        policy.task_frontier_handoff_steady_max_staged_nonwait = 5;
    }
    return policy;
}

HugeInstanceProfile select_huge_instance_profile(const SharedEnvironment& env)
{
    if (huge_instance_safe_wait_mode(env) &&
        CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::IronHarvest))
    {
        return HugeInstanceProfile::iron_harvest;
    }
    return HugeInstanceProfile::generic;
}

bool is_iron_harvest_planner_instance(const SharedEnvironment& env)
{
    return select_huge_instance_profile(env) == HugeInstanceProfile::iron_harvest;
}

bool iron_harvest_experimental_planner_enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return true;
    if (CombinedTrackIronArchitecture::planner_enabled_by_default(env))
        return true;
    return env_scoped_flag_enabled(env, "EXPERIMENTAL_PLANNER_ENABLE", false);
}

bool is_game_planner_instance(const SharedEnvironment& env)
{
    return CombinedTrackProfile::scene_matches_profile(
        env,
        CombinedTrackProfile::SceneProfile::Game);
}

bool game_experimental_planner_enabled(const SharedEnvironment& env)
{
    if (!is_game_planner_instance(env))
        return true;
    return env_scoped_flag_enabled(env, "EXPERIMENTAL_PLANNER_ENABLE", false);
}

bool orz_flowcap_wrapper_enabled(const SharedEnvironment& env)
{
    if (!is_game_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "ORZ_FLOWCAP_PLANNER_ENABLE",
        env_flag_enabled("LORR_ORZ_FLOWCAP_PLANNER_ENABLE", false));
}

int orz_flow_budget_cap_ms(const SharedEnvironment& env)
{
    int value = 820;
    env_override_int("LORR_ORZ_FLOW_BUDGET_CAP_MS", value);
    env_scoped_override_int(env, "ORZ_FLOW_BUDGET_CAP_MS", value);
    if (value < 0)
        return -1;
    return std::min(2000, value);
}

int orz_staged_flow_budget_cap_ms(
    const SharedEnvironment& env,
    int base_cap_ms)
{
    if (base_cap_ms < 0)
        return base_cap_ms;

    int early_cap_ms = base_cap_ms;
    bool has_early_cap =
        env_override_int("LORR_ORZ_FLOW_BUDGET_EARLY_CAP_MS", early_cap_ms);
    has_early_cap =
        env_scoped_override_int(env, "ORZ_FLOW_BUDGET_EARLY_CAP_MS", early_cap_ms) ||
        has_early_cap;
    if (!has_early_cap)
        return base_cap_ms;

    int early_end_timestep = 1000;
    env_override_int(
        "LORR_ORZ_FLOW_BUDGET_EARLY_END_TIMESTEP",
        early_end_timestep);
    env_scoped_override_int(
        env,
        "ORZ_FLOW_BUDGET_EARLY_END_TIMESTEP",
        early_end_timestep);
    if (early_end_timestep < 0 ||
        observed_timestep(env) > early_end_timestep)
    {
        return base_cap_ms;
    }

    if (early_cap_ms < 0)
        return -1;
    return std::min(2000, early_cap_ms);
}

struct OrzFlowcapAdaptiveState
{
    bool initialized = false;
    int cap_ms = 820;
    int low_headroom_streak = 0;
    int high_headroom_streak = 0;
};

OrzFlowcapAdaptiveState orz_flowcap_adaptive_state;

bool orz_flowcap_adaptive_enabled(const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "ORZ_FLOWCAP_ADAPTIVE_ENABLE",
        env_flag_enabled("LORR_ORZ_FLOWCAP_ADAPTIVE_ENABLE", false));
}

int orz_flowcap_adaptive_min_ms(const SharedEnvironment& env)
{
    int value = 820;
    env_override_int("LORR_ORZ_FLOWCAP_ADAPTIVE_MIN_MS", value);
    env_scoped_override_int(env, "ORZ_FLOWCAP_ADAPTIVE_MIN_MS", value);
    return std::max(0, std::min(2000, value));
}

int orz_flowcap_adaptive_max_ms(const SharedEnvironment& env)
{
    int value = 860;
    env_override_int("LORR_ORZ_FLOWCAP_ADAPTIVE_MAX_MS", value);
    env_scoped_override_int(env, "ORZ_FLOWCAP_ADAPTIVE_MAX_MS", value);
    return std::max(0, std::min(2000, value));
}

int orz_flowcap_adaptive_step_ms(const SharedEnvironment& env)
{
    int value = 20;
    env_override_int("LORR_ORZ_FLOWCAP_ADAPTIVE_STEP_MS", value);
    env_scoped_override_int(env, "ORZ_FLOWCAP_ADAPTIVE_STEP_MS", value);
    return std::max(1, std::min(200, value));
}

int orz_flowcap_adaptive_low_headroom_ms(const SharedEnvironment& env)
{
    int value = 25;
    env_override_int("LORR_ORZ_FLOWCAP_ADAPTIVE_LOW_HEADROOM_MS", value);
    env_scoped_override_int(env, "ORZ_FLOWCAP_ADAPTIVE_LOW_HEADROOM_MS", value);
    return std::max(0, std::min(500, value));
}

int orz_flowcap_adaptive_high_headroom_ms(const SharedEnvironment& env)
{
    int value = 80;
    env_override_int("LORR_ORZ_FLOWCAP_ADAPTIVE_HIGH_HEADROOM_MS", value);
    env_scoped_override_int(env, "ORZ_FLOWCAP_ADAPTIVE_HIGH_HEADROOM_MS", value);
    return std::max(0, std::min(500, value));
}

int orz_flowcap_adaptive_high_headroom_streak(const SharedEnvironment& env)
{
    int value = 3;
    env_override_int("LORR_ORZ_FLOWCAP_ADAPTIVE_HIGH_HEADROOM_STREAK", value);
    env_scoped_override_int(env, "ORZ_FLOWCAP_ADAPTIVE_HIGH_HEADROOM_STREAK", value);
    return std::max(1, std::min(20, value));
}

void reset_orz_flowcap_adaptive_state(int base_cap_ms)
{
    orz_flowcap_adaptive_state = {};
    orz_flowcap_adaptive_state.cap_ms = base_cap_ms;
}

int orz_effective_flow_budget_cap_ms(
    const SharedEnvironment& env,
    int base_cap_ms)
{
    if (!orz_flowcap_adaptive_enabled(env) || base_cap_ms < 0)
        return base_cap_ms;

    const int min_cap = orz_flowcap_adaptive_min_ms(env);
    const int max_cap = std::max(min_cap, orz_flowcap_adaptive_max_ms(env));
    const int clamped_base = std::max(min_cap, std::min(max_cap, base_cap_ms));
    if (!orz_flowcap_adaptive_state.initialized)
    {
        orz_flowcap_adaptive_state.initialized = true;
        orz_flowcap_adaptive_state.cap_ms = clamped_base;
    }
    orz_flowcap_adaptive_state.cap_ms =
        std::max(min_cap, std::min(max_cap, orz_flowcap_adaptive_state.cap_ms));
    return orz_flowcap_adaptive_state.cap_ms;
}

void update_orz_flowcap_adaptive_state(
    const SharedEnvironment& env,
    int base_cap_ms,
    int effective_cap_ms,
    int uncapped_limit_ms,
    int capped_limit_ms,
    int elapsed_ms)
{
    if (!orz_flowcap_adaptive_enabled(env) ||
        base_cap_ms < 0 ||
        effective_cap_ms < 0)
    {
        return;
    }

    const int min_cap = orz_flowcap_adaptive_min_ms(env);
    const int max_cap = std::max(min_cap, orz_flowcap_adaptive_max_ms(env));
    const int step = orz_flowcap_adaptive_step_ms(env);
    const int low_headroom = orz_flowcap_adaptive_low_headroom_ms(env);
    const int high_headroom = orz_flowcap_adaptive_high_headroom_ms(env);
    const int high_streak_required =
        orz_flowcap_adaptive_high_headroom_streak(env);
    const int uncapped_headroom = uncapped_limit_ms - elapsed_ms;
    const int capped_headroom = capped_limit_ms - elapsed_ms;

    if (uncapped_headroom <= low_headroom || capped_headroom <= 0)
    {
        orz_flowcap_adaptive_state.low_headroom_streak += 1;
        orz_flowcap_adaptive_state.high_headroom_streak = 0;
        orz_flowcap_adaptive_state.cap_ms =
            std::max(min_cap, effective_cap_ms - step);
        LORR_PROFILE_COUNT("combined.planner.orz_flowcap_adaptive_tighten");
        return;
    }

    orz_flowcap_adaptive_state.low_headroom_streak = 0;
    if (uncapped_headroom >= high_headroom)
    {
        orz_flowcap_adaptive_state.high_headroom_streak += 1;
        if (orz_flowcap_adaptive_state.high_headroom_streak >=
            high_streak_required)
        {
            orz_flowcap_adaptive_state.cap_ms =
                std::min(max_cap, effective_cap_ms + step);
            orz_flowcap_adaptive_state.high_headroom_streak = 0;
            LORR_PROFILE_COUNT("combined.planner.orz_flowcap_adaptive_relax");
        }
    }
    else
    {
        orz_flowcap_adaptive_state.high_headroom_streak = 0;
        orz_flowcap_adaptive_state.cap_ms =
            std::max(min_cap, std::min(max_cap, effective_cap_ms));
    }
}

int default_planner_limit_for_flow_budget_cap(
    const SharedEnvironment& env,
    int limit,
    int min_plan_steps,
    int flow_budget_cap_ms)
{
    if (flow_budget_cap_ms < 0)
        return limit;

    int pibt_time =
        DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS * env.num_of_agents / 100;
    if (pibt_time <= 0)
        pibt_time = 1;
    const int pibt_reserved_ms =
        std::max(DefaultPlanner::MIN_PIBT_TIME, pibt_time * min_plan_steps);
    const int capped_limit =
        flow_budget_cap_ms +
        pibt_reserved_ms +
        DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE;
    return std::min(limit, capped_limit);
}

int city_default_planner_flow_budget_cap_ms(const SharedEnvironment& env)
{
    if (CombinedTrackProfile::scene_profile_name(env) != "city" ||
        env.map.size() < 32768)
    {
        return -1;
    }

    int value = 720;
    env_override_int("LORR_CITY_PLANNER_FLOW_BUDGET_CAP_MS", value);
    if (value < 0)
        return -1;
    return std::min(2000, value);
}

bool huge_instance_iron_harvest_profile_active()
{
    return active_huge_instance_profile == HugeInstanceProfile::iron_harvest;
}

bool huge_instance_bounded_planner_enabled()
{
    return env_flag_enabled("LORR_HUGE_BOUNDED_PLANNER_ENABLE", true);
}

int huge_instance_bounded_planner_max_timestep(const SharedEnvironment& env)
{
    int value =
        select_huge_instance_phase_policy(env).bounded_planner_max_timestep_default;
    env_override_int("LORR_HUGE_BOUNDED_PLANNER_MAX_TIMESTEP", value);
    return value;
}

bool huge_instance_bounded_planner_window_expired(
    const SharedEnvironment& env)
{
    const int max_timestep = huge_instance_bounded_planner_max_timestep(env);
    return max_timestep >= 0 && observed_timestep(env) > max_timestep;
}

bool huge_instance_bounded_window_fallback_to_default_enabled(
    const SharedEnvironment& env)
{
    return env_flag_enabled(
        "LORR_HUGE_BOUNDED_WINDOW_FALLBACK_TO_DEFAULT",
        select_huge_instance_phase_policy(env)
            .bounded_window_fallback_to_default_default);
}

int huge_instance_bounded_window_default_fallback_limit_ms(
    const SharedEnvironment& env)
{
    int value = -1;
    env_override_int(
        "LORR_HUGE_BOUNDED_WINDOW_DEFAULT_FALLBACK_LIMIT_MS",
        value);
    if (value < 0)
        return -1;
    int until_timestep = -1;
    env_override_int(
        "LORR_HUGE_BOUNDED_WINDOW_DEFAULT_FALLBACK_LIMIT_UNTIL_TIMESTEP",
        until_timestep);
    if (until_timestep >= 0 && observed_timestep(env) > until_timestep)
        return -1;
    return std::max(1, std::min(2000, value));
}

int iron_default_fallback_num_steps(
    const SharedEnvironment& env,
    int min_plan_steps)
{
    int value = 0;
    env_override_int("LORR_IRON_DEFAULT_FALLBACK_NUM_STEPS", value);
    value = CombinedTrackProfile::scene_scoped_env_int_or_default(
        env,
        "DEFAULT_FALLBACK_NUM_STEPS",
        value);
    if (value <= 0)
        return std::max(1, min_plan_steps);
    return std::max(1, std::min(16, value));
}

bool iron_default_fallback_final_leg_turn_repair_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "DEFAULT_FALLBACK_FINAL_LEG_TURN_REPAIR_ENABLE",
        env_flag_enabled(
            "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_TURN_REPAIR_ENABLE",
            false));
}

int iron_default_fallback_final_leg_turn_repair_budget(
    const SharedEnvironment& env)
{
    int value = 32;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_TURN_REPAIR_BUDGET",
        value);
    return std::max(0, std::min(512, value));
}

int iron_default_fallback_final_leg_turn_repair_min_distance(
    const SharedEnvironment& env)
{
    int value = 32;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_TURN_REPAIR_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int apply_iron_default_fallback_final_leg_turn_repair(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_default_fallback_final_leg_turn_repair_enabled(env))
        return 0;

    const int budget =
        iron_default_fallback_final_leg_turn_repair_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int min_distance =
        iron_default_fallback_final_leg_turn_repair_min_distance(env);
    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    int repaired = 0;
    int candidates = 0;
    for (int agent_id = 0; agent_id < agent_count && repaired < budget; ++agent_id)
    {
        if (actions[agent_id].empty() || actions[agent_id][0] != Action::W)
            continue;

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;

        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
            continue;

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (current_distance < min_distance)
            continue;

        candidates += 1;
        int best_location = -1;
        int best_distance = current_distance;
        const int deltas[4] = {1, env.cols, -1, -env.cols};
        for (int delta : deltas)
        {
            const int next_location = state.location + delta;
            if (next_location < 0 ||
                next_location >= static_cast<int>(env.map.size()) ||
                !DefaultPlanner::validateMove(
                    state.location,
                    next_location,
                    &env))
            {
                continue;
            }
            const int distance =
                large_instance_manhattan_distance(
                    env,
                    next_location,
                    target_location);
            if (distance < best_distance)
            {
                best_distance = distance;
                best_location = next_location;
            }
        }
        if (best_location < 0)
            continue;

        Action repair_action = Action::W;
        if (!try_resolve_action_for_next_location(
                state,
                best_location,
                env,
                repair_action) ||
            repair_action == Action::W ||
            repair_action == Action::FW)
        {
            continue;
        }

        actions[agent_id][0] = repair_action;
        repaired += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_turn_repair_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_turn_repair_applied",
        repaired);
    return repaired;
}

bool iron_default_fallback_final_leg_safe_forward_repair_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_ENABLE",
        env_flag_enabled(
            "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_ENABLE",
            CombinedTrackIronArchitecture::
                default_fallback_safe_forward_repair_enabled(env)));
}

int iron_default_fallback_final_leg_safe_forward_repair_budget(
    const SharedEnvironment& env)
{
    int value = CombinedTrackIronArchitecture::
        default_fallback_safe_forward_repair_budget(env);
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_BUDGET",
        value);
    return std::max(0, std::min(512, value));
}

int iron_default_fallback_final_leg_safe_forward_repair_min_distance(
    const SharedEnvironment& env)
{
    int value = CombinedTrackIronArchitecture::
        default_fallback_safe_forward_repair_min_distance(env);
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_default_fallback_final_leg_safe_forward_repair_start_timestep(
    const SharedEnvironment& env)
{
    int value = 0;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_SAFE_FORWARD_REPAIR_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int apply_iron_default_fallback_final_leg_safe_forward_repair(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_default_fallback_final_leg_safe_forward_repair_enabled(env))
        return 0;

    const int start_timestep =
        iron_default_fallback_final_leg_safe_forward_repair_start_timestep(env);
    if (env.curr_timestep < start_timestep)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_default_fallback_final_leg_safe_forward_repair_start_gate_skipped");
        return 0;
    }

    const int budget =
        iron_default_fallback_final_leg_safe_forward_repair_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    std::unordered_set<int> current_occupied;
    current_occupied.reserve(env.curr_states.size() * 2 + 1);
    std::unordered_map<int, int> planned_next_counts;
    planned_next_counts.reserve(env.curr_states.size() * 2 + 1);
    std::unordered_set<std::uint64_t> planned_edges;
    planned_edges.reserve(env.curr_states.size() * 2 + 1);
    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        current_occupied.insert(state.location);
        const Action action =
            actions[agent_id].empty() ? Action::W : actions[agent_id][0];
        const State next_state = rollout_next_state_simple(state, action, env);
        planned_next_counts[next_state.location] += 1;
        if (next_state.location != state.location)
            planned_edges.insert(edge_key(state.location, next_state.location));
    }

    const int min_distance =
        iron_default_fallback_final_leg_safe_forward_repair_min_distance(env);
    int candidates = 0;
    int rejected_current_occupied = 0;
    int rejected_planned_next = 0;
    int rejected_reverse_edge = 0;
    int repaired = 0;
    for (int agent_id = 0; agent_id < agent_count && repaired < budget; ++agent_id)
    {
        if (actions[agent_id].empty() || actions[agent_id][0] != Action::W)
            continue;

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;

        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
            continue;

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (current_distance < min_distance)
            continue;

        const State forward_state =
            rollout_next_state_simple(state, Action::FW, env);
        if (forward_state.location == state.location)
            continue;

        const int forward_distance =
            large_instance_manhattan_distance(
                env,
                forward_state.location,
                target_location);
        if (forward_distance >= current_distance)
            continue;

        candidates += 1;
        if (current_occupied.find(forward_state.location) !=
            current_occupied.end())
        {
            rejected_current_occupied += 1;
            continue;
        }
        const auto next_count_it =
            planned_next_counts.find(forward_state.location);
        if (next_count_it != planned_next_counts.end() &&
            next_count_it->second > 0)
        {
            rejected_planned_next += 1;
            continue;
        }
        if (planned_edges.find(
                edge_key(forward_state.location, state.location)) !=
            planned_edges.end())
        {
            rejected_reverse_edge += 1;
            continue;
        }

        actions[agent_id][0] = Action::FW;
        planned_next_counts[state.location] -= 1;
        planned_next_counts[forward_state.location] += 1;
        planned_edges.insert(edge_key(state.location, forward_state.location));
        repaired += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_safe_forward_repair_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_safe_forward_repair_rejected_current_occupied",
        rejected_current_occupied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_safe_forward_repair_rejected_planned_next",
        rejected_planned_next);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_safe_forward_repair_rejected_reverse_edge",
        rejected_reverse_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_safe_forward_repair_applied",
        repaired);
    return repaired;
}

bool iron_default_fallback_wait_classification_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "DEFAULT_FALLBACK_WAIT_CLASSIFICATION_ENABLE",
        env_flag_enabled(
            "LORR_IRON_DEFAULT_FALLBACK_WAIT_CLASSIFICATION_ENABLE",
            false));
}

void record_iron_default_fallback_wait_classification(
    const SharedEnvironment& env,
    const std::vector<std::vector<Action>>& actions)
{
    if (!iron_default_fallback_wait_classification_enabled(env))
        return;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    std::unordered_set<int> occupied_locations;
    occupied_locations.reserve(env.curr_states.size() * 2 + 1);
    for (const State& state : env.curr_states)
    {
        if (state.location >= 0)
            occupied_locations.insert(state.location);
    }

    int wait_agents = 0;
    int assigned_wait = 0;
    int unassigned_wait = 0;
    int opened_wait = 0;
    int final_leg_wait = 0;
    int unopened_wait = 0;
    int at_target_wait = 0;
    int invalid_target_wait = 0;
    int no_improving_neighbor_wait = 0;
    int improving_turn_wait = 0;
    int improving_forward_wait = 0;
    int improving_forward_occupied_wait = 0;
    int improving_forward_free_wait = 0;
    int staged_nonwait_wait = 0;
    int final_leg_distance_ge_64 = 0;
    int final_leg_distance_ge_128 = 0;
    int final_leg_distance_ge_256 = 0;

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        if (actions[agent_id].empty() || actions[agent_id][0] != Action::W)
            continue;

        wait_agents += 1;
        if (large_instance_agent_staged_nonwait_count(env, agent_id, 0) > 0)
            staged_nonwait_wait += 1;

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
        {
            unassigned_wait += 1;
            continue;
        }

        assigned_wait += 1;
        const Task& task = task_it->second;
        if (task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            invalid_target_wait += 1;
            continue;
        }

        if (task.idx_next_loc > 0)
            opened_wait += 1;
        else
            unopened_wait += 1;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (final_leg)
            final_leg_wait += 1;

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (current_distance == 0)
        {
            at_target_wait += 1;
            continue;
        }
        if (final_leg)
        {
            if (current_distance >= 64)
                final_leg_distance_ge_64 += 1;
            if (current_distance >= 128)
                final_leg_distance_ge_128 += 1;
            if (current_distance >= 256)
                final_leg_distance_ge_256 += 1;
        }

        int best_location = -1;
        int best_distance = current_distance;
        const int deltas[4] = {1, env.cols, -1, -env.cols};
        for (int delta : deltas)
        {
            const int next_location = state.location + delta;
            if (next_location < 0 ||
                next_location >= static_cast<int>(env.map.size()) ||
                !DefaultPlanner::validateMove(
                    state.location,
                    next_location,
                    &env))
            {
                continue;
            }
            const int distance =
                large_instance_manhattan_distance(
                    env,
                    next_location,
                    target_location);
            if (distance < best_distance)
            {
                best_distance = distance;
                best_location = next_location;
            }
        }

        if (best_location < 0)
        {
            no_improving_neighbor_wait += 1;
            continue;
        }

        Action best_action = Action::W;
        if (!try_resolve_action_for_next_location(
                state,
                best_location,
                env,
                best_action) ||
            best_action == Action::W)
        {
            no_improving_neighbor_wait += 1;
            continue;
        }
        if (best_action == Action::FW)
        {
            improving_forward_wait += 1;
            if (occupied_locations.find(best_location) !=
                occupied_locations.end())
            {
                improving_forward_occupied_wait += 1;
            }
            else
            {
                improving_forward_free_wait += 1;
            }
        }
        else
        {
            improving_turn_wait += 1;
        }
    }

    int emit_interval = 100;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_WAIT_CLASSIFICATION_INTERVAL",
        emit_interval);
    emit_interval = std::max(1, std::min(10000, emit_interval));
    const int timestep = observed_timestep(env);
    if (timestep % emit_interval == 0)
    {
        std::cout << "[LORR_IRON_DEFAULT_FALLBACK_WAIT]"
                  << " timestep=" << timestep
                  << " planner_cycle=" << current_planner_cycle_value
                  << " wait_agents=" << wait_agents
                  << " assigned_wait=" << assigned_wait
                  << " unassigned_wait=" << unassigned_wait
                  << " opened_wait=" << opened_wait
                  << " unopened_wait=" << unopened_wait
                  << " final_leg_wait=" << final_leg_wait
                  << " at_target_wait=" << at_target_wait
                  << " invalid_target_wait=" << invalid_target_wait
                  << " no_improving_neighbor_wait="
                  << no_improving_neighbor_wait
                  << " improving_turn_wait=" << improving_turn_wait
                  << " improving_forward_wait=" << improving_forward_wait
                  << " improving_forward_occupied_wait="
                  << improving_forward_occupied_wait
                  << " improving_forward_free_wait="
                  << improving_forward_free_wait
                  << " staged_nonwait_wait=" << staged_nonwait_wait
                  << " final_leg_distance_ge_64="
                  << final_leg_distance_ge_64
                  << " final_leg_distance_ge_128="
                  << final_leg_distance_ge_128
                  << " final_leg_distance_ge_256="
                  << final_leg_distance_ge_256
                  << std::endl;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_wait_agents",
        wait_agents);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_assigned_wait",
        assigned_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_unassigned_wait",
        unassigned_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_opened_wait",
        opened_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_final_leg_wait",
        final_leg_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_unopened_wait",
        unopened_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_at_target_wait",
        at_target_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_invalid_target_wait",
        invalid_target_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_no_improving_neighbor_wait",
        no_improving_neighbor_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_improving_turn_wait",
        improving_turn_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_improving_forward_wait",
        improving_forward_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_improving_forward_occupied_wait",
        improving_forward_occupied_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_improving_forward_free_wait",
        improving_forward_free_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_staged_nonwait_wait",
        staged_nonwait_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_final_leg_distance_ge_64",
        final_leg_distance_ge_64);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_final_leg_distance_ge_128",
        final_leg_distance_ge_128);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_wait_classification_final_leg_distance_ge_256",
        final_leg_distance_ge_256);
}

bool iron_fallback_repair_shape_diagnostics_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "FALLBACK_REPAIR_SHAPE_DIAGNOSTICS_ENABLE",
        env_flag_enabled(
            "LORR_IRON_FALLBACK_REPAIR_SHAPE_DIAGNOSTICS_ENABLE",
            false));
}

void record_iron_fallback_repair_shape_diagnostics(
    const SharedEnvironment& env,
    const std::vector<std::vector<Action>>& actions,
    const char* label)
{
    if (!iron_fallback_repair_shape_diagnostics_enabled(env))
        return;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return;

    std::unordered_map<int, int> occupant_by_location;
    occupant_by_location.reserve(env.curr_states.size() * 2 + 1);
    std::unordered_map<int, int> planned_next_counts;
    planned_next_counts.reserve(env.curr_states.size() * 2 + 1);
    std::unordered_set<std::uint64_t> planned_edges;
    planned_edges.reserve(env.curr_states.size() * 2 + 1);
    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    std::vector<State> planned_next_states(agent_count);
    std::vector<Action> step0_actions(agent_count, Action::W);
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        occupant_by_location[state.location] = agent_id;
        const Action action =
            actions[agent_id].empty() ? Action::W : actions[agent_id][0];
        step0_actions[agent_id] = action;
        const State next_state = rollout_next_state_simple(state, action, env);
        planned_next_states[agent_id] = next_state;
        planned_next_counts[next_state.location] += 1;
        if (next_state.location != state.location)
            planned_edges.insert(edge_key(state.location, next_state.location));
    }

    int assigned_wait = 0;
    int opened_wait = 0;
    int final_leg_wait = 0;
    int final_leg_distance_ge_64 = 0;
    int improving_wait = 0;
    int improving_turn_wait = 0;
    int improving_forward_free_wait = 0;
    int improving_forward_blocked_wait = 0;
    int blocked_by_wait = 0;
    int blocked_by_turn = 0;
    int blocked_by_forward = 0;
    int blocked_by_unassigned = 0;
    int blocked_by_opened = 0;
    int blocked_by_final_leg = 0;
    int blocked_by_planned_stayer = 0;
    int blocked_by_planned_mover = 0;
    int blocked_by_reverse_edge = 0;
    int baseline_releases_target = 0;
    int blocker_clear_forward_escape = 0;
    int blocker_turn_setup_escape = 0;
    int two_agent_wait_repairable = 0;
    int blocked_by_waiting_assigned = 0;

    std::vector<std::vector<int>> blocker_graph(agent_count);
    const int deltas[4] = {1, env.cols, -1, -env.cols};
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        if (step0_actions[agent_id] != Action::W)
            continue;

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        assigned_wait += 1;

        const Task& task = task_it->second;
        if (task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            continue;
        }
        if (task.idx_next_loc > 0)
            opened_wait += 1;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (final_leg)
            final_leg_wait += 1;

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (final_leg && current_distance >= 64)
            final_leg_distance_ge_64 += 1;
        if (current_distance <= 0)
            continue;

        int best_location = -1;
        int best_distance = current_distance;
        for (int delta : deltas)
        {
            const int next_location = state.location + delta;
            if (next_location < 0 ||
                next_location >= static_cast<int>(env.map.size()) ||
                !DefaultPlanner::validateMove(
                    state.location,
                    next_location,
                    &env))
            {
                continue;
            }
            const int distance =
                large_instance_manhattan_distance(
                    env,
                    next_location,
                    target_location);
            if (distance < best_distance)
            {
                best_distance = distance;
                best_location = next_location;
            }
        }
        if (best_location < 0)
            continue;

        Action desired_action = Action::W;
        if (!try_resolve_action_for_next_location(
                state,
                best_location,
                env,
                desired_action) ||
            desired_action == Action::W)
        {
            continue;
        }
        improving_wait += 1;
        if (desired_action != Action::FW)
        {
            improving_turn_wait += 1;
            continue;
        }

        const auto blocker_it = occupant_by_location.find(best_location);
        if (blocker_it == occupant_by_location.end())
        {
            improving_forward_free_wait += 1;
            continue;
        }
        improving_forward_blocked_wait += 1;
        const int blocker_id = blocker_it->second;
        if (blocker_id < 0 || blocker_id >= agent_count ||
            blocker_id == agent_id)
        {
            continue;
        }

        blocker_graph[agent_id].push_back(blocker_id);
        blocker_graph[blocker_id].push_back(agent_id);
        const Action blocker_action = step0_actions[blocker_id];
        if (blocker_action == Action::W)
            blocked_by_wait += 1;
        else if (blocker_action == Action::FW)
            blocked_by_forward += 1;
        else
            blocked_by_turn += 1;

        const int blocker_task_id = env.curr_task_schedule[blocker_id];
        const auto blocker_task_it = env.task_pool.find(blocker_task_id);
        if (blocker_task_id < 0 || blocker_task_it == env.task_pool.end())
        {
            blocked_by_unassigned += 1;
        }
        else
        {
            const Task& blocker_task = blocker_task_it->second;
            if (blocker_task.idx_next_loc > 0)
                blocked_by_opened += 1;
            if (blocker_task.idx_next_loc > 0 &&
                blocker_task.idx_next_loc + 1 >=
                    static_cast<int>(blocker_task.locations.size()))
            {
                blocked_by_final_leg += 1;
            }
            if (blocker_action == Action::W)
                blocked_by_waiting_assigned += 1;
        }

        const State& blocker_state = env.curr_states[blocker_id];
        const State& blocker_next = planned_next_states[blocker_id];
        if (blocker_next.location == blocker_state.location)
            blocked_by_planned_stayer += 1;
        else
            blocked_by_planned_mover += 1;
        if (blocker_next.location == state.location ||
            planned_edges.find(edge_key(best_location, state.location)) !=
                planned_edges.end())
        {
            blocked_by_reverse_edge += 1;
        }
        const auto planned_target_it = planned_next_counts.find(best_location);
        if (blocker_next.location != best_location &&
            (planned_target_it == planned_next_counts.end() ||
             planned_target_it->second == 0))
        {
            baseline_releases_target += 1;
        }

        const State blocker_forward =
            rollout_next_state_simple(blocker_state, Action::FW, env);
        const bool blocker_forward_escape =
            blocker_forward.location != blocker_state.location &&
            occupant_by_location.find(blocker_forward.location) ==
                occupant_by_location.end() &&
            planned_next_counts.find(blocker_forward.location) ==
                planned_next_counts.end();
        if (blocker_forward_escape)
            blocker_clear_forward_escape += 1;

        bool blocker_turn_escape = false;
        for (Action turn_action : {Action::CR, Action::CCR})
        {
            const State turned =
                rollout_next_state_simple(blocker_state, turn_action, env);
            const State turned_forward =
                rollout_next_state_simple(turned, Action::FW, env);
            if (turned_forward.location != turned.location &&
                occupant_by_location.find(turned_forward.location) ==
                    occupant_by_location.end() &&
                planned_next_counts.find(turned_forward.location) ==
                    planned_next_counts.end())
            {
                blocker_turn_escape = true;
                break;
            }
        }
        if (blocker_turn_escape)
            blocker_turn_setup_escape += 1;

        if (blocker_action == Action::W &&
            (blocker_forward_escape || blocker_turn_escape) &&
            planned_edges.find(edge_key(best_location, state.location)) ==
                planned_edges.end())
        {
            two_agent_wait_repairable += 1;
        }
    }

    int blocker_components = 0;
    int blocker_component_agents = 0;
    int blocker_component_max_size = 0;
    int blocker_component_size_2 = 0;
    int blocker_component_size_3_4 = 0;
    int blocker_component_size_ge_5 = 0;
    std::vector<char> visited(agent_count, 0);
    std::queue<int> queue;
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        if (visited[agent_id] || blocker_graph[agent_id].empty())
            continue;
        visited[agent_id] = 1;
        queue.push(agent_id);
        int component_size = 0;
        while (!queue.empty())
        {
            const int current = queue.front();
            queue.pop();
            component_size += 1;
            for (int neighbor : blocker_graph[current])
            {
                if (neighbor < 0 || neighbor >= agent_count ||
                    visited[neighbor])
                {
                    continue;
                }
                visited[neighbor] = 1;
                queue.push(neighbor);
            }
        }
        blocker_components += 1;
        blocker_component_agents += component_size;
        blocker_component_max_size =
            std::max(blocker_component_max_size, component_size);
        if (component_size == 2)
            blocker_component_size_2 += 1;
        else if (component_size <= 4)
            blocker_component_size_3_4 += 1;
        else
            blocker_component_size_ge_5 += 1;
    }

    int emit_interval = 100;
    env_override_int(
        "LORR_IRON_FALLBACK_REPAIR_SHAPE_DIAGNOSTICS_INTERVAL",
        emit_interval);
    emit_interval = std::max(1, std::min(10000, emit_interval));
    const int timestep = observed_timestep(env);
    if (timestep % emit_interval == 0)
    {
        std::cout << "[LORR_IRON_FALLBACK_REPAIR_SHAPE]"
                  << " label=" << (label == nullptr ? "fallback" : label)
                  << " timestep=" << timestep
                  << " planner_cycle=" << current_planner_cycle_value
                  << " assigned_wait=" << assigned_wait
                  << " opened_wait=" << opened_wait
                  << " final_leg_wait=" << final_leg_wait
                  << " final_leg_distance_ge_64="
                  << final_leg_distance_ge_64
                  << " improving_wait=" << improving_wait
                  << " improving_turn_wait=" << improving_turn_wait
                  << " improving_forward_free_wait="
                  << improving_forward_free_wait
                  << " improving_forward_blocked_wait="
                  << improving_forward_blocked_wait
                  << " blocked_by_wait=" << blocked_by_wait
                  << " blocked_by_forward=" << blocked_by_forward
                  << " blocked_by_turn=" << blocked_by_turn
                  << " blocked_by_unassigned=" << blocked_by_unassigned
                  << " blocked_by_opened=" << blocked_by_opened
                  << " blocked_by_final_leg=" << blocked_by_final_leg
                  << " planned_stayer=" << blocked_by_planned_stayer
                  << " planned_mover=" << blocked_by_planned_mover
                  << " reverse_edge=" << blocked_by_reverse_edge
                  << " baseline_releases_target="
                  << baseline_releases_target
                  << " blocker_clear_forward_escape="
                  << blocker_clear_forward_escape
                  << " blocker_turn_setup_escape="
                  << blocker_turn_setup_escape
                  << " two_agent_wait_repairable="
                  << two_agent_wait_repairable
                  << " blocked_by_waiting_assigned="
                  << blocked_by_waiting_assigned
                  << " blocker_components=" << blocker_components
                  << " blocker_component_agents="
                  << blocker_component_agents
                  << " blocker_component_max_size="
                  << blocker_component_max_size
                  << " blocker_component_size_2="
                  << blocker_component_size_2
                  << " blocker_component_size_3_4="
                  << blocker_component_size_3_4
                  << " blocker_component_size_ge_5="
                  << blocker_component_size_ge_5
                  << std::endl;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_assigned_wait",
        assigned_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_opened_wait",
        opened_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_final_leg_wait",
        final_leg_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_improving_wait",
        improving_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_improving_turn_wait",
        improving_turn_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_improving_forward_free_wait",
        improving_forward_free_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_improving_forward_blocked_wait",
        improving_forward_blocked_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_blocked_by_wait",
        blocked_by_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_blocked_by_planned_stayer",
        blocked_by_planned_stayer);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_baseline_releases_target",
        baseline_releases_target);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_blocker_clear_forward_escape",
        blocker_clear_forward_escape);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_blocker_turn_setup_escape",
        blocker_turn_setup_escape);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_two_agent_wait_repairable",
        two_agent_wait_repairable);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_blocker_components",
        blocker_components);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_blocker_component_max_size",
        blocker_component_max_size);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_blocker_component_size_2",
        blocker_component_size_2);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_blocker_component_size_3_4",
        blocker_component_size_3_4);
    LORR_PROFILE_ADD(
        "combined.planner.iron_fallback_repair_shape_blocker_component_size_ge_5",
        blocker_component_size_ge_5);
}

bool huge_instance_iron_bounded_conditional_extension_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "BOUNDED_CONDITIONAL_EXTENSION_ENABLE",
        env_flag_enabled(
            "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_ENABLE",
            false));
}

int huge_instance_iron_bounded_conditional_extension_start_timestep(
    const SharedEnvironment& env)
{
    const bool mid_or_long_horizon = iron_observed_mid_or_long_phase(env);
    int value = mid_or_long_horizon ? 6000 : 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_START_TIMESTEP", value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_START_TIMESTEP",
            value);
    return std::max(0, std::min(20000, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_max_timestep(
    const SharedEnvironment& env)
{
    const bool mid_or_long_horizon = iron_observed_mid_or_long_phase(env);
    int value = mid_or_long_horizon ? 6500 : 100;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MAX_TIMESTEP", value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_MAX_TIMESTEP",
            value);
    return std::max(0, std::min(20000, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_interval_timestep(
    const SharedEnvironment& env)
{
    int value = 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_INTERVAL_TIMESTEP",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_INTERVAL_TIMESTEP",
            value);
    return std::max(0, std::min(1000, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_max_uses(
    const SharedEnvironment& env)
{
    int value = 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MAX_USES",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_MAX_USES",
            value);
    return std::max(0, std::min(10000, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_active_cap(
    const SharedEnvironment& env)
{
    const bool mid_or_long_horizon = iron_observed_mid_or_long_phase(env);
    int value = mid_or_long_horizon ? 384 : 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_ACTIVE_CAP", value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_ACTIVE_CAP",
            value);
    return std::max(0, std::min(2048, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_horizon_cap(
    const SharedEnvironment& env)
{
    int value = 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_HORIZON_CAP", value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_HORIZON_CAP",
            value);
    return std::max(0, std::min(16, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_final_close_filter_distance(
    const SharedEnvironment& env)
{
    const bool mid_or_long_horizon = iron_observed_mid_or_long_phase(env);
    int value = mid_or_long_horizon ? 8 : 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_FILTER_DISTANCE",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_FILTER_DISTANCE",
            value);
    return std::max(0, std::min(512, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_final_close_neighbor_radius(
    const SharedEnvironment& env)
{
    int value = 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_NEIGHBOR_RADIUS",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_NEIGHBOR_RADIUS",
            value);
    return std::max(0, std::min(32, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_final_close_filter_max_kept(
    const SharedEnvironment& env)
{
    const bool mid_or_long_horizon = iron_observed_mid_or_long_phase(env);
    int value = mid_or_long_horizon ? 128 : 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_FILTER_MAX_KEPT",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_FILTER_MAX_KEPT",
            value);
    return std::max(0, std::min(2048, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_final_close_dependency_depth(
    const SharedEnvironment& env)
{
    const bool mid_or_long_horizon = iron_observed_mid_or_long_phase(env);
    int value = mid_or_long_horizon ? 1 : 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_DEPENDENCY_DEPTH",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_DEPENDENCY_DEPTH",
            value);
    return std::max(0, std::min(3, scene_value));
}

bool huge_instance_iron_bounded_conditional_extension_final_close_priority_first(
    const SharedEnvironment& env)
{
    const bool default_enabled = iron_observed_mid_or_long_phase(env);
    return env_scoped_flag_enabled(
        env,
        "BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_PRIORITY_FIRST",
        env_flag_enabled(
            "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_PRIORITY_FIRST",
            default_enabled));
}

bool huge_instance_iron_bounded_conditional_extension_final_close_require_blocked(
    const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_REQUIRE_BLOCKED",
        env_flag_enabled(
            "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_CLOSE_REQUIRE_BLOCKED",
            false));
}

int huge_instance_iron_bounded_conditional_extension_slow_call_threshold_ms(
    const SharedEnvironment& env)
{
    const bool mid_or_long_horizon = iron_observed_mid_or_long_phase(env);
    int value = mid_or_long_horizon ? 900 : 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_SLOW_CALL_THRESHOLD_MS",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_SLOW_CALL_THRESHOLD_MS",
            value);
    return std::max(0, std::min(10000, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_slow_call_cooldown_calls(
    const SharedEnvironment& env)
{
    const bool mid_or_long_horizon = iron_observed_mid_or_long_phase(env);
    int value = mid_or_long_horizon ? 1000 : 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_SLOW_CALL_COOLDOWN_CALLS",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_SLOW_CALL_COOLDOWN_CALLS",
            value);
    return std::max(0, std::min(1000, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_min_final_close_agents(
    const SharedEnvironment& env)
{
    int value = 1;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MIN_FINAL_CLOSE_AGENTS",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_MIN_FINAL_CLOSE_AGENTS",
            value);
    return std::max(1, std::min(512, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_min_opened_wait_agents(
    const SharedEnvironment& env)
{
    const bool mid_or_long_horizon = iron_observed_mid_or_long_phase(env);
    int value = mid_or_long_horizon ? 1 : 0;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_MIN_OPENED_WAIT_AGENTS",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_MIN_OPENED_WAIT_AGENTS",
            value);
    return std::max(0, std::min(512, scene_value));
}

int huge_instance_iron_bounded_conditional_extension_final_distance(
    const SharedEnvironment& env)
{
    int value = 8;
    env_override_int(
        "LORR_IRON_BOUNDED_CONDITIONAL_EXTENSION_FINAL_DISTANCE",
        value);
    const int scene_value =
        CombinedTrackProfile::scene_scoped_env_int_or_default(
            env,
            "BOUNDED_CONDITIONAL_EXTENSION_FINAL_DISTANCE",
            value);
    return std::max(0, std::min(512, scene_value));
}

bool huge_instance_iron_bounded_conditional_extension_ready(
    const SharedEnvironment& env,
    int& final_close_agents,
    int& opened_wait_agents,
    int& best_distance)
{
    final_close_agents = 0;
    opened_wait_agents = 0;
    best_distance = std::numeric_limits<int>::max() / 4;
    if (!huge_instance_iron_bounded_conditional_extension_enabled(env))
        return false;

    const int now = observed_timestep(env);
    const int start_timestep =
        huge_instance_iron_bounded_conditional_extension_start_timestep(env);
    if (now < start_timestep)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_bounded_conditional_extension_rejected_start_window");
        return false;
    }
    if (now > huge_instance_iron_bounded_conditional_extension_max_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_bounded_conditional_extension_rejected_end_window");
        return false;
    }
    const int interval_timestep =
        huge_instance_iron_bounded_conditional_extension_interval_timestep(env);
    if (interval_timestep > 0 &&
        ((now - start_timestep) % interval_timestep) != 0)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_bounded_conditional_extension_rejected_interval");
        return false;
    }

    const int max_uses =
        huge_instance_iron_bounded_conditional_extension_max_uses(env);
    if (max_uses > 0)
    {
        auto& state = iron_bounded_conditional_extension_cooldowns[&env];
        if (state.used_calls >= max_uses)
        {
            LORR_PROFILE_COUNT(
                "combined.planner.iron_bounded_conditional_extension_rejected_max_uses");
            LORR_PROFILE_ADD(
                "combined.planner.iron_bounded_conditional_extension_used_calls",
                state.used_calls);
            LORR_PROFILE_ADD(
                "combined.planner.iron_bounded_conditional_extension_max_uses",
                max_uses);
            return false;
        }
    }

    const int slow_call_threshold_ms =
        huge_instance_iron_bounded_conditional_extension_slow_call_threshold_ms(
            env);
    const int slow_call_cooldown_calls =
        huge_instance_iron_bounded_conditional_extension_slow_call_cooldown_calls(
            env);
    if (slow_call_threshold_ms > 0 && slow_call_cooldown_calls > 0)
    {
        auto& cooldown_state =
            iron_bounded_conditional_extension_cooldowns[&env];
        if (cooldown_state.cooldown_remaining > 0)
        {
            if (cooldown_state.last_checked_timestep != now)
            {
                cooldown_state.cooldown_remaining -= 1;
                cooldown_state.last_checked_timestep = now;
            }
            LORR_PROFILE_COUNT(
                "combined.planner.iron_bounded_conditional_extension_rejected_cooldown");
            LORR_PROFILE_ADD(
                "combined.planner.iron_bounded_conditional_extension_cooldown_remaining",
                cooldown_state.cooldown_remaining);
            return false;
        }
        cooldown_state.last_checked_timestep = now;
    }

    const int min_final_close_agents =
        huge_instance_iron_bounded_conditional_extension_min_final_close_agents(
            env);
    const int min_opened_wait_agents =
        huge_instance_iron_bounded_conditional_extension_min_opened_wait_agents(
            env);
    const int final_distance =
        huge_instance_iron_bounded_conditional_extension_final_distance(env);
    const int agent_count =
        std::min(
            static_cast<int>(env.curr_states.size()),
            static_cast<int>(env.curr_task_schedule.size()));
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const int task_id = env.curr_task_schedule[agent_id];
        if (task_id < 0)
            continue;
        const LargeInstanceTaskFrontierInfo info =
            large_instance_task_frontier_info(
                env, agent_id, env.curr_states[agent_id]);
        if (!info.assigned)
            continue;
        if (info.distance_to_next < best_distance)
            best_distance = info.distance_to_next;
        if (info.opened_wait_priority)
            opened_wait_agents += 1;
        if (info.final_leg && info.distance_to_next <= final_distance)
        {
            final_close_agents += 1;
        }
    }
    if (final_close_agents < min_final_close_agents)
        return false;
    if (opened_wait_agents < min_opened_wait_agents)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_bounded_conditional_extension_rejected_opened_wait");
        return false;
    }
    return true;
}

int huge_instance_planner_active_cap(const SharedEnvironment& env)
{
    int value = 512;
    env_override_int("LORR_HUGE_PLANNER_ACTIVE_CAP", value);
    int early_value = value;
    const bool has_early_value =
        env_override_int("LORR_HUGE_PLANNER_ACTIVE_CAP_EARLY", early_value);
    int early_until_timestep = -1;
    env_override_int(
        "LORR_HUGE_PLANNER_ACTIVE_CAP_EARLY_UNTIL_TIMESTEP",
        early_until_timestep);
    if (has_early_value && early_until_timestep >= 0)
    {
        const int timestep =
            env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
        if (timestep <= early_until_timestep)
            value = early_value;
    }
    if (huge_instance_planner_active_cap_override > 0)
    {
        value = huge_instance_planner_active_cap_override;
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_active_cap_override",
            value);
    }
    return std::max(1, value);
}

int huge_instance_planner_horizon_cap()
{
    int value = 4;
    env_override_int("LORR_HUGE_PLANNER_HORIZON_CAP", value);
    if (huge_instance_planner_horizon_cap_override > 0)
    {
        value = huge_instance_planner_horizon_cap_override;
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_horizon_cap_override",
            value);
    }
    return std::max(1, value);
}

int huge_instance_planner_guided_goal_cap()
{
    int value = 8;
    env_override_int("LORR_HUGE_PLANNER_GUIDED_GOAL_CAP", value);
    return std::max(0, value);
}

int huge_instance_blocker_chain_depth()
{
    int value = 3;
    env_override_int("LORR_HUGE_BLOCKER_CHAIN_DEPTH", value);
    return std::max(0, std::min(8, value));
}

int huge_instance_requester_corridor_chain_depth()
{
    int value = 5;
    env_override_int("LORR_HUGE_REQUESTER_CORRIDOR_CHAIN_DEPTH", value);
    return std::max(0, std::min(8, value));
}

int huge_instance_requester_ready_chain_depth()
{
    int value = 8;
    env_override_int("LORR_HUGE_REQUESTER_READY_CHAIN_DEPTH", value);
    return std::max(0, std::min(8, value));
}

bool huge_instance_blocker_rotation_yield_enabled()
{
    return env_flag_enabled("LORR_HUGE_BLOCKER_ROTATION_YIELD_ENABLE", true);
}

bool huge_instance_active_blocker_yield_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_ACTIVE_BLOCKER_YIELD_ENABLE",
        huge_instance_iron_harvest_profile_active());
}

bool huge_instance_local_reservation_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_LOCAL_RESERVATION_ENABLE",
        huge_instance_iron_harvest_profile_active());
}

bool huge_instance_local_pibt_priority_enabled()
{
    return env_flag_enabled("LORR_HUGE_LOCAL_PIBT_PRIORITY_ENABLE", false);
}

bool huge_instance_task_frontier_gate_enabled()
{
    return env_flag_enabled("LORR_HUGE_TASK_FRONTIER_GATE_ENABLE", true);
}

bool huge_instance_task_frontier_continuation_enabled()
{
    return env_flag_enabled("LORR_HUGE_TASK_FRONTIER_CONTINUATION_ENABLE", false);
}

bool huge_instance_task_frontier_continuation_merge_active_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_MERGE_ACTIVE_ENABLE", false);
}

bool huge_instance_task_frontier_continuation_final_target_only()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_FINAL_TARGET_ONLY", true);
}

int huge_instance_task_frontier_continuation_max_target_distance()
{
    int value = -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_MAX_TARGET_DISTANCE", value);
    return std::max(-1, std::min(512, value));
}

bool huge_instance_task_frontier_continuation_require_corridor()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_REQUIRE_CORRIDOR", true);
}

int huge_instance_task_frontier_continuation_max_staged_nonwait()
{
    int value = 2;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_MAX_STAGED_NONWAIT", value);
    return std::max(-1, std::min(16, value));
}

int huge_instance_task_frontier_close_distance()
{
    int value = 8;
    env_override_int("LORR_HUGE_TASK_FRONTIER_CLOSE_DISTANCE", value);
    return std::max(0, value);
}

int huge_instance_task_frontier_final_distance()
{
    int value = 96;
    env_override_int("LORR_HUGE_TASK_FRONTIER_FINAL_DISTANCE", value);
    return std::max(0, value);
}

int huge_instance_task_frontier_final_local_yield_eta_ticks()
{
    int value = -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_FINAL_LOCAL_YIELD_ETA_TICKS", value);
    return std::max(-1, std::min(900, value));
}

bool huge_instance_task_frontier_idle_critical_enabled()
{
    return env_flag_enabled("LORR_HUGE_TASK_FRONTIER_IDLE_CRITICAL_ENABLE", false);
}

int huge_instance_task_frontier_idle_critical_distance()
{
    int value = 256;
    env_override_int("LORR_HUGE_TASK_FRONTIER_IDLE_CRITICAL_DISTANCE", value);
    return std::max(0, std::min(1024, value));
}

int huge_instance_task_frontier_idle_critical_max_staged_nonwait()
{
    int value = 0;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_IDLE_CRITICAL_MAX_STAGED_NONWAIT",
        value);
    return std::max(0, std::min(16, value));
}

bool huge_instance_task_frontier_opened_staged_priority_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_STAGED_PRIORITY_ENABLE", false);
}

int huge_instance_task_frontier_opened_staged_priority_max_staged_nonwait()
{
    int value = 0;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_STAGED_PRIORITY_MAX_STAGED_NONWAIT",
        value);
    return std::max(0, std::min(16, value));
}

int huge_instance_task_frontier_opened_staged_priority_max_distance()
{
    int value = 2048;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_STAGED_PRIORITY_MAX_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

bool huge_instance_task_frontier_opened_wait_priority_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_PRIORITY_ENABLE", true);
}

bool huge_instance_task_frontier_opened_wait_local_yield_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_LOCAL_YIELD_ENABLE", true);
}

bool huge_instance_task_frontier_opened_wait_require_empty_staged()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_REQUIRE_EMPTY_STAGED", true);
}

int huge_instance_task_frontier_opened_wait_priority_threshold_ticks()
{
    int value = 30;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_PRIORITY_THRESHOLD_TICKS",
        value);
    return std::max(0, std::min(300, value));
}

int huge_instance_task_frontier_opened_wait_priority_max_distance()
{
    int value = 64;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_PRIORITY_MAX_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int huge_instance_task_frontier_opened_wait_local_yield_max_eta_ticks()
{
    int value = 62;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_LOCAL_YIELD_MAX_ETA_TICKS",
        value);
    return std::max(0, std::min(900, value));
}

int huge_instance_noncritical_local_yield_budget_per_step()
{
    int value = huge_instance_iron_harvest_profile_active() ? 64 : 0;
    env_override_int(
        "LORR_HUGE_NONCRITICAL_LOCAL_YIELD_BUDGET_PER_STEP",
        value);
    return std::max(0, std::min(512, value));
}

bool huge_instance_noncritical_local_yield_opened_wait_only()
{
    return env_flag_enabled(
        "LORR_HUGE_NONCRITICAL_LOCAL_YIELD_OPENED_WAIT_ONLY",
        !huge_instance_iron_harvest_profile_active());
}

bool huge_instance_noncritical_local_yield_require_progress_evidence()
{
    return env_flag_enabled(
        "LORR_HUGE_NONCRITICAL_LOCAL_YIELD_REQUIRE_PROGRESS_EVIDENCE",
        false);
}

int huge_instance_noncritical_local_yield_progress_fallback_budget_per_step()
{
    int value = 0;
    env_override_int(
        "LORR_HUGE_NONCRITICAL_LOCAL_YIELD_PROGRESS_FALLBACK_BUDGET_PER_STEP",
        value);
    return std::max(0, std::min(512, value));
}

bool huge_instance_bounded_quality_fallback_to_default_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_BOUNDED_QUALITY_FALLBACK_TO_DEFAULT",
        false);
}

int huge_instance_bounded_quality_min_selected()
{
    int value = 1;
    env_override_int("LORR_HUGE_BOUNDED_QUALITY_MIN_SELECTED", value);
    return std::max(0, std::min(100000, value));
}

int huge_instance_bounded_quality_min_actionful_ratio_milli()
{
    int value = huge_instance_iron_harvest_profile_active() ? 650 : 0;
    env_override_int(
        "LORR_HUGE_BOUNDED_QUALITY_MIN_ACTIONFUL_RATIO_MILLI",
        value);
    return std::max(0, std::min(1000, value));
}

int huge_instance_bounded_quality_max_blocked_forward_ratio_milli()
{
    int value = huge_instance_iron_harvest_profile_active() ? 70 : 1000;
    env_override_int(
        "LORR_HUGE_BOUNDED_QUALITY_MAX_BLOCKED_FORWARD_RATIO_MILLI",
        value);
    return std::max(0, std::min(1000, value));
}

int huge_instance_task_frontier_opened_wait_priority_base()
{
    int value = 1400;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_PRIORITY_BASE",
        value);
    return std::max(0, std::min(6000, value));
}

int huge_instance_task_frontier_opened_wait_priority_per_tick()
{
    int value = 8;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_PRIORITY_PER_TICK",
        value);
    return std::max(0, std::min(80, value));
}

int huge_instance_task_frontier_opened_wait_priority_max_age_ticks()
{
    int value = 180;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_PRIORITY_MAX_AGE_TICKS",
        value);
    return std::max(1, std::min(600, value));
}

bool huge_instance_task_frontier_opened_wait_guided_step_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_STEP_ENABLE", false);
}

bool huge_instance_task_frontier_opened_wait_guided_escape_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_ESCAPE_ENABLE",
        huge_instance_iron_harvest_profile_active());
}

bool huge_instance_task_frontier_opened_wait_guided_follow_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_ENABLE",
        true);
}

bool huge_instance_task_frontier_opened_wait_guided_follow_require_priority()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_REQUIRE_PRIORITY",
        false);
}

bool huge_instance_task_frontier_opened_wait_guided_follow_refresh_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_REFRESH_ENABLE",
        true);
}

bool huge_instance_task_frontier_opened_wait_guided_blocked_retry_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_ENABLE",
        false);
}

bool huge_instance_task_frontier_opened_wait_guided_blocked_retry_requester_corridor_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_REQUESTER_CORRIDOR_ENABLE",
        false);
}

bool huge_instance_task_frontier_opened_wait_guided_blocked_retry_requester_corridor_eta_ready_only()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_REQUESTER_CORRIDOR_ETA_READY_ONLY",
        true);
}

int huge_instance_task_frontier_opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks()
{
    int value = -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_REQUESTER_CORRIDOR_MAX_ETA_TICKS",
        value);
    return std::max(-1, std::min(1000, value));
}

int huge_instance_task_frontier_opened_wait_guided_blocked_retry_budget()
{
    int value = 1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_BUDGET",
        value);
    return std::max(0, std::min(64, value));
}

int huge_instance_task_frontier_opened_wait_guided_escape_budget()
{
    int value = 4;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_ESCAPE_BUDGET",
        value);
    return std::max(0, std::min(512, value));
}

int huge_instance_task_frontier_opened_wait_guided_follow_active_cap()
{
    int value = 2;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_ACTIVE_CAP",
        value);
    return std::max(0, std::min(128, value));
}

int huge_instance_task_frontier_opened_wait_guided_follow_ttl()
{
    int value = 90;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_TTL",
        value);
    return std::max(1, std::min(600, value));
}

int huge_instance_task_frontier_opened_wait_guided_follow_max_distance()
{
    int value = 128;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_FOLLOW_MAX_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int huge_instance_task_frontier_opened_wait_guided_cache_limit()
{
    int value = 200000;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_CACHE_LIMIT",
        value);
    return std::max(0, std::min(1000000, value));
}

bool huge_instance_task_frontier_deadend_guided_step_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_DEADEND_GUIDED_STEP_ENABLE",
        huge_instance_iron_harvest_profile_active());
}

int huge_instance_task_frontier_deadend_guided_max_distance()
{
    int value = 16;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_DEADEND_GUIDED_MAX_DISTANCE",
        value);
    return std::max(0, std::min(512, value));
}

int huge_instance_task_frontier_deadend_guided_budget()
{
    int value = 2;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_DEADEND_GUIDED_BUDGET",
        value);
    return std::max(0, std::min(128, value));
}

int huge_instance_frontier_reservation_lookahead()
{
    int value = 3;
    env_override_int("LORR_HUGE_TASK_FRONTIER_RESERVATION_LOOKAHEAD", value);
    return std::max(1, std::min(6, value));
}

int huge_instance_requester_corridor_ttl()
{
    int value = 200;
    env_override_int("LORR_HUGE_REQUESTER_CORRIDOR_TTL", value);
    return std::max(1, std::min(300, value));
}

int huge_instance_requester_eta_due_corridor_extension()
{
    int value = 100;
    env_override_int("LORR_HUGE_REQUESTER_ETA_DUE_CORRIDOR_EXTENSION", value);
    return std::max(0, std::min(300, value));
}

int huge_instance_requester_corridor_lookahead()
{
    int value = 6;
    env_override_int("LORR_HUGE_REQUESTER_CORRIDOR_LOOKAHEAD", value);
    return std::max(1, std::min(6, value));
}

bool huge_instance_requester_corridor_contract_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_REQUESTER_CORRIDOR_CONTRACT_ENABLE",
        huge_instance_iron_harvest_profile_active());
}

int huge_instance_requester_reachable_window_ticks()
{
    int value = 50;
    env_override_int("LORR_HUGE_REQUESTER_REACHABLE_WINDOW_TICKS", value);
    return std::max(1, std::min(300, value));
}

int huge_instance_requester_reachable_probe_margin_ticks()
{
    int value = 12;
    env_override_int("LORR_HUGE_REQUESTER_REACHABLE_PROBE_MARGIN_TICKS", value);
    return std::max(0, std::min(60, value));
}

bool huge_instance_requester_exact_eta_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_REQUESTER_EXACT_ETA_ENABLE",
        huge_instance_iron_harvest_profile_active());
}

int huge_instance_requester_exact_eta_max_manhattan()
{
    int value = 160;
    env_override_int("LORR_HUGE_REQUESTER_EXACT_ETA_MAX_MANHATTAN", value);
    return std::max(0, std::min(4096, value));
}

int huge_instance_requester_exact_eta_max_expansions()
{
    int value = 50000;
    env_override_int("LORR_HUGE_REQUESTER_EXACT_ETA_MAX_EXPANSIONS", value);
    return std::max(0, std::min(1000000, value));
}

int huge_instance_requester_exact_eta_cache_limit()
{
    int value = 200000;
    env_override_int("LORR_HUGE_REQUESTER_EXACT_ETA_CACHE_LIMIT", value);
    return std::max(0, std::min(1000000, value));
}

bool huge_instance_proactive_requester_corridor_enabled()
{
    return env_flag_enabled("LORR_HUGE_PROACTIVE_REQUESTER_CORRIDOR_ENABLE", false);
}

int huge_instance_proactive_requester_corridor_limit()
{
    int value = 4;
    env_override_int("LORR_HUGE_PROACTIVE_REQUESTER_CORRIDOR_LIMIT", value);
    return std::max(0, std::min(32, value));
}

int huge_instance_proactive_requester_corridor_active_limit()
{
    int value = 16;
    env_override_int("LORR_HUGE_PROACTIVE_REQUESTER_CORRIDOR_ACTIVE_LIMIT", value);
    return std::max(0, std::min(256, value));
}

int huge_instance_proactive_requester_corridor_max_eta_ticks()
{
    int value = 300;
    env_override_int("LORR_HUGE_PROACTIVE_REQUESTER_CORRIDOR_MAX_ETA_TICKS", value);
    return std::max(1, std::min(900, value));
}

bool huge_instance_yield_trace_enabled()
{
    return env_flag_enabled("LORR_HUGE_YIELD_TRACE_ENABLE", false);
}

bool epibt_macro_primary_enabled()
{
    return env_flag_enabled("LORR_EPIBT_MACRO_ENABLE", false);
}

bool epibt_macro_diagnostics_enabled()
{
    return env_flag_enabled(
        "LORR_EPIBT_MACRO_DIAGNOSTICS_ENABLE",
        false);
}

int epibt_macro_diagnostics_max_agents()
{
    int value = 96;
    env_override_int("LORR_EPIBT_MACRO_DIAGNOSTICS_MAX_AGENTS", value);
    return std::max(0, value);
}

int epibt_macro_primary_max_agents()
{
    int value = 64;
    env_override_int("LORR_EPIBT_MACRO_MAX_AGENTS", value);
    return std::max(0, value);
}

int epibt_macro_diagnostics_max_depth()
{
    int value = 4;
    env_override_int("LORR_EPIBT_MACRO_DIAGNOSTICS_MAX_DEPTH", value);
    return std::max(3, std::min(4, value));
}

int epibt_macro_diagnostics_interval()
{
    int value = 1;
    env_override_int("LORR_EPIBT_MACRO_DIAGNOSTICS_INTERVAL", value);
    return std::max(1, std::min(1000, value));
}

int epibt_macro_diagnostics_start_cycle()
{
    int value = 0;
    env_override_int("LORR_EPIBT_MACRO_DIAGNOSTICS_START_CYCLE", value);
    return std::max(0, value);
}

bool epibt_macro_diagnostics_cycle_admitted()
{
    const int start_cycle = epibt_macro_diagnostics_start_cycle();
    if (current_planner_cycle_value < start_cycle)
        return false;

    const int interval = epibt_macro_diagnostics_interval();
    return ((current_planner_cycle_value - start_cycle) % interval) == 0;
}

int epibt_macro_primary_max_depth()
{
    int value = 4;
    env_override_int("LORR_EPIBT_MACRO_MAX_DEPTH", value);
    return std::max(3, std::min(4, value));
}

bool epibt_macro_rollout_admission_enabled()
{
    return env_flag_enabled("LORR_EPIBT_MACRO_ROLLOUT_ADMISSION_ENABLE", true);
}

int epibt_macro_rollout_apply_steps()
{
    int value = 4;
    env_override_int("LORR_EPIBT_MACRO_ROLLOUT_APPLY_STEPS", value);
    return std::max(1, std::min(4, value));
}

int epibt_macro_rollout_admission_steps()
{
    int value = 2;
    env_override_int("LORR_EPIBT_MACRO_ROLLOUT_ADMISSION_STEPS", value);
    return std::max(1, std::min(4, value));
}

int epibt_macro_rollout_actionful_gain_per_accepted_forward_cap()
{
    int value = 16;
    env_override_int("LORR_EPIBT_MACRO_ROLLOUT_ACTIONFUL_GAIN_PER_ACCEPTED_FW_CAP", value);
    return std::max(1, value);
}

bool proposal_arbitration_rollout_cache_enabled()
{
    // Opt-in only: this saves rollout work, but timeout-sensitive episodes can
    // shift enough to lose throughput on random/open repeated.
    return env_flag_enabled("LORR_PROPOSAL_ARBITRATION_ROLLOUT_CACHE_ENABLE", false);
}

bool proposal_arbitration_actionful_only_pre_gate_enabled()
{
    return env_flag_enabled(
        "LORR_PROPOSAL_ARBITRATION_ACTIONFUL_ONLY_PRE_GATE_ENABLE", false);
}

bool proposal_arbitration_time_budget_enabled()
{
    return env_flag_enabled("LORR_PROPOSAL_ARBITRATION_TIME_BUDGET_ENABLE", true);
}

int proposal_arbitration_windowed_primary_min_remaining_ms()
{
    int value = 700;
    env_override_int(
        "LORR_PROPOSAL_ARBITRATION_WINDOWED_PRIMARY_MIN_REMAINING_MS", value);
    return std::max(0, value);
}

int proposal_arbitration_windowed_subset_min_remaining_ms()
{
    int value = 500;
    env_override_int(
        "LORR_PROPOSAL_ARBITRATION_WINDOWED_SUBSET_MIN_REMAINING_MS", value);
    return std::max(0, value);
}

int proposal_arbitration_local_cluster_min_remaining_ms()
{
    int value = 500;
    env_override_int(
        "LORR_PROPOSAL_ARBITRATION_LOCAL_CLUSTER_MIN_REMAINING_MS", value);
    return std::max(0, value);
}

bool epibt_macro_base_admission_enabled()
{
    return env_flag_enabled("LORR_EPIBT_MACRO_BASE_ADMISSION_ENABLE", false);
}

int epibt_macro_base_admission_blocked_forward_min()
{
    int value = 88;
    env_override_int("LORR_EPIBT_MACRO_BASE_ADMISSION_BLOCKED_FW_MIN", value);
    return std::max(0, value);
}

int epibt_macro_base_admission_low_actionful_ratio_milli()
{
    int value = 60;
    env_override_int("LORR_EPIBT_MACRO_BASE_ADMISSION_LOW_ACTIONFUL_RATIO_MILLI", value);
    return std::max(0, value);
}

int epibt_macro_base_admission_high_blocked_ratio_milli()
{
    int value = 620;
    env_override_int("LORR_EPIBT_MACRO_BASE_ADMISSION_HIGH_BLOCKED_RATIO_MILLI", value);
    return std::max(0, value);
}

bool epibt_macro_pre_rollout_admission_enabled()
{
    return env_flag_enabled("LORR_EPIBT_MACRO_PRE_ROLLOUT_ADMISSION_ENABLE", true);
}

int epibt_macro_pre_rollout_min_immediate_accepted_gain()
{
    int value = 8;
    env_override_int("LORR_EPIBT_MACRO_PRE_ROLLOUT_MIN_IMMEDIATE_ACCEPTED_GAIN", value);
    return std::max(0, value);
}

int epibt_macro_pre_rollout_min_immediate_blocked_reduction()
{
    int value = 40;
    env_override_int("LORR_EPIBT_MACRO_PRE_ROLLOUT_MIN_IMMEDIATE_BLOCKED_REDUCTION", value);
    return std::max(0, value);
}

int epibt_macro_pre_rollout_low_quality_min_immediate_accepted_gain()
{
    int value = 12;
    env_override_int(
        "LORR_EPIBT_MACRO_LOW_QUALITY_MIN_IMMEDIATE_ACCEPTED_GAIN", value);
    return std::max(0, value);
}

int epibt_macro_pre_rollout_low_quality_min_immediate_blocked_reduction()
{
    int value = 24;
    env_override_int(
        "LORR_EPIBT_MACRO_LOW_QUALITY_MIN_IMMEDIATE_BLOCKED_REDUCTION", value);
    return std::max(0, value);
}

bool epibt_macro_rollout_candidate_regression_enabled()
{
    return env_flag_enabled(
        "LORR_EPIBT_MACRO_ROLLOUT_CANDIDATE_REGRESSION_ENABLE", false);
}

int epibt_macro_rollout_candidate_max_accepted_regression()
{
    int value = 6;
    env_override_int(
        "LORR_EPIBT_MACRO_ROLLOUT_CANDIDATE_MAX_ACCEPTED_REGRESSION", value);
    return std::max(0, value);
}

int epibt_macro_rollout_candidate_max_actionful_regression()
{
    int value = 24;
    env_override_int(
        "LORR_EPIBT_MACRO_ROLLOUT_CANDIDATE_MAX_ACTIONFUL_REGRESSION", value);
    return std::max(0, value);
}

int epibt_macro_rollout_candidate_min_blocked_reduction()
{
    int value = 24;
    env_override_int(
        "LORR_EPIBT_MACRO_ROLLOUT_CANDIDATE_MIN_BLOCKED_REDUCTION", value);
    return std::max(0, value);
}

bool epibt_macro_secondary_admission_enabled()
{
    return env_flag_enabled("LORR_EPIBT_MACRO_SECONDARY_ADMISSION_ENABLE", true);
}

int epibt_macro_secondary_low_actionful_ratio_milli()
{
    int value = 180;
    env_override_int("LORR_EPIBT_MACRO_LOW_ACTIONFUL_RATIO_MILLI", value);
    return std::max(0, value);
}

int epibt_macro_secondary_high_blocked_ratio_milli()
{
    int value = 650;
    env_override_int("LORR_EPIBT_MACRO_HIGH_BLOCKED_RATIO_MILLI", value);
    return std::max(0, value);
}

int epibt_macro_secondary_severe_blocked_forward_min()
{
    int value = 160;
    env_override_int("LORR_EPIBT_MACRO_SEVERE_BLOCKED_FW_MIN", value);
    return std::max(0, value);
}

int epibt_macro_secondary_severe_blocked_ratio_milli()
{
    int value = 600;
    env_override_int("LORR_EPIBT_MACRO_SEVERE_BLOCKED_RATIO_MILLI", value);
    return std::max(0, value);
}

int epibt_macro_secondary_min_combined_accepted_gain()
{
    int value = 40;
    env_override_int("LORR_EPIBT_MACRO_MIN_COMBINED_ACCEPTED_GAIN", value);
    return std::max(0, value);
}

int epibt_macro_secondary_min_combined_blocked_reduction()
{
    int value = 64;
    env_override_int("LORR_EPIBT_MACRO_MIN_COMBINED_BLOCKED_REDUCTION", value);
    return std::max(0, value);
}

int epibt_macro_secondary_low_quality_min_combined_accepted_gain()
{
    int value = 20;
    env_override_int(
        "LORR_EPIBT_MACRO_LOW_QUALITY_MIN_COMBINED_ACCEPTED_GAIN", value);
    return std::max(0, value);
}

int epibt_macro_secondary_low_quality_min_combined_blocked_reduction()
{
    int value = 40;
    env_override_int(
        "LORR_EPIBT_MACRO_LOW_QUALITY_MIN_COMBINED_BLOCKED_REDUCTION", value);
    return std::max(0, value);
}

bool windowed_subset_repair_enabled()
{
    return env_flag_enabled("LORR_WINDOWED_SUBSET_REPAIR_ENABLE", true);
}

bool windowed_primary_subset_repair_enabled()
{
    return env_flag_enabled("LORR_WINDOWED_PRIMARY_SUBSET_REPAIR_ENABLE", true);
}

bool open_structured_shadow_repair_enabled()
{
    return env_flag_enabled("LORR_OPEN_STRUCTURED_SHADOW_REPAIR_ENABLE", false);
}

bool open_structured_rollout_admission_enabled()
{
    return env_flag_enabled("LORR_OPEN_STRUCTURED_ROLLOUT_ADMISSION_ENABLE", true);
}

int open_structured_rollout_apply_steps()
{
    int value = 4;
    env_override_int("LORR_OPEN_STRUCTURED_ROLLOUT_APPLY_STEPS", value);
    return std::max(1, std::min(4, value));
}

int open_structured_rollout_admission_steps()
{
    int value = 2;
    env_override_int("LORR_OPEN_STRUCTURED_ROLLOUT_ADMISSION_STEPS", value);
    return std::max(1, std::min(4, value));
}

int open_structured_rollout_actionful_gain_per_accepted_forward_cap()
{
    int value = 16;
    env_override_int(
        "LORR_OPEN_STRUCTURED_ROLLOUT_ACTIONFUL_GAIN_PER_ACCEPTED_FW_CAP",
        value);
    return std::max(1, value);
}

bool dense_structured_shadow_commit_enabled()
{
    return env_flag_enabled("LORR_DENSE_STRUCTURED_SHADOW_COMMIT_ENABLE", false);
}

bool windowed_subset_cluster_count_gate_enabled()
{
    return env_flag_enabled("LORR_WINDOWED_SUBSET_CLUSTER_COUNT_GATE", false);
}

bool city_strict_contested_pair_selector_enabled()
{
    return env_flag_enabled("LORR_CITY_STRICT_CONTESTED_PAIR_SELECTOR", false);
}

WindowedSubsetDispatchDecision dispatch_windowed_subset_step0(
    const ExternalPlannerPolicy& policy,
    const WindowedSubsetFocusStats& focus_stats,
    const std::vector<std::vector<LocalClusterAgent>>& clusters,
    int frontier_size)
{
    if (policy.name == "sparse_open_balanced" &&
        windowed_subset_cluster_count_gate_enabled())
    {
        const bool unresolved_dominant =
            focus_stats.unresolved_forward_agents >= 5 &&
            focus_stats.unresolved_forward_agents == focus_stats.focus_agents;
        const bool no_terminal_wait = focus_stats.terminal_wait_agents == 0;
        const bool enough_clusters = static_cast<int>(clusters.size()) >= 4;
        if (!(unresolved_dominant && no_terminal_wait && enough_clusters))
            return WindowedSubsetDispatchDecision::skip_cluster_count_gate;
    }

    if (focus_stats.focus_agents > std::max(12, frontier_size / 2) ||
        static_cast<int>(clusters.size()) > std::max(4, frontier_size / 4))
    {
        return WindowedSubsetDispatchDecision::skip_too_wide;
    }

    return WindowedSubsetDispatchDecision::proceed;
}

void planner_debug_marker(const char* stage)
{
    if (!planner_debug_markers_enabled())
        return;
    std::cerr << "[LORR_PLANNER_MARK] " << stage << std::endl;
}

void planner_debug_kv(const std::string& stage, const std::string& kvs)
{
    if (!planner_debug_markers_enabled())
        return;
    std::cerr << "[LORR_PLANNER_DEBUG] " << stage;
    if (!kvs.empty())
        std::cerr << " " << kvs;
    std::cerr << std::endl;
}

bool external_planner_enabled()
{
    return env_flag_enabled("LORR_EXTERNAL_PLANNER_ENABLE", false);
}

bool planner_frontier_score_enabled()
{
    return env_flag_enabled(
        "LORR_PLANNER_FRONTIER_SCORE_ENABLE",
        external_planner_enabled());
}

bool arena_cheap_mode_enabled()
{
    return env_flag_enabled("LORR_EXTERNAL_PLANNER_ENABLE_ARENA_CHEAP_MODE", false);
}

bool arena_episode_cooldown_enabled()
{
    return env_flag_enabled("LORR_EXTERNAL_PLANNER_ENABLE_ARENA_EPISODE_COOLDOWN", false);
}

bool arena_guided_batch_cache_enabled()
{
    return env_flag_enabled("LORR_EXTERNAL_PLANNER_ENABLE_ARENA_GUIDED_BATCH_CACHE", false);
}

bool env_override_int(const char* name, int& value);

struct ShortHorizonSubsetPrimaryTraceConfig
{
    int exact_timestep = -1;
    int begin_timestep = -1;
    int end_timestep = -1;
    int planner_cycle = -1;
};

ShortHorizonSubsetPrimaryTraceConfig load_short_horizon_subset_primary_trace_config(
    const char* exact_name,
    const char* begin_name,
    const char* end_name,
    const char* cycle_name)
{
    ShortHorizonSubsetPrimaryTraceConfig config;
    env_override_int(exact_name, config.exact_timestep);
    env_override_int(begin_name, config.begin_timestep);
    env_override_int(end_name, config.end_timestep);
    env_override_int(cycle_name, config.planner_cycle);
    return config;
}

ShortHorizonSubsetPrimaryTraceConfig short_horizon_subset_primary_trace_config()
{
    static bool initialized = false;
    static ShortHorizonSubsetPrimaryTraceConfig config;
    if (!initialized)
    {
        initialized = true;
        config = load_short_horizon_subset_primary_trace_config(
            "LORR_SHORT_HORIZON_SUBSET_PRIMARY_TRACE_TIMESTEP",
            "LORR_SHORT_HORIZON_SUBSET_PRIMARY_TRACE_TIMESTEP_BEGIN",
            "LORR_SHORT_HORIZON_SUBSET_PRIMARY_TRACE_TIMESTEP_END",
            "LORR_SHORT_HORIZON_SUBSET_PRIMARY_TRACE_PLANNER_CYCLE");
    }
    return config;
}

ShortHorizonSubsetPrimaryTraceConfig short_horizon_subset_primary_break_config()
{
    static bool initialized = false;
    static ShortHorizonSubsetPrimaryTraceConfig config;
    if (!initialized)
    {
        initialized = true;
        config = load_short_horizon_subset_primary_trace_config(
            "LORR_SHORT_HORIZON_SUBSET_PRIMARY_BREAK_TIMESTEP",
            "LORR_SHORT_HORIZON_SUBSET_PRIMARY_BREAK_TIMESTEP_BEGIN",
            "LORR_SHORT_HORIZON_SUBSET_PRIMARY_BREAK_TIMESTEP_END",
            "LORR_SHORT_HORIZON_SUBSET_PRIMARY_BREAK_PLANNER_CYCLE");
    }
    return config;
}

bool short_horizon_subset_primary_trace_config_matches(
    const ShortHorizonSubsetPrimaryTraceConfig& config,
    int timestep,
    int planner_cycle)
{
    const bool cycle_enabled = config.planner_cycle >= 0;
    if (cycle_enabled && planner_cycle != config.planner_cycle)
        return false;
    const bool exact_enabled = config.exact_timestep >= 0;
    const bool range_enabled =
        config.begin_timestep >= 0 && config.end_timestep >= 0;

    if (!exact_enabled && !range_enabled)
        return cycle_enabled;

    if (exact_enabled)
        return timestep == config.exact_timestep;
    if (range_enabled)
    {
        const int lo = std::min(config.begin_timestep, config.end_timestep);
        const int hi = std::max(config.begin_timestep, config.end_timestep);
        return timestep >= lo && timestep <= hi;
    }
    return false;
}

bool env_override_int(const char* name, int& value)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return false;
    value = std::atoi(raw);
    return true;
}

bool env_override_double(const char* name, double& value)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return false;
    value = std::atof(raw);
    return true;
}

std::string env_override_string(const char* name)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return "";
    return std::string(raw);
}

std::string normalize_map_name(const SharedEnvironment& env)
{
    std::string name = env.map_name;
    std::transform(
        name.begin(),
        name.end(),
        name.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return name;
}

double map_obstacle_ratio(const SharedEnvironment& env)
{
    if (env.map.empty())
        return 0.0;

    int blocked = 0;
    for (int cell : env.map)
    {
        if (cell != 0)
            blocked += 1;
    }
    return static_cast<double>(blocked) / env.map.size();
}

bool is_low_risk_open_candidate(
    const std::string& map_name,
    int map_cells,
    int initial_active_agents,
    double obstacle_ratio,
    double active_agent_density)
{
    return CombinedTrackProfile::map_name_matches_generic_open_family(map_name) &&
           map_cells <= 256 &&
           initial_active_agents <= 8 &&
           obstacle_ratio <= 0.03 &&
           active_agent_density <= 0.035;
}

bool is_sparse_open_map_name(const std::string& map_name)
{
    return CombinedTrackProfile::map_name_matches_sparse_open_family(map_name);
}

bool is_sparse_open_candidate(
    const std::string& map_name,
    int map_cells,
    int initial_active_agents,
    double obstacle_ratio,
    double active_agent_density)
{
    if (!is_sparse_open_map_name(map_name))
        return false;

    return map_cells <= 400 &&
           initial_active_agents <= 12 &&
           obstacle_ratio <= 0.08 &&
           active_agent_density <= 0.05;
}

bool is_generic_open_family_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env)
{
    return (policy.name == "open_balanced" || policy.name == "sparse_open_balanced") &&
           CombinedTrackProfile::scene_matches_generic_open_family(env);
}

bool is_strict_profile_name(const std::string& policy_name)
{
    return policy_name == "city_strict" || policy_name == "warehouse_strict";
}

bool is_strict_profile(const ExternalPlannerPolicy& policy)
{
    return is_strict_profile_name(policy.name);
}

bool is_openish_policy(const ExternalPlannerPolicy& policy)
{
    return policy.name == "open_relaxed" || policy.name == "open_balanced" ||
           policy.name == "sparse_open_balanced";
}

bool is_windowed_primary_subset_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env)
{
    if (room_windowed_primary_subset_repair_enabled(env))
    {
        return policy.name == "dense_structured" ||
               policy.name == "balanced_default";
    }
    if (policy.name == "city_strict")
        return true;
    if (policy.name == "open_relaxed")
    {
        return CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Random);
    }
    if (policy.name == "open_balanced")
        return is_generic_open_family_policy(policy, env);
    return false;
}

bool is_sparse_open_map(const SharedEnvironment& env)
{
    return is_sparse_open_map_name(normalize_map_name(env));
}

bool is_generic_open_sparse_map(const SharedEnvironment& env)
{
    return CombinedTrackProfile::scene_matches_generic_open_family(env) &&
           is_sparse_open_map(env);
}

bool is_generic_open_empty_map(const SharedEnvironment& env)
{
    const std::string name = normalize_map_name(env);
    return CombinedTrackProfile::map_name_matches_generic_open_family(name) &&
           name.find("empty") != std::string::npos;
}

double sparse_actionful_ratio_floor(const ExternalPlannerPolicy& policy)
{
    return std::min(0.30, policy.min_actionful_ratio + 0.03);
}

double sparse_step0_early_actionful_floor()
{
    return 0.20;
}

double sparse_step0_early_acceptance_floor()
{
    return 0.58;
}

Step0FrontierStats analyze_step0_frontier(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts)
{
    Step0FrontierStats stats;
    stats.active_slots = static_cast<int>(frontier.size());
    std::set<int> distinct_forward_targets;
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        Action action = Action::W;
        if (!try_resolve_action_for_next_location(
                simulated_states[candidate.agent_id],
                candidate.next_location,
                env,
                action))
        {
            continue;
        }

        if (candidate.lower_bound <= 2)
            stats.goal_close_agents += 1;
        if (action == Action::W)
        {
            stats.stationary_candidates += 1;
            continue;
        }

        stats.projected_actionful_upper += 1;
        if (action != Action::FW)
            continue;

        stats.projected_forward_requests += 1;
        distinct_forward_targets.insert(candidate.next_location);
        auto it = next_request_counts.find(candidate.next_location);
        if (it != next_request_counts.end() && it->second > 1)
            stats.conflict_forward_requests += 1;
    }
    stats.projected_distinct_forward_targets =
        static_cast<int>(distinct_forward_targets.size());
    return stats;
}

bool is_goal_close_stagnation(const Step0FrontierStats& stats)
{
    if (stats.active_slots == 0)
        return false;
    const bool mostly_goal_close = stats.goal_close_agents * 2 >= stats.active_slots;
    const bool low_conflict_pressure =
        stats.projected_forward_requests == 0 ||
        stats.conflict_forward_requests * 2 < stats.projected_forward_requests;
    return mostly_goal_close && low_conflict_pressure;
}

bool is_conflict_induced_stagnation(const Step0FrontierStats& stats)
{
    if (stats.projected_forward_requests == 0)
        return false;
    return stats.conflict_forward_requests * 2 >= stats.projected_forward_requests;
}

std::string low_actionful_reason_for_step0(const Step0FrontierStats& stats)
{
    if (is_goal_close_stagnation(stats))
        return "goal_close_stagnation";
    if (is_conflict_induced_stagnation(stats))
        return "conflict_induced_stagnation";
    if (stats.active_slots > 0)
    {
        const double actionful_upper_ratio =
            static_cast<double>(stats.projected_actionful_upper) / stats.active_slots;
        const double stationary_ratio =
            static_cast<double>(stats.stationary_candidates) / stats.active_slots;
        const double forward_ratio =
            static_cast<double>(stats.projected_forward_requests) / stats.active_slots;
        if (actionful_upper_ratio <= 0.28 &&
            stationary_ratio >= 0.55 &&
            forward_ratio <= 0.18)
        {
            return "frontier_collapse_low_actionful";
        }
        if (actionful_upper_ratio >= 0.35 &&
            forward_ratio <= 0.20 &&
            stats.projected_forward_requests <=
                std::max(2, stats.projected_actionful_upper / 3))
        {
            return "turn_setup_low_actionful";
        }
    }
    return "low_actionful_ratio";
}

double proposal_actionful_ratio(const ExternalPlannerProposal& proposal)
{
    if (proposal.active_slots <= 0)
        return 0.0;
    return static_cast<double>(proposal.actionful_slots) / proposal.active_slots;
}

double proposal_acceptance_ratio(const ExternalPlannerProposal& proposal)
{
    if (proposal.requested_forward <= 0)
        return 1.0;
    return static_cast<double>(proposal.accepted_forward) / proposal.requested_forward;
}

double proposal_blocked_forward_ratio(const ExternalPlannerProposal& proposal)
{
    if (proposal.requested_forward <= 0)
        return 0.0;
    return static_cast<double>(proposal.blocked_forward) / proposal.requested_forward;
}

const char* primary_planner_lane_name(PrimaryPlannerLane lane)
{
    switch (lane)
    {
    case PrimaryPlannerLane::arena_cooldown:
        return "arena_cooldown";
    case PrimaryPlannerLane::policy_disabled:
        return "policy_disabled";
    case PrimaryPlannerLane::city_strict_disabled_bridge:
        return "city_strict_disabled_bridge";
    case PrimaryPlannerLane::city_strict_subset_primary:
        return "city_strict_subset_primary";
    case PrimaryPlannerLane::city_strict_local_cluster_arbitration:
        return "city_strict_local_cluster_arbitration";
    case PrimaryPlannerLane::base_window_build_reject:
        return "base_window_build_reject";
    case PrimaryPlannerLane::base_window_commit:
        return "base_window_commit";
    case PrimaryPlannerLane::dense_structured_shadow_commit:
        return "dense_structured_shadow_commit";
    case PrimaryPlannerLane::base_window_reject:
        return "base_window_reject";
    case PrimaryPlannerLane::goal_close_bypass:
        return "goal_close_bypass";
    case PrimaryPlannerLane::goal_close_terminal_selector:
        return "goal_close_terminal_selector";
    case PrimaryPlannerLane::open_blocked_bypass:
        return "open_blocked_bypass";
    case PrimaryPlannerLane::sparse_step0_bypass:
        return "sparse_step0_bypass";
    case PrimaryPlannerLane::open_structured_shadow_repair:
        return "open_structured_shadow_repair";
    case PrimaryPlannerLane::epibt_macro_primary:
        return "epibt_macro_primary";
    case PrimaryPlannerLane::windowed_primary_subset_repair:
        return "windowed_primary_subset_repair";
    case PrimaryPlannerLane::windowed_subset_repair:
        return "windowed_subset_repair";
    case PrimaryPlannerLane::local_cluster_terminal:
        return "local_cluster_terminal";
    case PrimaryPlannerLane::default_planner_fallback:
        return "default_planner_fallback";
    case PrimaryPlannerLane::unassigned:
    default:
        return "unassigned";
    }
}

void set_primary_planner_lane(
    ExternalPlannerProposal& proposal,
    PrimaryPlannerLane lane)
{
    proposal.structural_lane = primary_planner_lane_name(lane);
}

PrimaryPlannerFrame make_primary_planner_frame(
    const SharedEnvironment& env,
    int min_plan_steps)
{
    PrimaryPlannerFrame frame;
    frame.min_plan_steps = min_plan_steps;
    frame.initial_active_agents = count_initial_active_agents(env);
    frame.policy = choose_external_planner_policy(env, frame.initial_active_agents);

    external_planner_diagnostics_accumulator.primary_pipeline_invocations += 1;
    external_planner_diagnostics_accumulator.last_primary_pipeline_policy_enabled =
        frame.policy.enabled ? 1 : 0;
    external_planner_diagnostics_accumulator.last_primary_pipeline_initial_active_agents =
        frame.initial_active_agents;
    external_planner_diagnostics_accumulator.last_primary_pipeline_min_plan_steps =
        frame.min_plan_steps;
    external_planner_diagnostics_accumulator.last_primary_pipeline_lane =
        primary_planner_lane_name(PrimaryPlannerLane::unassigned);
    return frame;
}

void record_primary_pipeline_build_result(
    PrimaryPlannerFrame& frame,
    bool build_succeeded)
{
    frame.build_attempted = true;
    frame.build_succeeded = build_succeeded;
    external_planner_diagnostics_accumulator.primary_pipeline_base_window_builds += 1;
    if (build_succeeded)
        external_planner_diagnostics_accumulator.primary_pipeline_base_window_build_successes += 1;
    else
        external_planner_diagnostics_accumulator.primary_pipeline_base_window_build_failures += 1;
    external_planner_diagnostics_accumulator.last_primary_pipeline_build_attempted = 1;
    external_planner_diagnostics_accumulator.last_primary_pipeline_build_succeeded =
        build_succeeded ? 1 : 0;
}

bool should_choose_repair_candidate_over_local_cluster(
    const ExternalPlannerProposal& repair_candidate,
    const ExternalPlannerProposal& local_cluster);

bool proposal_metrics_no_regression_with_gain(
    const ExternalPlannerProposal& candidate,
    const ExternalPlannerProposal& current)
{
    if (candidate.accepted_forward < current.accepted_forward)
        return false;
    if (candidate.blocked_forward > current.blocked_forward)
        return false;
    if (candidate.actionful_slots < current.actionful_slots)
        return false;
    if (candidate.accepted_forward > current.accepted_forward)
        return true;
    if (candidate.blocked_forward < current.blocked_forward)
        return true;
    return candidate.actionful_slots > current.actionful_slots;
}

int ratio_milli_or_zero(int numerator, int denominator)
{
    if (denominator <= 0)
        return 0;
    return static_cast<int>(
        std::llround(1000.0 * static_cast<double>(numerator) /
                     static_cast<double>(denominator)));
}

void append_epibt_macro_pre_rollout_trace_fields(
    std::ostream& out,
    const EpibtMacroPreRolloutAdmissionSummary& summary)
{
    out << " pre_rollout_checked=" << (summary.checked ? 1 : 0)
        << " pre_rollout_admitted=" << (summary.admitted ? 1 : 0)
        << " pre_rollout_gate_reason=" << summary.reason
        << " pre_rollout_fallback_imminent="
        << (summary.fallback_imminent ? 1 : 0)
        << " pre_rollout_low_actionful_high_blocked="
        << (summary.low_actionful_high_blocked ? 1 : 0)
        << " pre_rollout_severe_blocked="
        << (summary.severe_blocked ? 1 : 0)
        << " pre_rollout_immediate_strong_gain="
        << (summary.immediate_strong_gain ? 1 : 0)
        << " pre_rollout_low_quality_immediate_supported="
        << (summary.low_quality_immediate_supported ? 1 : 0)
        << " pre_rollout_base_actionful_ratio_milli="
        << summary.base_actionful_ratio_milli
        << " pre_rollout_base_blocked_ratio_milli="
        << summary.base_blocked_ratio_milli
        << " pre_rollout_immediate_accepted_gain="
        << summary.immediate_accepted_gain
        << " pre_rollout_immediate_blocked_reduction="
        << summary.immediate_blocked_reduction;
}

void append_epibt_macro_base_gate_trace_fields(
    std::ostream& out,
    const EpibtMacroBaseAdmissionSummary& summary)
{
    out << " base_gate_checked=" << (summary.checked ? 1 : 0)
        << " base_gate_admitted=" << (summary.admitted ? 1 : 0)
        << " base_gate_reason=" << summary.reason
        << " base_gate_high_blocked_count="
        << (summary.high_blocked_count ? 1 : 0)
        << " base_gate_low_actionful_ratio="
        << (summary.low_actionful_ratio ? 1 : 0)
        << " base_gate_high_blocked_ratio="
        << (summary.high_blocked_ratio ? 1 : 0)
        << " base_gate_fallback_imminent="
        << (summary.fallback_imminent ? 1 : 0)
        << " base_gate_actionful_ratio_milli="
        << summary.base_actionful_ratio_milli
        << " base_gate_blocked_ratio_milli="
        << summary.base_blocked_ratio_milli;
}

bool should_choose_candidate_over_current(
    const ExternalPlannerProposal& candidate,
    const ExternalPlannerProposal& current)
{
    if (!candidate.success)
        return false;
    if (!current.success)
        return true;
    return proposal_metrics_no_regression_with_gain(candidate, current);
}

bool should_choose_city_subset_primary_over_local_cluster(
    const ExternalPlannerProposal& subset_primary,
    const ExternalPlannerProposal& local_cluster)
{
    return should_choose_repair_candidate_over_local_cluster(subset_primary, local_cluster);
}

bool should_choose_open_structured_over_windowed_primary_subset(
    const ExternalPlannerProposal& structured_repair,
    const ExternalPlannerProposal& windowed_primary_subset)
{
    if (!structured_repair.success)
        return false;
    if (!windowed_primary_subset.success)
        return true;
    if (structured_repair.accepted_forward <= windowed_primary_subset.accepted_forward)
        return false;
    return structured_repair.blocked_forward <= windowed_primary_subset.blocked_forward;
}

bool should_choose_repair_candidate_over_local_cluster(
    const ExternalPlannerProposal& repair_candidate,
    const ExternalPlannerProposal& local_cluster)
{
    return should_choose_candidate_over_current(repair_candidate, local_cluster);
}

void mark_city_subset_primary_lost_to_local_cluster_arbitration()
{
    if (external_planner_diagnostics_accumulator.short_horizon_subset_primary_commits > 0)
    {
        external_planner_diagnostics_accumulator.short_horizon_subset_primary_commits -= 1;
    }
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_fallbacks += 1;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_commit = 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_reason =
        "lost_to_local_cluster_arbitration";
}

void emit_city_strict_subset_primary_arbitration_trace(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& subset_primary,
    const ExternalPlannerProposal& local_cluster,
    const char* winner)
{
    std::cout << "[LORR_CITY_STRICT_SUBSET_PRIMARY_ARBITRATION]"
              << " timestep=" << env.curr_timestep
              << " planner_cycle=" << current_planner_cycle()
              << " winner=" << winner
              << " subset_success=" << (subset_primary.success ? 1 : 0)
              << " subset_profile=" << subset_primary.policy_name
              << " subset_accepted_fw=" << subset_primary.accepted_forward
              << " subset_blocked_fw=" << subset_primary.blocked_forward
              << " subset_actionful_slots=" << subset_primary.actionful_slots
              << " local_success=" << (local_cluster.success ? 1 : 0)
              << " local_profile=" << local_cluster.policy_name
              << " local_accepted_fw=" << local_cluster.accepted_forward
              << " local_blocked_fw=" << local_cluster.blocked_forward
              << " local_actionful_slots=" << local_cluster.actionful_slots
              << std::endl;
}

bool should_commit_goal_close_bypass(const ExternalPlannerProposal& proposal)
{
    if (proposal.rejection_reason != "goal_close_stagnation")
        return false;
    if (proposal.horizon > 2 || proposal.active_slots < 8)
        return false;

    const double actionful_ratio = proposal_actionful_ratio(proposal);
    const double acceptance_ratio = proposal_acceptance_ratio(proposal);
    const double blocked_forward_ratio = proposal_blocked_forward_ratio(proposal);
    return actionful_ratio >= 0.18 &&
           acceptance_ratio >= 0.55 &&
           blocked_forward_ratio <= 0.35;
}

GoalCloseTerminalDecision choose_goal_close_terminal_decision(
    const ExternalPlannerProposal& proposal)
{
    if (proposal.rejection_reason != "goal_close_stagnation")
        return GoalCloseTerminalDecision::abstain;
    if (proposal.horizon > 2 || proposal.active_slots < 8)
        return GoalCloseTerminalDecision::abstain;

    const double actionful_ratio = proposal_actionful_ratio(proposal);
    const double acceptance_ratio = proposal_acceptance_ratio(proposal);
    const double blocked_forward_ratio = proposal_blocked_forward_ratio(proposal);
    const double step0_goal_close_ratio =
        proposal.step0_active_slots <= 0
            ? 0.0
            : static_cast<double>(proposal.step0_goal_close_agents) /
                  proposal.step0_active_slots;

    const bool goal_close_dominant = step0_goal_close_ratio >= 0.50;
    if (!goal_close_dominant)
        return GoalCloseTerminalDecision::abstain;

    if (actionful_ratio >= 0.18 &&
        acceptance_ratio >= 0.55 &&
        blocked_forward_ratio <= 0.35)
    {
        return GoalCloseTerminalDecision::commit;
    }

    return GoalCloseTerminalDecision::fallback;
}

bool should_commit_open_blocked_bypass(
    const ExternalPlannerProposal& proposal,
    const SharedEnvironment& env)
{
    if (!is_generic_open_empty_map(env))
        return false;
    if (proposal.rejection_reason != "raw_blocked_forward_ratio" &&
        proposal.rejection_reason != "blocked_forward_ratio")
    {
        return false;
    }
    if (proposal.horizon > 2 || proposal.active_slots < 8)
        return false;

    const double actionful_ratio = proposal_actionful_ratio(proposal);
    const double acceptance_ratio = proposal_acceptance_ratio(proposal);
    const double blocked_forward_ratio = proposal_blocked_forward_ratio(proposal);
    return actionful_ratio >= 0.20 &&
           acceptance_ratio >= 0.60 &&
           blocked_forward_ratio <= 0.40;
}

bool should_commit_sparse_step0_bypass(
    const ExternalPlannerProposal& proposal,
    const SharedEnvironment& env)
{
    if (!is_sparse_open_map(env))
        return false;
    if (proposal.rejection_reason != "sparse_step0_early_fallback")
        return false;
    if (proposal.horizon > 2 || proposal.active_slots < 8)
        return false;

    const double actionful_ratio = proposal_actionful_ratio(proposal);
    const double acceptance_ratio = proposal_acceptance_ratio(proposal);
    const double blocked_forward_ratio = proposal_blocked_forward_ratio(proposal);
    return actionful_ratio >= 0.22 &&
           acceptance_ratio >= 0.55 &&
           blocked_forward_ratio <= 0.36;
}

bool should_commit_dense_structured_shadow_window(
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& proposal)
{
    if (!dense_structured_shadow_commit_enabled())
        return false;
    if (policy.name != "dense_structured")
        return false;
    if (proposal.rejection_reason != "shadow_mode" ||
        proposal.shadow_diagnostic_reason != "accepted")
    {
        return false;
    }
    if (proposal.horizon > 5 || proposal.active_slots < policy.min_active_agents)
        return false;

    const double actionful_ratio = proposal_actionful_ratio(proposal);
    const double acceptance_ratio = proposal_acceptance_ratio(proposal);
    const double blocked_forward_ratio = proposal_blocked_forward_ratio(proposal);
    return actionful_ratio >= std::max(0.34, policy.min_actionful_ratio) &&
           acceptance_ratio >= 0.80 &&
           blocked_forward_ratio <= std::min(0.18, policy.max_blocked_forward_ratio);
}

std::vector<int> adjacent_locations(const SharedEnvironment& env, int location)
{
    std::vector<int> out;
    if (location < 0 || location >= static_cast<int>(env.map.size()) || env.map[location] != 0)
        return out;

    const int row = location / env.cols;
    const int col = location % env.cols;
    const int deltas[4] = {-env.cols, env.cols, -1, 1};
    for (int direction = 0; direction < 4; ++direction)
    {
        const int next = location + deltas[direction];
        if (direction == 0 && row == 0)
            continue;
        if (direction == 1 && row + 1 >= env.rows)
            continue;
        if (direction == 2 && col == 0)
            continue;
        if (direction == 3 && col + 1 >= env.cols)
            continue;
        if (next < 0 || next >= static_cast<int>(env.map.size()) || env.map[next] != 0)
            continue;
        out.push_back(next);
    }
    return out;
}

bool locations_adjacent(const SharedEnvironment& env, int lhs, int rhs)
{
    if (lhs < 0 || rhs < 0 || lhs >= static_cast<int>(env.map.size()) ||
        rhs >= static_cast<int>(env.map.size()))
    {
        return false;
    }
    return DefaultPlanner::validateMove(lhs, rhs, &env);
}

double blocked_forward_penalty_weight(int step, int horizon)
{
    if (horizon <= 1)
        return 1.0;
    const double progress = static_cast<double>(step) / static_cast<double>(horizon - 1);
    return 1.0 - 0.65 * progress;
}

bool uses_weighted_blocked_forward_penalty(const ExternalPlannerPolicy& policy)
{
    return policy.name == "open_balanced" || policy.name == "sparse_open_balanced";
}

double raw_blocked_cluster_tier_multiplier(int cluster_size)
{
    if (cluster_size >= 4)
        return 0.65;
    if (cluster_size == 3)
        return 0.78;
    if (cluster_size == 2)
        return 0.90;
    return 1.0;
}

double raw_blocked_forward_ratio_cap(
    const ExternalPlannerPolicy& policy,
    double mean_blocked_cluster_size)
{
    if (!uses_weighted_blocked_forward_penalty(policy))
        return std::numeric_limits<double>::infinity();

    if (mean_blocked_cluster_size >= 3.5)
        return std::max(0.50, policy.max_blocked_forward_ratio + 0.14);
    if (mean_blocked_cluster_size >= 2.5)
        return std::max(0.47, policy.max_blocked_forward_ratio + 0.12);
    return std::max(0.44, policy.max_blocked_forward_ratio + 0.10);
}

int local_conflict_score(
    int location,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts,
    const std::set<int>& reserved_locations)
{
    int score = 0;
    auto it = next_request_counts.find(location);
    if (it != next_request_counts.end())
        score += it->second * 4;

    for (int neighbor : adjacent_locations(env, location))
    {
        if (reserved_locations.find(neighbor) != reserved_locations.end())
            score += 1;
    }
    return score;
}

DetourChoice try_find_generic_open_detour(
    const State& prev_state,
    int goal_location,
    int requested_next_location,
    const SharedEnvironment& env,
    bool sparse_mode,
    int frontier_conflict_size,
    const std::unordered_map<int, int>& next_request_counts,
    const std::set<int>& reserved_locations,
    const std::set<std::pair<int, int>>& accepted_edges)
{
    DetourChoice best;
    const int current_cost = CombinedTrackGuidance::shortest_path_cost(
        env, prev_state.location, goal_location);
    if (current_cost >= INT_MAX / 8)
        return best;

    const int requested_future_cost =
        CombinedTrackGuidance::shortest_path_cost(env, requested_next_location, goal_location);
    if (requested_future_cost >= INT_MAX / 8)
        return best;
    const int requested_transition_penalty =
        CombinedTrackGuidance::transition_penalty(prev_state.location, requested_next_location);
    const int requested_guidance_total = requested_transition_penalty + requested_future_cost;
    const int requested_conflict_score =
        local_conflict_score(requested_next_location, env, next_request_counts, reserved_locations);

    int best_score = INT_MAX;
    for (int neighbor : adjacent_locations(env, prev_state.location))
    {
        if (neighbor == requested_next_location)
            continue;

        Action action = Action::W;
        if (!try_resolve_action_for_next_location(prev_state, neighbor, env, action) ||
            action == Action::W)
        {
            continue;
        }

        const State next_state = rollout_next_state_simple(prev_state, action, env);
        const bool moved = next_state.location != prev_state.location;
        if (moved)
        {
            const auto reverse_edge = std::make_pair(next_state.location, prev_state.location);
            if (reserved_locations.find(next_state.location) != reserved_locations.end() ||
                accepted_edges.find(reverse_edge) != accepted_edges.end())
            {
                continue;
            }
        }

        const int future_cost = CombinedTrackGuidance::shortest_path_cost(
            env, next_state.location, goal_location);
        if (future_cost >= INT_MAX / 8)
            continue;

        const int turn_penalty = moved ? 0 : 6;
        const int transition_penalty =
            moved ? CombinedTrackGuidance::transition_penalty(prev_state.location, next_state.location)
                  : 0;
        const int guidance_total = transition_penalty + future_cost;
        if (guidance_total > requested_guidance_total)
            continue;

        const int detour_conflict_score =
            local_conflict_score(next_state.location, env, next_request_counts, reserved_locations);
        const int required_conflict_drop = sparse_mode ? 2 : 1;
        if (detour_conflict_score > requested_conflict_score - required_conflict_drop)
            continue;

        if (sparse_mode)
        {
            if (frontier_conflict_size < 3)
                continue;
            if (future_cost > requested_future_cost)
                continue;
        }

        const int score =
            guidance_total * 32 + detour_conflict_score * 8 + turn_penalty;
        if (score >= best_score)
            continue;

        best_score = score;
        best.found = true;
        best.moved = moved;
        best.next_location = next_state.location;
        best.action = action;
        best.next_state = next_state;
    }

    return best;
}

LocalActionOption build_local_action_option(
    const LocalClusterAgent& agent,
    const State& prev_state,
    const State& next_state,
    Action action,
    bool base_action,
    int goal_location,
    const SharedEnvironment& env)
{
    LocalActionOption option;
    option.action = action;
    option.next_state = next_state;
    option.base_action = base_action;
    option.moved = next_state.location != prev_state.location;
    option.goal_reached = next_state.location == goal_location;
    option.future_cost =
        CombinedTrackGuidance::shortest_path_cost(env, next_state.location, goal_location);
    if (option.future_cost >= INT_MAX / 8)
        option.future_cost = INT_MAX / 8;
    option.goal_progress = option.future_cost < agent.lower_bound;
    option.guidance_total =
        option.future_cost >= INT_MAX / 8
            ? INT_MAX / 8
            : option.future_cost +
                  (option.moved ? CombinedTrackGuidance::transition_penalty(
                                      prev_state.location, next_state.location)
                                : 0);
    return option;
}

bool local_option_accepts_requested_forward(
    const LocalClusterAgent& agent,
    const LocalActionOption& option)
{
    return agent.requested_forward && option.action == Action::FW &&
           option.next_state.location == agent.next_location;
}

LocalClusterJointObjective evaluate_local_cluster_joint_objective(
    const std::vector<LocalClusterAgent>& cluster,
    const std::unordered_map<int, LocalActionOption>& chosen_options);

LocalClusterJointObjective evaluate_local_cluster_joint_objective_against_baseline(
    const std::vector<LocalClusterAgent>& cluster,
    const std::unordered_map<int, LocalActionOption>& chosen_options,
    const LocalClusterShadowEvaluation& baseline);

bool joint_objective_better_than(
    const LocalClusterJointObjective& lhs,
    const LocalClusterJointObjective& rhs);

bool global_base_objective_better_than(
    const LocalClusterJointObjective& lhs,
    const LocalClusterJointObjective& rhs);

std::vector<LocalActionOption> enumerate_local_action_options(
    const LocalClusterAgent& agent,
    const State& prev_state,
    const SharedEnvironment& env,
    bool sparse_mode,
    const std::unordered_map<int, int>& next_request_counts,
    int option_limit = 5)
{
    std::vector<LocalActionOption> options;
    std::set<std::tuple<int, int, int>> seen;

    auto push_option = [&](Action action, const State& next_state, bool base_action) {
        const auto key =
            std::make_tuple(static_cast<int>(action), next_state.location, next_state.orientation);
        if (!seen.insert(key).second)
            return;
        options.push_back(build_local_action_option(
            agent, prev_state, next_state, action, base_action, agent.goal_location, env));
    };

    push_option(Action::W, rollout_next_state_simple(prev_state, Action::W, env), false);

    Action base_action = agent.base_action;
    State base_state = rollout_next_state_simple(prev_state, base_action, env);
    push_option(base_action, base_state, true);

    for (Action action : {Action::CR, Action::CCR, Action::FW})
    {
        State next_state = rollout_next_state_simple(prev_state, action, env);
        if (action == Action::FW && next_state.location == prev_state.location)
            continue;
        push_option(action, next_state, action == base_action);
    }

    const DetourChoice detour = try_find_generic_open_detour(
        prev_state,
        agent.goal_location,
        agent.next_location,
        env,
        sparse_mode,
        agent.next_conflict,
        next_request_counts,
        {},
        {});
    if (detour.found)
        push_option(detour.action, detour.next_state, detour.action == base_action);

    auto score_option = [&](const LocalActionOption& option) {
        int score = 0;
        if (option.goal_reached)
            score += 2000;
        if (option.goal_progress)
            score += 600;
        if (option.base_action)
            score += 180;
        if (option.moved)
            score += 120;
        if (agent.yield_priority && option.moved)
            score += 900;
        if (agent.yield_priority && option.goal_progress)
            score += 450;
        if (agent.yield_priority && option.action == Action::W)
            score -= 420;
        if (agent.lower_bound <= 2 && option.goal_progress)
            score += 180;
        score -= std::min(option.guidance_total, INT_MAX / 16);
        score -= agent.next_conflict * 18;
        if (!option.moved && option.action != Action::W)
            score -= 20;
        return score;
    };

    std::sort(options.begin(), options.end(), [&](const auto& lhs, const auto& rhs) {
        const int lhs_score = score_option(lhs);
        const int rhs_score = score_option(rhs);
        if (lhs_score != rhs_score)
            return lhs_score > rhs_score;
        if (lhs.guidance_total != rhs.guidance_total)
            return lhs.guidance_total < rhs.guidance_total;
        if (lhs.moved != rhs.moved)
            return lhs.moved > rhs.moved;
        return static_cast<int>(lhs.action) < static_cast<int>(rhs.action);
    });

    option_limit = std::max(1, std::min(option_limit, 8));
    if (static_cast<int>(options.size()) > option_limit)
        options.resize(option_limit);
    return options;
}

bool cluster_agents_connected(
    const LocalClusterAgent& lhs,
    const LocalClusterAgent& rhs,
    const std::vector<State>& simulated_states)
{
    if (lhs.next_location == rhs.next_location)
        return true;
    const State& lhs_state = simulated_states[lhs.agent_id];
    const State& rhs_state = simulated_states[rhs.agent_id];
    if (lhs.next_location == rhs_state.location || rhs.next_location == lhs_state.location)
        return true;
    if (lhs_state.location == rhs_state.location)
        return true;
    return false;
}

std::vector<std::vector<LocalClusterAgent>> build_local_focus_clusters(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts)
{
    std::vector<LocalClusterAgent> focus_agents;
    focus_agents.reserve(frontier.size());
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        const bool near_goal = candidate.lower_bound <= 2;
        const bool conflict_cluster =
            candidate.next_conflict >= 2 ||
            next_request_counts.at(candidate.next_location) >= 2;
        if (!near_goal && !conflict_cluster)
            continue;

        Action base_action = Action::W;
        if (!try_resolve_action_for_next_location(
                simulated_states[candidate.agent_id], candidate.next_location, env, base_action))
        {
            base_action = Action::W;
        }
        LocalClusterAgent agent;
        agent.agent_id = candidate.agent_id;
        agent.goal_location = candidate.goal_location;
        agent.lower_bound = candidate.lower_bound;
        agent.next_location = candidate.next_location;
        agent.next_conflict = candidate.next_conflict;
        agent.base_action = base_action;
        Action guided_action = Action::W;
        agent.requested_forward =
            try_resolve_action_for_next_location(
                simulated_states[candidate.agent_id], candidate.next_location, env, guided_action) &&
            guided_action == Action::FW;
        focus_agents.push_back(agent);
    }

    std::vector<std::vector<LocalClusterAgent>> clusters;
    std::vector<char> visited(focus_agents.size(), 0);
    for (std::size_t i = 0; i < focus_agents.size(); ++i)
    {
        if (visited[i])
            continue;
        visited[i] = 1;
        std::vector<LocalClusterAgent> cluster;
        std::queue<std::size_t> queue;
        queue.push(i);
        while (!queue.empty())
        {
            const std::size_t current = queue.front();
            queue.pop();
            cluster.push_back(focus_agents[current]);
            for (std::size_t j = 0; j < focus_agents.size(); ++j)
            {
                if (visited[j])
                    continue;
                if (!cluster_agents_connected(
                        focus_agents[current], focus_agents[j], simulated_states))
                {
                    continue;
                }
                visited[j] = 1;
                queue.push(j);
            }
        }
        clusters.push_back(std::move(cluster));
    }

    std::sort(clusters.begin(), clusters.end(), [](const auto& lhs, const auto& rhs) {
        const int lhs_conflict = std::accumulate(
            lhs.begin(), lhs.end(), 0, [](int sum, const LocalClusterAgent& agent) {
                return sum + agent.next_conflict;
            });
        const int rhs_conflict = std::accumulate(
            rhs.begin(), rhs.end(), 0, [](int sum, const LocalClusterAgent& agent) {
                return sum + agent.next_conflict;
            });
        if (lhs_conflict != rhs_conflict)
            return lhs_conflict > rhs_conflict;
        return lhs.size() > rhs.size();
    });
    return clusters;
}

LocalFocusClusterSummary summarize_local_focus_clusters(
    const std::vector<std::vector<LocalClusterAgent>>& clusters)
{
    LocalFocusClusterSummary summary;
    summary.cluster_count = static_cast<int>(clusters.size());
    for (const auto& cluster : clusters)
    {
        const std::size_t cluster_size = cluster.size();
        if (summary.cluster_size_histogram.size() <= cluster_size)
            summary.cluster_size_histogram.resize(cluster_size + 1, 0);
        summary.cluster_size_histogram[cluster_size] += 1;
        summary.max_cluster_size =
            std::max(summary.max_cluster_size, static_cast<int>(cluster_size));
        bool size2_near_goal = false;
        bool size2_contested = false;
        for (const LocalClusterAgent& agent : cluster)
        {
            summary.focus_agents += 1;
            if (agent.lower_bound <= 2)
            {
                summary.near_goal_agents += 1;
                size2_near_goal = true;
            }
            if (agent.next_conflict >= 2)
            {
                summary.contested_agents += 1;
                size2_contested = true;
            }
        }
        if (cluster_size == 2)
        {
            if (size2_near_goal)
                summary.size2_near_goal_cluster_count += 1;
            if (size2_contested)
                summary.size2_contested_cluster_count += 1;
        }
    }
    return summary;
}

void record_strict_short_horizon_gate_decision(
    const ExternalPlannerPolicy& policy,
    const LocalFocusClusterSummary& summary,
    bool admitted)
{
    external_planner_diagnostics_accumulator.strict_short_horizon_gate_checks += 1;
    if (admitted)
    {
        external_planner_diagnostics_accumulator.strict_short_horizon_gate_admits += 1;
        external_planner_diagnostics_accumulator.strict_short_horizon_gate_admit_focus_agents +=
            summary.focus_agents;
        external_planner_diagnostics_accumulator
            .strict_short_horizon_gate_admit_near_goal_agents += summary.near_goal_agents;
        external_planner_diagnostics_accumulator
            .strict_short_horizon_gate_admit_contested_agents += summary.contested_agents;
        external_planner_diagnostics_accumulator.strict_short_horizon_gate_admit_cluster_count +=
            summary.cluster_count;
        external_planner_diagnostics_accumulator
            .strict_short_horizon_gate_admit_max_cluster_size += summary.max_cluster_size;
    }
    else
    {
        external_planner_diagnostics_accumulator.strict_short_horizon_gate_rejects += 1;
        external_planner_diagnostics_accumulator.strict_short_horizon_gate_reject_focus_agents +=
            summary.focus_agents;
        external_planner_diagnostics_accumulator
            .strict_short_horizon_gate_reject_near_goal_agents += summary.near_goal_agents;
        external_planner_diagnostics_accumulator
            .strict_short_horizon_gate_reject_contested_agents += summary.contested_agents;
        external_planner_diagnostics_accumulator.strict_short_horizon_gate_reject_cluster_count +=
            summary.cluster_count;
        external_planner_diagnostics_accumulator
            .strict_short_horizon_gate_reject_max_cluster_size += summary.max_cluster_size;
    }

    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_checked = 1;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_admitted =
        admitted ? 1 : 0;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_focus_agents =
        summary.focus_agents;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_near_goal_agents =
        summary.near_goal_agents;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_contested_agents =
        summary.contested_agents;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_cluster_count =
        summary.cluster_count;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_max_cluster_size =
        summary.max_cluster_size;
    external_planner_diagnostics_accumulator.last_strict_short_horizon_gate_profile = policy.name;
}

bool should_admit_city_strict_short_horizon_local_cluster(
    int frontier_size,
    const LocalFocusClusterSummary& summary)
{
    const int focus_limit = std::max(18, frontier_size / 5);
    if (summary.focus_agents > focus_limit)
        return false;

    const bool dense_local_conflict =
        summary.contested_agents >= 2 &&
        summary.contested_agents * 2 >= summary.focus_agents;
    const bool near_goal_congestion =
        summary.near_goal_agents >= 2 &&
        summary.near_goal_agents * 3 >= summary.focus_agents &&
        summary.cluster_count <= std::max(5, frontier_size / 10);

    return dense_local_conflict || near_goal_congestion;
}

bool should_admit_warehouse_strict_short_horizon_local_cluster(
    int frontier_size,
    const LocalFocusClusterSummary& summary)
{
    if (frontier_size > 96)
        return false;

    const int focus_limit = std::max(8, frontier_size / 3);
    if (summary.focus_agents > focus_limit)
        return false;

    const bool dense_local_conflict =
        summary.contested_agents >= 2 &&
        summary.contested_agents * 3 >= summary.focus_agents * 2 &&
        summary.cluster_count <= std::max(3, frontier_size / 24);
    const bool near_goal_congestion =
        summary.near_goal_agents >= 2 &&
        summary.near_goal_agents * 2 >= summary.focus_agents &&
        summary.cluster_count <= 2;

    return dense_local_conflict || near_goal_congestion;
}

bool should_admit_strict_short_horizon_local_cluster(
    const ExternalPlannerPolicy& policy,
    int frontier_size,
    const LocalFocusClusterSummary& summary)
{
    if (frontier_size <= 0 || summary.focus_agents == 0 || summary.cluster_count == 0)
        return false;
    if (summary.max_cluster_size < 2)
        return false;

    if (policy.name == "warehouse_strict")
    {
        return should_admit_warehouse_strict_short_horizon_local_cluster(
            frontier_size, summary);
    }

    return should_admit_city_strict_short_horizon_local_cluster(frontier_size, summary);
}

Action base_window_action_for_step(
    const ExternalPlannerProposal& base_proposal,
    int agent_id,
    int step)
{
    if (agent_id < 0 || agent_id >= static_cast<int>(base_proposal.actions.size()))
        return Action::W;
    if (step < 0 || step >= static_cast<int>(base_proposal.actions[agent_id].size()))
        return Action::W;
    return base_proposal.actions[agent_id][step];
}

std::uint64_t epibt_macro_edge_key(int from, int to)
{
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(from)) << 32) |
           static_cast<std::uint32_t>(to);
}

int manhattan_distance_cells(int lhs, int rhs, int cols)
{
    if (lhs < 0 || rhs < 0 || cols <= 0)
        return INT_MAX / 8;
    return std::abs(lhs / cols - rhs / cols) + std::abs(lhs % cols - rhs % cols);
}

bool epibt_macro_operation_is_useful_shape(const std::vector<Action>& actions)
{
    for (int i = static_cast<int>(actions.size()) - 1; i >= 0; --i)
    {
        if (actions[i] == Action::FW)
            break;
        if (actions[i] == Action::CR || actions[i] == Action::CCR)
            return false;
    }

    for (std::size_t i = 0; i < actions.size(); ++i)
    {
        for (std::size_t j = i + 1; j < actions.size() && actions[j] != Action::FW; ++j)
        {
            if ((actions[i] == Action::CR && actions[j] == Action::CCR) ||
                (actions[i] == Action::CCR && actions[j] == Action::CR))
            {
                return false;
            }
        }
    }

    for (std::size_t i = 0; i < actions.size(); ++i)
    {
        for (std::size_t j = i + 1; j < actions.size() && actions[j] != Action::FW; ++j)
        {
            for (std::size_t k = j + 1; k < actions.size() && actions[k] != Action::FW; ++k)
            {
                if ((actions[i] == Action::CR || actions[i] == Action::CCR) &&
                    actions[i] == actions[j] && actions[j] == actions[k])
                {
                    return false;
                }
            }
        }
    }

    return true;
}

void generate_epibt_macro_operations(
    int depth,
    std::vector<Action>& prefix,
    std::vector<EpibtMacroOperation>& out)
{
    if (static_cast<int>(prefix.size()) == depth)
    {
        if (epibt_macro_operation_is_useful_shape(prefix))
        {
            EpibtMacroOperation operation;
            operation.depth = depth;
            operation.actions = prefix;
            out.push_back(std::move(operation));
        }
        return;
    }

    for (Action action : {Action::W, Action::CR, Action::CCR, Action::FW})
    {
        prefix.push_back(action);
        generate_epibt_macro_operations(depth, prefix, out);
        prefix.pop_back();
    }
}

const std::vector<EpibtMacroOperation>& epibt_macro_operation_catalog()
{
    static const std::vector<EpibtMacroOperation> catalog = [] {
        std::vector<EpibtMacroOperation> operations;
        std::vector<Action> prefix;
        generate_epibt_macro_operations(3, prefix, operations);
        generate_epibt_macro_operations(4, prefix, operations);
        std::stable_sort(
            operations.begin(),
            operations.end(),
            [](const EpibtMacroOperation& lhs, const EpibtMacroOperation& rhs) {
                if (lhs.depth != rhs.depth)
                    return lhs.depth < rhs.depth;
                return lhs.actions < rhs.actions;
            });
        return operations;
    }();
    return catalog;
}

std::vector<EpibtBaseReservationLayer> build_epibt_base_reservation_layers(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal,
    int max_depth)
{
    std::vector<EpibtBaseReservationLayer> layers(max_depth);
    std::vector<State> simulated_states = env.curr_states;
    const int agent_count =
        std::min(env.num_of_agents, static_cast<int>(simulated_states.size()));
    constexpr std::uint64_t kNoEdge = std::numeric_limits<std::uint64_t>::max();

    for (int step = 0; step < max_depth; ++step)
    {
        EpibtBaseReservationLayer& layer = layers[step];
        layer.agent_locations.assign(env.num_of_agents, -1);
        layer.agent_edges.assign(env.num_of_agents, kNoEdge);

        std::vector<State> next_states = simulated_states;
        for (int agent_id = 0; agent_id < agent_count; ++agent_id)
        {
            const State& prev_state = simulated_states[agent_id];
            const Action action = base_window_action_for_step(base_proposal, agent_id, step);
            const State next_state = rollout_next_state_simple(prev_state, action, env);
            next_states[agent_id] = next_state;
            layer.location_counts[next_state.location] += 1;
            layer.agent_locations[agent_id] = next_state.location;

            if (next_state.location != prev_state.location)
            {
                const std::uint64_t key =
                    epibt_macro_edge_key(prev_state.location, next_state.location);
                layer.edge_counts[key] += 1;
                layer.agent_edges[agent_id] = key;
            }
        }
        simulated_states.swap(next_states);
    }

    return layers;
}

std::vector<int> select_epibt_macro_diagnostic_agents(
    const ShortHorizonSubsetContext& context,
    const std::vector<PlannerFrontierCandidate>& frontier,
    int max_agents)
{
    std::vector<int> selected;
    std::unordered_set<int> seen;
    selected.reserve(std::min<int>(max_agents, frontier.size()));

    auto push_agent = [&](int agent_id) {
        if (max_agents <= 0 || static_cast<int>(selected.size()) >= max_agents)
            return;
        if (agent_id < 0 || !seen.insert(agent_id).second)
            return;
        selected.push_back(agent_id);
    };
    auto push_agents = [&](const std::vector<int>& agent_ids) {
        for (int agent_id : agent_ids)
            push_agent(agent_id);
    };

    push_agents(context.step0_unresolved_forward_agent_ids);
    push_agents(context.step0_contested_next_hop_agent_ids);
    push_agents(context.step0_near_goal_agent_ids);
    for (const auto& cluster : context.step0_local_cluster_agent_ids)
        push_agents(cluster);
    for (const PlannerFrontierCandidate& candidate : frontier)
        push_agent(candidate.agent_id);

    return selected;
}

void record_epibt_macro_diagnostic(
    const SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result)
{
    if (!epibt_macro_diagnostics_enabled())
        return;
    if (!is_epibt_macro_diagnostic_policy(build_result.policy, env))
        return;
    if (!epibt_macro_diagnostics_cycle_admitted())
    {
        LORR_PROFILE_COUNT("combined.planner.epibt_macro_diagnostic_sample_skip");
        return;
    }

    const int max_depth = epibt_macro_diagnostics_max_depth();
    const int max_agents = epibt_macro_diagnostics_max_agents();
    const std::vector<EpibtMacroOperation>& catalog = epibt_macro_operation_catalog();

    EpibtMacroDiagnosticSummary summary;
    for (const EpibtMacroOperation& operation : catalog)
    {
        if (operation.depth == 3)
            summary.catalog_depth3_ops += 1;
        else if (operation.depth == 4)
            summary.catalog_depth4_ops += 1;
    }

    const std::vector<PlannerFrontierCandidate> frontier = collect_active_frontier(env);
    summary.frontier_size = static_cast<int>(frontier.size());
    const std::vector<int> candidate_agent_ids =
        select_epibt_macro_diagnostic_agents(
            build_result.subset_context, frontier, max_agents);
    summary.candidate_agents = static_cast<int>(candidate_agent_ids.size());

    std::unordered_map<int, PlannerFrontierCandidate> frontier_by_agent;
    frontier_by_agent.reserve(frontier.size());
    for (const PlannerFrontierCandidate& candidate : frontier)
        frontier_by_agent.emplace(candidate.agent_id, candidate);

    const std::vector<EpibtBaseReservationLayer> base_reservations =
        build_epibt_base_reservation_layers(env, build_result.proposal, max_depth);
    constexpr std::uint64_t kNoEdge = std::numeric_limits<std::uint64_t>::max();

    for (int agent_id : candidate_agent_ids)
    {
        if (agent_id < 0 || agent_id >= static_cast<int>(env.curr_states.size()))
            continue;
        auto frontier_it = frontier_by_agent.find(agent_id);
        if (frontier_it == frontier_by_agent.end())
            continue;

        const PlannerFrontierCandidate& candidate = frontier_it->second;
        const int current_distance =
            manhattan_distance_cells(env.curr_states[agent_id].location,
                                     candidate.goal_location,
                                     env.cols);
        bool agent_has_valid_op = false;

        for (const EpibtMacroOperation& operation : catalog)
        {
            if (operation.depth > max_depth)
                continue;

            State state = env.curr_states[agent_id];
            bool valid = true;
            int forward_steps = 0;
            int turn_steps = 0;
            int wait_steps = 0;
            int footprint_conflicts = 0;
            int endpoint_conflicts = 0;

            for (int step = 0; step < operation.depth; ++step)
            {
                const Action action = operation.actions[step];
                const State prev_state = state;
                state = rollout_next_state_simple(prev_state, action, env);

                if (action == Action::FW)
                {
                    if (state.location == prev_state.location)
                    {
                        valid = false;
                        break;
                    }
                    forward_steps += 1;
                }
                else if (action == Action::CR || action == Action::CCR)
                {
                    turn_steps += 1;
                }
                else
                {
                    wait_steps += 1;
                }

                bool step_conflict = false;
                if (step < static_cast<int>(base_reservations.size()))
                {
                    const EpibtBaseReservationLayer& layer = base_reservations[step];
                    int location_count = 0;
                    auto loc_it = layer.location_counts.find(state.location);
                    if (loc_it != layer.location_counts.end())
                        location_count = loc_it->second;
                    if (agent_id < static_cast<int>(layer.agent_locations.size()) &&
                        layer.agent_locations[agent_id] == state.location)
                    {
                        location_count -= 1;
                    }
                    if (location_count > 0)
                        step_conflict = true;

                    if (state.location != prev_state.location)
                    {
                        const std::uint64_t reverse_edge =
                            epibt_macro_edge_key(state.location, prev_state.location);
                        int edge_count = 0;
                        auto edge_it = layer.edge_counts.find(reverse_edge);
                        if (edge_it != layer.edge_counts.end())
                            edge_count = edge_it->second;
                        if (agent_id < static_cast<int>(layer.agent_edges.size()) &&
                            layer.agent_edges[agent_id] == reverse_edge &&
                            reverse_edge != kNoEdge)
                        {
                            edge_count -= 1;
                        }
                        if (edge_count > 0)
                            step_conflict = true;
                    }
                }

                if (step_conflict)
                {
                    footprint_conflicts += 1;
                    if (step + 1 == operation.depth)
                        endpoint_conflicts += 1;
                }
            }

            if (!valid)
                continue;

            agent_has_valid_op = true;
            summary.valid_ops += 1;
            summary.footprint_conflicts += footprint_conflicts;
            summary.endpoint_conflicts += endpoint_conflicts;

            const int final_distance =
                manhattan_distance_cells(state.location, candidate.goal_location, env.cols);
            const int distance_gain =
                current_distance >= INT_MAX / 8 || final_distance >= INT_MAX / 8
                    ? 0
                    : current_distance - final_distance;
            const int score = distance_gain * 100 + forward_steps * 12 -
                              footprint_conflicts * 80 - endpoint_conflicts * 40 -
                              turn_steps * 3 - wait_steps;
            if (score > summary.best_score)
            {
                summary.best_score = score;
                summary.best_agent = agent_id;
                summary.best_depth = operation.depth;
                summary.best_forward_steps = forward_steps;
            }
        }

        if (agent_has_valid_op)
            summary.agents_with_valid_ops += 1;
    }

    if (summary.best_score == INT_MIN)
        summary.best_score = 0;

    external_planner_diagnostics_accumulator.epibt_macro_diagnostic_invocations += 1;
    external_planner_diagnostics_accumulator.epibt_macro_diagnostic_candidate_agents +=
        summary.candidate_agents;
    external_planner_diagnostics_accumulator.epibt_macro_diagnostic_agents_with_valid_ops +=
        summary.agents_with_valid_ops;
    external_planner_diagnostics_accumulator.epibt_macro_diagnostic_valid_ops +=
        summary.valid_ops;
    external_planner_diagnostics_accumulator.epibt_macro_diagnostic_footprint_conflicts +=
        summary.footprint_conflicts;
    external_planner_diagnostics_accumulator.epibt_macro_diagnostic_endpoint_conflicts +=
        summary.endpoint_conflicts;

    external_planner_diagnostics_accumulator.last_epibt_macro_diagnostic_invocation = 1;
    external_planner_diagnostics_accumulator.last_epibt_macro_catalog_depth3_ops =
        summary.catalog_depth3_ops;
    external_planner_diagnostics_accumulator.last_epibt_macro_catalog_depth4_ops =
        summary.catalog_depth4_ops;
    external_planner_diagnostics_accumulator.last_epibt_macro_frontier_size =
        summary.frontier_size;
    external_planner_diagnostics_accumulator.last_epibt_macro_candidate_agents =
        summary.candidate_agents;
    external_planner_diagnostics_accumulator.last_epibt_macro_agents_with_valid_ops =
        summary.agents_with_valid_ops;
    external_planner_diagnostics_accumulator.last_epibt_macro_valid_ops =
        summary.valid_ops;
    external_planner_diagnostics_accumulator.last_epibt_macro_footprint_conflicts =
        summary.footprint_conflicts;
    external_planner_diagnostics_accumulator.last_epibt_macro_endpoint_conflicts =
        summary.endpoint_conflicts;
    external_planner_diagnostics_accumulator.last_epibt_macro_best_score =
        summary.best_score;
    external_planner_diagnostics_accumulator.last_epibt_macro_best_agent =
        summary.best_agent;
    external_planner_diagnostics_accumulator.last_epibt_macro_best_depth =
        summary.best_depth;
    external_planner_diagnostics_accumulator.last_epibt_macro_best_forward_steps =
        summary.best_forward_steps;
}

bool is_epibt_macro_open_map_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env)
{
    if (!is_openish_policy(policy))
        return false;

    return CombinedTrackProfile::scene_matches_profile(
               env,
               CombinedTrackProfile::SceneProfile::Random) ||
           CombinedTrackProfile::scene_matches_generic_open_family(env);
}

bool is_epibt_macro_diagnostic_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env)
{
    if (is_epibt_macro_open_map_policy(policy, env))
        return true;

    return CombinedTrackProfile::scene_matches_profile(
               env,
               CombinedTrackProfile::SceneProfile::Random) ||
           CombinedTrackProfile::scene_matches_profile(
               env,
               CombinedTrackProfile::SceneProfile::Maze) ||
           CombinedTrackProfile::scene_matches_profile(
               env,
               CombinedTrackProfile::SceneProfile::IronHarvest) ||
           CombinedTrackProfile::scene_matches_profile(
               env,
               CombinedTrackProfile::SceneProfile::City) ||
           CombinedTrackProfile::scene_matches_topology_like_family(env) ||
           CombinedTrackProfile::scene_matches_city_like_family(env);
}

bool is_epibt_macro_primary_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env)
{
    return epibt_macro_primary_enabled() &&
           is_epibt_macro_open_map_policy(policy, env);
}

struct EpibtMacroAgentOperation
{
    int agent_id = -1;
    int score = INT_MIN;
    int forward_steps = 0;
    const EpibtMacroOperation* operation = nullptr;
};

struct EpibtMacroPlanWorkspace
{
    int horizon = 0;
    std::vector<std::vector<Action>> actions;
    std::vector<EpibtBaseReservationLayer> reservations;
};

int score_epibt_macro_operation(
    const SharedEnvironment& env,
    const PlannerFrontierCandidate& candidate,
    const State& start_state,
    const EpibtMacroOperation& operation,
    int current_cost,
    int& forward_steps)
{
    State state = start_state;
    forward_steps = 0;
    int turn_steps = 0;
    int wait_steps = 0;
    if (current_cost >= INT_MAX / 8)
        return INT_MIN;

    for (Action action : operation.actions)
    {
        const State prev_state = state;
        state = rollout_next_state_simple(prev_state, action, env);
        if (action == Action::FW)
        {
            if (state.location == prev_state.location)
                return INT_MIN;
            forward_steps += 1;
        }
        else if (action == Action::CR || action == Action::CCR)
        {
            turn_steps += 1;
        }
        else
        {
            wait_steps += 1;
        }
    }

    const int final_cost =
        CombinedTrackGuidance::shortest_path_cost(env, state.location, candidate.goal_location);
    if (final_cost >= INT_MAX / 8)
        return INT_MIN;

    const int distance_gain = current_cost - final_cost;
    const int transition_penalty =
        state.location == start_state.location
            ? 0
            : CombinedTrackGuidance::transition_penalty(start_state.location, state.location);
    return distance_gain * 120 + forward_steps * 20 - turn_steps * 4 -
           wait_steps * 2 - transition_penalty;
}

int score_conflict_free_epibt_macro_operation(
    int agent_id,
    const SharedEnvironment& env,
    const PlannerFrontierCandidate& candidate,
    const State& start_state,
    const EpibtMacroOperation& operation,
    const std::vector<EpibtBaseReservationLayer>& reservations,
    int current_cost,
    int& forward_steps)
{
    if (operation.depth > static_cast<int>(reservations.size()))
        return INT_MIN;
    if (current_cost >= INT_MAX / 8)
        return INT_MIN;

    State state = start_state;
    forward_steps = 0;
    int turn_steps = 0;
    int wait_steps = 0;
    for (int step = 0; step < operation.depth; ++step)
    {
        const Action action = operation.actions[step];
        const State prev_state = state;
        state = rollout_next_state_simple(prev_state, action, env);
        if (action == Action::FW)
        {
            if (state.location == prev_state.location)
                return INT_MIN;
            forward_steps += 1;
        }
        else if (action == Action::CR || action == Action::CCR)
        {
            turn_steps += 1;
        }
        else
        {
            wait_steps += 1;
        }

        const EpibtBaseReservationLayer& layer = reservations[step];
        int location_count = 0;
        auto location_it = layer.location_counts.find(state.location);
        if (location_it != layer.location_counts.end())
            location_count = location_it->second;
        if (agent_id < static_cast<int>(layer.agent_locations.size()) &&
            layer.agent_locations[agent_id] == state.location)
        {
            location_count -= 1;
        }
        if (location_count > 0)
            return INT_MIN;

        if (state.location != prev_state.location)
        {
            const std::uint64_t reverse_edge =
                epibt_macro_edge_key(state.location, prev_state.location);
            int edge_count = 0;
            auto edge_it = layer.edge_counts.find(reverse_edge);
            if (edge_it != layer.edge_counts.end())
                edge_count = edge_it->second;
            if (agent_id < static_cast<int>(layer.agent_edges.size()) &&
                layer.agent_edges[agent_id] == reverse_edge)
            {
                edge_count -= 1;
            }
            if (edge_count > 0)
                return INT_MIN;
        }
    }

    const int final_cost =
        CombinedTrackGuidance::shortest_path_cost(env, state.location, candidate.goal_location);
    if (final_cost >= INT_MAX / 8)
        return INT_MIN;

    const int distance_gain = current_cost - final_cost;
    const int transition_penalty =
        state.location == start_state.location
            ? 0
            : CombinedTrackGuidance::transition_penalty(start_state.location, state.location);
    return distance_gain * 120 + forward_steps * 20 - turn_steps * 4 -
           wait_steps * 2 - transition_penalty;
}

bool epibt_macro_operation_conflict_free_for_agent(
    int agent_id,
    const State& start_state,
    const EpibtMacroOperation& operation,
    const SharedEnvironment& env,
    const std::vector<EpibtBaseReservationLayer>& reservations)
{
    if (operation.depth > static_cast<int>(reservations.size()))
        return false;

    State state = start_state;
    for (int step = 0; step < operation.depth; ++step)
    {
        const Action action = operation.actions[step];
        const State prev_state = state;
        state = rollout_next_state_simple(prev_state, action, env);
        if (action == Action::FW && state.location == prev_state.location)
            return false;

        const EpibtBaseReservationLayer& layer = reservations[step];
        int location_count = 0;
        auto location_it = layer.location_counts.find(state.location);
        if (location_it != layer.location_counts.end())
            location_count = location_it->second;
        if (agent_id < static_cast<int>(layer.agent_locations.size()) &&
            layer.agent_locations[agent_id] == state.location)
        {
            location_count -= 1;
        }
        if (location_count > 0)
            return false;

        if (state.location != prev_state.location)
        {
            const std::uint64_t reverse_edge =
                epibt_macro_edge_key(state.location, prev_state.location);
            int edge_count = 0;
            auto edge_it = layer.edge_counts.find(reverse_edge);
            if (edge_it != layer.edge_counts.end())
                edge_count = edge_it->second;
            if (agent_id < static_cast<int>(layer.agent_edges.size()) &&
                layer.agent_edges[agent_id] == reverse_edge)
            {
                edge_count -= 1;
            }
            if (edge_count > 0)
                return false;
        }
    }

    return true;
}

void decrement_count(std::unordered_map<int, int>& counts, int key)
{
    auto it = counts.find(key);
    if (it == counts.end())
        return;
    it->second -= 1;
    if (it->second <= 0)
        counts.erase(it);
}

void decrement_count(std::unordered_map<std::uint64_t, int>& counts, std::uint64_t key)
{
    auto it = counts.find(key);
    if (it == counts.end())
        return;
    it->second -= 1;
    if (it->second <= 0)
        counts.erase(it);
}

void apply_epibt_macro_operation(
    int agent_id,
    const State& start_state,
    const EpibtMacroOperation& operation,
    const SharedEnvironment& env,
    EpibtMacroPlanWorkspace& workspace)
{
    constexpr std::uint64_t kNoEdge = std::numeric_limits<std::uint64_t>::max();
    State state = start_state;
    for (int step = 0; step < workspace.horizon; ++step)
    {
        EpibtBaseReservationLayer& layer = workspace.reservations[step];
        if (agent_id < static_cast<int>(layer.agent_locations.size()))
        {
            const int old_location = layer.agent_locations[agent_id];
            if (old_location >= 0)
                decrement_count(layer.location_counts, old_location);
        }
        if (agent_id < static_cast<int>(layer.agent_edges.size()))
        {
            const std::uint64_t old_edge = layer.agent_edges[agent_id];
            if (old_edge != kNoEdge)
                decrement_count(layer.edge_counts, old_edge);
        }

        const Action action =
            step < operation.depth ? operation.actions[step] : Action::W;
        const State prev_state = state;
        state = rollout_next_state_simple(prev_state, action, env);
        workspace.actions[agent_id][step] = action;

        if (agent_id < static_cast<int>(layer.agent_locations.size()))
            layer.agent_locations[agent_id] = state.location;
        layer.location_counts[state.location] += 1;

        std::uint64_t new_edge = kNoEdge;
        if (state.location != prev_state.location)
        {
            new_edge = epibt_macro_edge_key(prev_state.location, state.location);
            layer.edge_counts[new_edge] += 1;
        }
        if (agent_id < static_cast<int>(layer.agent_edges.size()))
            layer.agent_edges[agent_id] = new_edge;
    }
}

ExternalPlannerProposal evaluate_epibt_macro_plan_actions(
    const SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const std::vector<std::vector<Action>>& actions,
    int horizon)
{
    ExternalPlannerProposal proposal;
    proposal.success = false;
    proposal.policy_name = policy.name + "_epibt_macro_primary";
    proposal.horizon = horizon;
    proposal.actions = actions;
    proposal.shadow_diagnostic_reason = "n/a";
    proposal.rejection_reason = "epibt_macro_unavailable";
    set_primary_planner_lane(proposal, PrimaryPlannerLane::epibt_macro_primary);

    std::vector<State> simulated_states = env.curr_states;
    for (int step = 0; step < horizon; ++step)
    {
        std::vector<PlannerFrontierCandidate> frontier =
            collect_active_frontier(env, simulated_states);
        if (frontier.empty())
            break;

        proposal.active_slots += static_cast<int>(frontier.size());

        std::vector<int> unique_goals;
        std::vector<int> agent_locations;
        std::vector<int> agent_goal_indices;
        std::unordered_map<int, int> goal_to_index;
        unique_goals.reserve(frontier.size());
        agent_locations.reserve(frontier.size());
        agent_goal_indices.reserve(frontier.size());
        for (PlannerFrontierCandidate& candidate : frontier)
        {
            auto [it, inserted] =
                goal_to_index.emplace(candidate.goal_location, static_cast<int>(unique_goals.size()));
            if (inserted)
                unique_goals.push_back(candidate.goal_location);
            candidate.goal_index = it->second;
            agent_locations.push_back(candidate.agent_location);
            agent_goal_indices.push_back(candidate.goal_index);
        }

        const CombinedTrackCuda::PlannerPathBatch batched_paths =
            CombinedTrackCuda::batch_plan_guided_paths(
                env, agent_locations, unique_goals, agent_goal_indices);
        for (std::size_t i = 0; i < frontier.size(); ++i)
        {
            frontier[i].lower_bound = batched_paths.exact_distances[i];
            frontier[i].next_location = batched_paths.next_locations[i];
        }

        std::vector<State> next_states = simulated_states;
        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            const int agent_id = candidate.agent_id;
            if (agent_id < 0 || agent_id >= static_cast<int>(actions.size()) ||
                step >= static_cast<int>(actions[agent_id].size()))
            {
                continue;
            }

            const State& prev_state = simulated_states[agent_id];
            const Action chosen_action = actions[agent_id][step];
            const State chosen_next_state =
                rollout_next_state_simple(prev_state, chosen_action, env);
            next_states[agent_id] = chosen_next_state;

            Action guided_action = Action::W;
            const bool valid_guided = try_resolve_action_for_next_location(
                prev_state, candidate.next_location, env, guided_action);
            const bool requested_forward = valid_guided && guided_action == Action::FW;
            if (requested_forward)
                proposal.requested_forward += 1;
            if (requested_forward && chosen_action == Action::FW &&
                chosen_next_state.location == candidate.next_location)
            {
                proposal.accepted_forward += 1;
            }
            else if (requested_forward)
            {
                proposal.blocked_forward += 1;
                proposal.blocked_forward_penalty += 0.3;
                proposal.raw_blocked_forward_penalty += 0.3;
            }
            if (chosen_action != Action::W)
                proposal.actionful_slots += 1;
        }

        simulated_states.swap(next_states);
    }

    return proposal;
}

bool try_plan_epibt_macro_primary(
    SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result,
    const ExternalPlannerProposal& evaluated_base_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal)
{
    const ExternalPlannerPolicy& policy = build_result.policy;
    if (!is_epibt_macro_primary_policy(policy, env))
        return false;

    const EpibtMacroBaseAdmissionSummary base_gate_summary =
        evaluate_epibt_macro_base_admission(evaluated_base_proposal);
    if (base_gate_summary.checked && !base_gate_summary.admitted)
    {
        if (planner_benchmark_diag_enabled())
        {
            std::cout << "[LORR_EPIBT_MACRO_PROPOSAL]"
                      << " timestep=" << env.curr_timestep
                      << " planner_cycle=" << current_planner_cycle()
                      << " committed=0"
                      << " reason=" << base_gate_summary.reason
                      << " changed_agents=0"
                      << " changed_slots=0"
                      << " base_accepted_fw=" << build_result.proposal.accepted_forward
                      << " macro_accepted_fw=" << build_result.proposal.accepted_forward
                      << " base_blocked_fw=" << build_result.proposal.blocked_forward
                      << " macro_blocked_fw=" << build_result.proposal.blocked_forward
                      << " base_actionful_slots=" << build_result.proposal.actionful_slots
                      << " macro_actionful_slots=" << build_result.proposal.actionful_slots
                      << " rollout_checked=0"
                      << " rollout_gate_reason=base_gate_skipped"
                      << " pre_rollout_checked=0"
                      << " pre_rollout_admitted=0"
                      << " pre_rollout_gate_reason=base_gate_skipped"
                      << " secondary_checked=0"
                      << " secondary_admitted=0"
                      << " secondary_gate_reason=base_gate_skipped";
            append_epibt_macro_base_gate_trace_fields(
                std::cout, base_gate_summary);
            std::cout << std::endl;
        }
        return false;
    }

    const int horizon = std::min({
        build_result.proposal.horizon,
        min_plan_steps,
        epibt_macro_primary_max_depth(),
    });
    if (horizon < 3 || horizon > 4)
        return false;

    const std::vector<EpibtMacroOperation>& catalog = epibt_macro_operation_catalog();
    std::vector<const EpibtMacroOperation*> operations;
    operations.reserve(catalog.size());
    for (const EpibtMacroOperation& operation : catalog)
    {
        if (operation.depth == horizon)
            operations.push_back(&operation);
    }
    if (operations.empty())
        return false;

    const std::vector<PlannerFrontierCandidate> frontier = collect_active_frontier(env);
    const std::vector<int> selected_agents =
        select_epibt_macro_diagnostic_agents(
            build_result.subset_context,
            frontier,
            epibt_macro_primary_max_agents());
    if (selected_agents.empty())
        return false;

    std::unordered_map<int, PlannerFrontierCandidate> frontier_by_agent;
    frontier_by_agent.reserve(frontier.size());
    for (const PlannerFrontierCandidate& candidate : frontier)
        frontier_by_agent.emplace(candidate.agent_id, candidate);

    EpibtMacroPlanWorkspace workspace;
    workspace.horizon = horizon;
    workspace.actions = build_result.proposal.actions;
    for (std::vector<Action>& agent_actions : workspace.actions)
    {
        if (static_cast<int>(agent_actions.size()) > horizon)
            agent_actions.resize(horizon);
        else if (static_cast<int>(agent_actions.size()) < horizon)
            agent_actions.resize(horizon, Action::W);
    }
    workspace.reservations =
        build_epibt_base_reservation_layers(env, build_result.proposal, horizon);

    int changed_agents = 0;
    int changed_slots = 0;
    for (int agent_id : selected_agents)
    {
        if (agent_id < 0 || agent_id >= static_cast<int>(env.curr_states.size()))
            continue;
        auto frontier_it = frontier_by_agent.find(agent_id);
        if (frontier_it == frontier_by_agent.end())
            continue;

        const PlannerFrontierCandidate& candidate = frontier_it->second;
        const int current_cost = CombinedTrackGuidance::shortest_path_cost(
            env, env.curr_states[agent_id].location, candidate.goal_location);
        int base_forward_steps = 0;
        EpibtMacroOperation base_operation;
        base_operation.depth = horizon;
        base_operation.actions.reserve(horizon);
        for (int step = 0; step < horizon; ++step)
            base_operation.actions.push_back(
                base_window_action_for_step(build_result.proposal, agent_id, step));
        const int base_score = score_epibt_macro_operation(
            env,
            candidate,
            env.curr_states[agent_id],
            base_operation,
            current_cost,
            base_forward_steps);

        EpibtMacroAgentOperation best;
        best.agent_id = agent_id;
        for (const EpibtMacroOperation* operation : operations)
        {
            int forward_steps = 0;
            const int score = score_conflict_free_epibt_macro_operation(
                agent_id,
                env,
                candidate,
                env.curr_states[agent_id],
                *operation,
                workspace.reservations,
                current_cost,
                forward_steps);
            if (score == INT_MIN)
                continue;
            if (score <= base_score + 8)
                continue;
            if (score > best.score)
            {
                best.score = score;
                best.forward_steps = forward_steps;
                best.operation = operation;
            }
        }

        if (best.operation == nullptr)
            continue;

        int local_changed_slots = 0;
        for (int step = 0; step < horizon; ++step)
        {
            const Action old_action =
                base_window_action_for_step(build_result.proposal, agent_id, step);
            const Action new_action = best.operation->actions[step];
            if (old_action != new_action)
                local_changed_slots += 1;
        }
        if (local_changed_slots <= 0)
            continue;

        apply_epibt_macro_operation(
            agent_id,
            env.curr_states[agent_id],
            *best.operation,
            env,
            workspace);
        changed_agents += 1;
        changed_slots += local_changed_slots;
    }

    if (changed_agents <= 0 || changed_slots <= 0)
        return false;

    proposal = evaluate_epibt_macro_plan_actions(env, policy, workspace.actions, horizon);
    const bool candidate_improves_base =
        proposal_metrics_no_regression_with_gain(proposal, build_result.proposal);
    const int immediate_accepted_regression =
        build_result.proposal.accepted_forward - proposal.accepted_forward;
    const int immediate_actionful_regression =
        build_result.proposal.actionful_slots - proposal.actionful_slots;
    const int immediate_blocked_reduction =
        build_result.proposal.blocked_forward - proposal.blocked_forward;
    const bool base_fallback_imminent =
        !evaluated_base_proposal.success ||
        !evaluated_base_proposal.rejection_reason.empty();
    const int immediate_accepted_loss = std::max(0, immediate_accepted_regression);
    const int immediate_actionful_loss = std::max(0, immediate_actionful_regression);
    const bool candidate_has_bounded_regression =
        epibt_macro_rollout_candidate_regression_enabled() &&
        base_fallback_imminent &&
        immediate_accepted_loss <=
            epibt_macro_rollout_candidate_max_accepted_regression() &&
        immediate_actionful_loss <=
            epibt_macro_rollout_candidate_max_actionful_regression() &&
        immediate_blocked_reduction >=
            epibt_macro_rollout_candidate_min_blocked_reduction();
    const bool candidate_can_enter_rollout =
        candidate_improves_base || candidate_has_bounded_regression;
    EpibtMacroPreRolloutAdmissionSummary pre_rollout_summary;
    OpenStructuredRolloutShadowSummary rollout_summary;
    if (!candidate_can_enter_rollout)
    {
        proposal.rejection_reason = "epibt_macro_no_gain";
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        if (planner_benchmark_diag_enabled())
        {
            std::cout << "[LORR_EPIBT_MACRO_PROPOSAL]"
                      << " timestep=" << env.curr_timestep
                      << " planner_cycle=" << current_planner_cycle()
                      << " committed=0"
                      << " reason=" << proposal.rejection_reason
                      << " changed_agents=" << changed_agents
                      << " changed_slots=" << changed_slots
                      << " base_accepted_fw=" << build_result.proposal.accepted_forward
                      << " macro_accepted_fw=" << proposal.accepted_forward
                      << " base_blocked_fw=" << build_result.proposal.blocked_forward
                      << " macro_blocked_fw=" << proposal.blocked_forward
                      << " base_actionful_slots=" << build_result.proposal.actionful_slots
                      << " macro_actionful_slots=" << proposal.actionful_slots;
            append_epibt_macro_base_gate_trace_fields(
                std::cout, base_gate_summary);
            std::cout << std::endl;
        }
        return false;
    }

    pre_rollout_summary =
        evaluate_epibt_macro_pre_rollout_admission(
            policy, evaluated_base_proposal, build_result.proposal, proposal);
    if (pre_rollout_summary.checked && !pre_rollout_summary.admitted)
    {
        proposal.rejection_reason = pre_rollout_summary.reason;
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        if (planner_benchmark_diag_enabled())
        {
            std::cout << "[LORR_EPIBT_MACRO_PROPOSAL]"
                      << " timestep=" << env.curr_timestep
                      << " planner_cycle=" << current_planner_cycle()
                      << " committed=0"
                      << " reason=" << proposal.rejection_reason
                      << " changed_agents=" << changed_agents
                      << " changed_slots=" << changed_slots
                      << " base_accepted_fw=" << build_result.proposal.accepted_forward
                      << " macro_accepted_fw=" << proposal.accepted_forward
                      << " base_blocked_fw=" << build_result.proposal.blocked_forward
                      << " macro_blocked_fw=" << proposal.blocked_forward
                      << " base_actionful_slots=" << build_result.proposal.actionful_slots
                      << " macro_actionful_slots=" << proposal.actionful_slots
                      << " rollout_checked=0"
                      << " rollout_gate_reason=pre_rollout_skipped"
                      << " secondary_checked=0"
                      << " secondary_admitted=0"
                      << " secondary_gate_reason=pre_rollout_skipped";
            append_epibt_macro_pre_rollout_trace_fields(
                std::cout, pre_rollout_summary);
            append_epibt_macro_base_gate_trace_fields(
                std::cout, base_gate_summary);
            std::cout << std::endl;
        }
        return false;
    }

    rollout_summary = CombinedTrackPlanner::FacadeSupport::evaluate_epibt_macro_rollout_admission(
        env,
        build_result.proposal,
        proposal);
    if (rollout_summary.checked && rollout_summary.gate_reason != "accepted")
    {
        proposal.rejection_reason = rollout_summary.gate_reason;
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        if (planner_benchmark_diag_enabled())
        {
            std::cout << "[LORR_EPIBT_MACRO_PROPOSAL]"
                      << " timestep=" << env.curr_timestep
                      << " planner_cycle=" << current_planner_cycle()
                      << " committed=0"
                      << " reason=" << proposal.rejection_reason
                      << " changed_agents=" << changed_agents
                      << " changed_slots=" << changed_slots
                      << " base_accepted_fw=" << build_result.proposal.accepted_forward
                      << " macro_accepted_fw=" << proposal.accepted_forward
                      << " base_blocked_fw=" << build_result.proposal.blocked_forward
                      << " macro_blocked_fw=" << proposal.blocked_forward
                      << " base_actionful_slots=" << build_result.proposal.actionful_slots
                      << " macro_actionful_slots=" << proposal.actionful_slots
                      << " rollout_checked=" << (rollout_summary.checked ? 1 : 0)
                      << " rollout_apply_steps=" << rollout_summary.apply_steps
                      << " rollout_steps=" << rollout_summary.rollout_steps
                      << " rollout_gate_reason=" << rollout_summary.gate_reason
                      << " base_rollout_actionful_slots="
                      << rollout_summary.base.actionful_slots
                      << " macro_rollout_actionful_slots="
                      << rollout_summary.repair.actionful_slots
                      << " base_rollout_accepted_fw="
                      << rollout_summary.base.accepted_forward
                      << " macro_rollout_accepted_fw="
                      << rollout_summary.repair.accepted_forward
                      << " base_rollout_blocked_fw="
                      << rollout_summary.base.blocked_forward
                      << " macro_rollout_blocked_fw="
                      << rollout_summary.repair.blocked_forward
                      << " immediate_accepted_gain="
                      << rollout_summary.immediate_accepted_gain
                      << " immediate_actionful_gain="
                      << rollout_summary.immediate_actionful_gain
                      << " immediate_blocked_reduction="
                      << rollout_summary.immediate_blocked_reduction
                      << " rollout_accepted_gain="
                      << rollout_summary.rollout_accepted_gain
                      << " rollout_actionful_gain="
                      << rollout_summary.rollout_actionful_gain
                      << " rollout_blocked_reduction="
                      << rollout_summary.rollout_blocked_reduction
                      << " combined_accepted_gain="
                      << rollout_summary.combined_accepted_gain
                      << " combined_actionful_gain="
                      << rollout_summary.combined_actionful_gain
                      << " combined_blocked_reduction="
                      << rollout_summary.combined_blocked_reduction;
            append_epibt_macro_pre_rollout_trace_fields(
                std::cout, pre_rollout_summary);
            append_epibt_macro_base_gate_trace_fields(
                std::cout, base_gate_summary);
            std::cout << std::endl;
        }
        return false;
    }

    const EpibtMacroSecondaryAdmissionSummary secondary_summary =
        evaluate_epibt_macro_secondary_admission(
            policy, evaluated_base_proposal, rollout_summary);
    if (secondary_summary.checked && !secondary_summary.admitted)
    {
        proposal.rejection_reason = secondary_summary.reason;
        proposal.shadow_diagnostic_reason = proposal.rejection_reason;
        if (planner_benchmark_diag_enabled())
        {
            std::cout << "[LORR_EPIBT_MACRO_PROPOSAL]"
                      << " timestep=" << env.curr_timestep
                      << " planner_cycle=" << current_planner_cycle()
                      << " committed=0"
                      << " reason=" << proposal.rejection_reason
                      << " changed_agents=" << changed_agents
                      << " changed_slots=" << changed_slots
                      << " base_accepted_fw=" << build_result.proposal.accepted_forward
                      << " macro_accepted_fw=" << proposal.accepted_forward
                      << " base_blocked_fw=" << build_result.proposal.blocked_forward
                      << " macro_blocked_fw=" << proposal.blocked_forward
                      << " base_actionful_slots=" << build_result.proposal.actionful_slots
                      << " macro_actionful_slots=" << proposal.actionful_slots
                      << " rollout_checked=" << (rollout_summary.checked ? 1 : 0)
                      << " rollout_apply_steps=" << rollout_summary.apply_steps
                      << " rollout_steps=" << rollout_summary.rollout_steps
                      << " rollout_gate_reason=" << rollout_summary.gate_reason
                      << " base_rollout_actionful_slots="
                      << rollout_summary.base.actionful_slots
                      << " macro_rollout_actionful_slots="
                      << rollout_summary.repair.actionful_slots
                      << " base_rollout_accepted_fw="
                      << rollout_summary.base.accepted_forward
                      << " macro_rollout_accepted_fw="
                      << rollout_summary.repair.accepted_forward
                      << " base_rollout_blocked_fw="
                      << rollout_summary.base.blocked_forward
                      << " macro_rollout_blocked_fw="
                      << rollout_summary.repair.blocked_forward
                      << " immediate_accepted_gain="
                      << rollout_summary.immediate_accepted_gain
                      << " immediate_actionful_gain="
                      << rollout_summary.immediate_actionful_gain
                      << " immediate_blocked_reduction="
                      << rollout_summary.immediate_blocked_reduction
                      << " rollout_accepted_gain="
                      << rollout_summary.rollout_accepted_gain
                      << " rollout_actionful_gain="
                      << rollout_summary.rollout_actionful_gain
                      << " rollout_blocked_reduction="
                      << rollout_summary.rollout_blocked_reduction
                      << " combined_accepted_gain="
                      << rollout_summary.combined_accepted_gain
                      << " combined_actionful_gain="
                      << rollout_summary.combined_actionful_gain
                      << " combined_blocked_reduction="
                      << rollout_summary.combined_blocked_reduction
                      << " secondary_checked=" << (secondary_summary.checked ? 1 : 0)
                      << " secondary_admitted=" << (secondary_summary.admitted ? 1 : 0)
                      << " secondary_gate_reason=" << secondary_summary.reason
                      << " secondary_fallback_imminent="
                      << (secondary_summary.fallback_imminent ? 1 : 0)
                      << " secondary_low_actionful_high_blocked="
                      << (secondary_summary.low_actionful_high_blocked ? 1 : 0)
                      << " secondary_severe_blocked="
                      << (secondary_summary.severe_blocked ? 1 : 0)
                      << " secondary_high_rollout_gain="
                      << (secondary_summary.high_rollout_gain ? 1 : 0)
                      << " secondary_low_quality_combined_supported="
                      << (secondary_summary.low_quality_combined_supported ? 1 : 0)
                      << " secondary_base_actionful_ratio_milli="
                      << secondary_summary.base_actionful_ratio_milli
                      << " secondary_base_blocked_ratio_milli="
                      << secondary_summary.base_blocked_ratio_milli;
            append_epibt_macro_pre_rollout_trace_fields(
                std::cout, pre_rollout_summary);
            append_epibt_macro_base_gate_trace_fields(
                std::cout, base_gate_summary);
            std::cout << std::endl;
        }
        return false;
    }

    proposal.success = true;
    proposal.rejection_reason.clear();
    proposal.shadow_diagnostic_reason = "accepted";
    set_primary_planner_lane(proposal, PrimaryPlannerLane::epibt_macro_primary);
    if (planner_benchmark_diag_enabled())
    {
        std::cout << "[LORR_EPIBT_MACRO_PROPOSAL]"
                  << " timestep=" << env.curr_timestep
                  << " planner_cycle=" << current_planner_cycle()
                  << " committed=1"
                  << " reason=accepted"
                  << " changed_agents=" << changed_agents
                  << " changed_slots=" << changed_slots
                  << " base_accepted_fw=" << build_result.proposal.accepted_forward
                  << " macro_accepted_fw=" << proposal.accepted_forward
                  << " base_blocked_fw=" << build_result.proposal.blocked_forward
                  << " macro_blocked_fw=" << proposal.blocked_forward
                  << " base_actionful_slots=" << build_result.proposal.actionful_slots
                  << " macro_actionful_slots=" << proposal.actionful_slots
                  << " rollout_checked=" << (rollout_summary.checked ? 1 : 0)
                  << " rollout_apply_steps=" << rollout_summary.apply_steps
                  << " rollout_steps=" << rollout_summary.rollout_steps
                  << " rollout_gate_reason=" << rollout_summary.gate_reason
                  << " base_rollout_actionful_slots="
                  << rollout_summary.base.actionful_slots
                  << " macro_rollout_actionful_slots="
                  << rollout_summary.repair.actionful_slots
                  << " base_rollout_accepted_fw="
                  << rollout_summary.base.accepted_forward
                  << " macro_rollout_accepted_fw="
                  << rollout_summary.repair.accepted_forward
                  << " base_rollout_blocked_fw="
                  << rollout_summary.base.blocked_forward
                  << " macro_rollout_blocked_fw="
                  << rollout_summary.repair.blocked_forward
                  << " immediate_accepted_gain="
                  << rollout_summary.immediate_accepted_gain
                  << " immediate_actionful_gain="
                  << rollout_summary.immediate_actionful_gain
                  << " immediate_blocked_reduction="
                  << rollout_summary.immediate_blocked_reduction
                  << " rollout_accepted_gain="
                  << rollout_summary.rollout_accepted_gain
                  << " rollout_actionful_gain="
                  << rollout_summary.rollout_actionful_gain
                  << " rollout_blocked_reduction="
                  << rollout_summary.rollout_blocked_reduction
                  << " combined_accepted_gain="
                  << rollout_summary.combined_accepted_gain
                  << " combined_actionful_gain="
                  << rollout_summary.combined_actionful_gain
                  << " combined_blocked_reduction="
                  << rollout_summary.combined_blocked_reduction
                  << " secondary_checked=" << (secondary_summary.checked ? 1 : 0)
                  << " secondary_admitted=" << (secondary_summary.admitted ? 1 : 0)
                  << " secondary_gate_reason=" << secondary_summary.reason
                  << " secondary_fallback_imminent="
                  << (secondary_summary.fallback_imminent ? 1 : 0)
                  << " secondary_low_actionful_high_blocked="
                  << (secondary_summary.low_actionful_high_blocked ? 1 : 0)
                  << " secondary_severe_blocked="
                  << (secondary_summary.severe_blocked ? 1 : 0)
                  << " secondary_high_rollout_gain="
                  << (secondary_summary.high_rollout_gain ? 1 : 0)
                  << " secondary_low_quality_combined_supported="
                  << (secondary_summary.low_quality_combined_supported ? 1 : 0)
                  << " secondary_base_actionful_ratio_milli="
                  << secondary_summary.base_actionful_ratio_milli
                  << " secondary_base_blocked_ratio_milli="
                  << secondary_summary.base_blocked_ratio_milli;
        append_epibt_macro_pre_rollout_trace_fields(
            std::cout, pre_rollout_summary);
        append_epibt_macro_base_gate_trace_fields(
            std::cout, base_gate_summary);
        std::cout << std::endl;
    }
    return true;
}

std::vector<int> collect_unresolved_forward_agent_ids(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const ExternalPlannerProposal& base_proposal,
    int step)
{
    std::vector<int> agent_ids;
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        const Action base_action =
            base_window_action_for_step(base_proposal, candidate.agent_id, step);
        const bool unresolved_forward =
            base_action == Action::W &&
            candidate.next_location != simulated_states[candidate.agent_id].location;
        if (unresolved_forward)
            agent_ids.push_back(candidate.agent_id);
    }
    return agent_ids;
}

std::vector<int> collect_contested_next_hop_agent_ids(
    const std::vector<PlannerFrontierCandidate>& frontier)
{
    std::vector<int> agent_ids;
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        if (candidate.next_conflict >= 2)
            agent_ids.push_back(candidate.agent_id);
    }
    return agent_ids;
}

std::vector<int> collect_near_goal_agent_ids(const std::vector<PlannerFrontierCandidate>& frontier)
{
    std::vector<int> agent_ids;
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        if (candidate.lower_bound <= 2)
            agent_ids.push_back(candidate.agent_id);
    }
    return agent_ids;
}

std::vector<std::vector<int>> collect_local_cluster_agent_ids(
    const std::vector<std::vector<LocalClusterAgent>>& clusters)
{
    std::vector<std::vector<int>> cluster_agent_ids;
    cluster_agent_ids.reserve(clusters.size());
    for (const auto& cluster : clusters)
    {
        std::vector<int> agent_ids;
        agent_ids.reserve(cluster.size());
        for (const LocalClusterAgent& agent : cluster)
            agent_ids.push_back(agent.agent_id);
        cluster_agent_ids.push_back(std::move(agent_ids));
    }
    return cluster_agent_ids;
}

std::string format_int_vector(const std::vector<int>& values)
{
    std::ostringstream oss;
    oss << "[";
    for (std::size_t i = 0; i < values.size(); ++i)
    {
        if (i > 0)
            oss << ",";
        oss << values[i];
    }
    oss << "]";
    return oss.str();
}

std::string format_int_set(const std::unordered_set<int>& values)
{
    std::vector<int> sorted(values.begin(), values.end());
    std::sort(sorted.begin(), sorted.end());
    return format_int_vector(sorted);
}

std::string format_nested_int_vectors(const std::vector<std::vector<int>>& groups)
{
    std::ostringstream oss;
    oss << "[";
    for (std::size_t i = 0; i < groups.size(); ++i)
    {
        if (i > 0)
            oss << ";";
        oss << format_int_vector(groups[i]);
    }
    oss << "]";
    return oss.str();
}

const char* selector_candidate_match_type_name(int match_type)
{
    switch (match_type)
    {
        case 1:
            return "pair";
        case 2:
            return "pair_plus_one";
        case 3:
            return "contested_only";
        default:
            return "none";
    }
}

std::string format_selector_candidate_match_types(const std::vector<int>& match_types)
{
    std::ostringstream oss;
    oss << "[";
    for (std::size_t i = 0; i < match_types.size(); ++i)
    {
        if (i > 0)
            oss << ",";
        oss << selector_candidate_match_type_name(match_types[i]);
    }
    oss << "]";
    return oss.str();
}

bool is_step0_contested_only_selector_candidate(
    const ShortHorizonSubsetContext& context,
    std::size_t candidate_index)
{
    if (candidate_index >= context.step0_selector_candidate_cluster_agent_ids.size() ||
        candidate_index >= context.step0_selector_candidate_near_goal_counts.size() ||
        candidate_index >= context.step0_selector_candidate_contested_counts.size())
    {
        return false;
    }

    const std::vector<int>& cluster_agent_ids =
        context.step0_selector_candidate_cluster_agent_ids[candidate_index];
    if (cluster_agent_ids.size() < 2 || cluster_agent_ids.size() > 3)
        return false;
    return context.step0_selector_candidate_near_goal_counts[candidate_index] == 0 &&
           context.step0_selector_candidate_contested_counts[candidate_index] ==
               static_cast<int>(cluster_agent_ids.size());
}

int count_step0_contested_only_selector_candidates(
    const ShortHorizonSubsetContext& context)
{
    int count = 0;
    const std::size_t candidate_count =
        context.step0_selector_candidate_cluster_agent_ids.size();
    for (std::size_t i = 0; i < candidate_count; ++i)
    {
        if (is_step0_contested_only_selector_candidate(context, i))
            count += 1;
    }
    return count;
}

bool should_admit_city_strict_contested_pair_selector(
    const ShortHorizonSubsetContext& context)
{
    if (!city_strict_contested_pair_selector_enabled())
        return false;
    if (context.base_blocked_forward >= 5)
        return true;
    return context.base_blocked_forward >= 4 &&
           count_step0_contested_only_selector_candidates(context) >= 2;
}

void record_step0_selector_candidate_clusters(
    ShortHorizonSubsetContext& context,
    const std::vector<std::vector<LocalClusterAgent>>& local_clusters)
{
    context.step0_selector_candidate_cluster_agent_ids.clear();
    context.step0_selector_candidate_near_goal_counts.clear();
    context.step0_selector_candidate_contested_counts.clear();
    context.step0_selector_candidate_match_types.clear();

    for (const auto& cluster : local_clusters)
    {
        if (cluster.size() < 2 || cluster.size() > 3)
            continue;

        std::vector<int> agent_ids;
        agent_ids.reserve(cluster.size());
        int near_goal_count = 0;
        int contested_count = 0;
        for (const LocalClusterAgent& agent : cluster)
        {
            agent_ids.push_back(agent.agent_id);
            if (agent.lower_bound <= 2)
                near_goal_count += 1;
            if (agent.next_conflict >= 2)
                contested_count += 1;
        }
        std::sort(agent_ids.begin(), agent_ids.end());

        int match_type = 0;
        if (cluster.size() == 2 && near_goal_count > 0)
            match_type = 1;
        else if (cluster.size() == 3 && near_goal_count == 2)
            match_type = 2;
        else if (contested_count > 0)
            match_type = 3;

        context.step0_selector_candidate_cluster_agent_ids.push_back(std::move(agent_ids));
        context.step0_selector_candidate_near_goal_counts.push_back(near_goal_count);
        context.step0_selector_candidate_contested_counts.push_back(contested_count);
        context.step0_selector_candidate_match_types.push_back(match_type);
    }
}

CityStep0PairCandidateSummary analyze_city_step0_pair_candidates(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<std::vector<LocalClusterAgent>>& local_clusters,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env)
{
    CityStep0PairCandidateSummary summary;
    std::unordered_set<int> frontier_agent_ids;
    frontier_agent_ids.reserve(frontier.size());
    for (const PlannerFrontierCandidate& candidate : frontier)
        frontier_agent_ids.insert(candidate.agent_id);

    for (const auto& cluster : local_clusters)
    {
        if (cluster.size() != 2)
            continue;

        bool near_goal_pair = false;
        std::unordered_set<int> pair_agent_ids;
        for (const LocalClusterAgent& agent : cluster)
        {
            pair_agent_ids.insert(agent.agent_id);
            if (agent.lower_bound <= 2)
                near_goal_pair = true;
        }
        if (!near_goal_pair)
            continue;

        summary.pair_bucket_count += 1;
        std::vector<int> pair_bucket_agent_ids;
        pair_bucket_agent_ids.reserve(cluster.size());
        for (const LocalClusterAgent& agent : cluster)
            pair_bucket_agent_ids.push_back(agent.agent_id);
        std::sort(pair_bucket_agent_ids.begin(), pair_bucket_agent_ids.end());
        summary.pair_bucket_agent_ids.push_back(pair_bucket_agent_ids);

        bool has_dependent_blocker_candidate = false;
        int blocker_candidate_agent_id = -1;
        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            if (pair_agent_ids.find(candidate.agent_id) != pair_agent_ids.end())
                continue;

            LocalClusterAgent blocker;
            blocker.agent_id = candidate.agent_id;
            blocker.goal_location = candidate.goal_location;
            blocker.lower_bound = candidate.lower_bound;
            blocker.next_location = candidate.next_location;
            blocker.next_conflict = candidate.next_conflict;

            for (const LocalClusterAgent& selected_agent : cluster)
            {
                if (city_subset_blocker_neighbor_connected(
                        selected_agent, blocker, simulated_states, env))
                {
                    has_dependent_blocker_candidate = true;
                    blocker_candidate_agent_id = candidate.agent_id;
                    break;
                }
            }
            if (has_dependent_blocker_candidate)
                break;
        }

        if (!has_dependent_blocker_candidate)
        {
            for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
            {
                if (pair_agent_ids.find(agent_id) != pair_agent_ids.end())
                    continue;
                if (frontier_agent_ids.find(agent_id) != frontier_agent_ids.end())
                    continue;

                LocalClusterAgent blocker;
                blocker.agent_id = agent_id;
                blocker.goal_location = simulated_states[agent_id].location;
                blocker.lower_bound = 0;
                blocker.next_location = simulated_states[agent_id].location;
                blocker.next_conflict = 0;

                for (const LocalClusterAgent& selected_agent : cluster)
                {
                    if (city_subset_blocker_neighbor_connected(
                            selected_agent, blocker, simulated_states, env))
                    {
                        has_dependent_blocker_candidate = true;
                        blocker_candidate_agent_id = agent_id;
                        break;
                    }
                }
                if (has_dependent_blocker_candidate)
                    break;
            }
        }

        if (has_dependent_blocker_candidate)
        {
            summary.pair_plus_one_candidate_count += 1;
            std::vector<int> candidate_agent_ids = pair_bucket_agent_ids;
            if (blocker_candidate_agent_id >= 0)
                candidate_agent_ids.push_back(blocker_candidate_agent_id);
            summary.pair_plus_one_candidate_agent_ids.push_back(candidate_agent_ids);
        }
    }

    return summary;
}

void snapshot_short_horizon_subset_context(
    ShortHorizonSubsetContext& context,
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts,
    const ExternalPlannerProposal& base_proposal,
    int step)
{
    if (step < 0 || step > 1)
        return;

    const std::vector<std::vector<LocalClusterAgent>> local_clusters =
        build_local_focus_clusters(frontier, simulated_states, env, next_request_counts);
    const LocalFocusClusterSummary local_summary =
        summarize_local_focus_clusters(local_clusters);
    const WindowedSubsetFocusStats focus_stats = summarize_windowed_subset_focus(
        frontier, simulated_states, base_proposal, step);

    if (step == 0)
    {
        const CityStep0PairCandidateSummary city_pair_summary =
            analyze_city_step0_pair_candidates(frontier, local_clusters, simulated_states, env);
        context.step0_ready = true;
        context.frontier_size = static_cast<int>(frontier.size());
        context.horizon = base_proposal.horizon;
        context.step0_focus_stats = focus_stats;
        context.step0_local_focus_summary = local_summary;
        context.step0_unresolved_forward_agent_ids = collect_unresolved_forward_agent_ids(
            frontier, simulated_states, base_proposal, step);
        context.step0_contested_next_hop_agent_ids =
            collect_contested_next_hop_agent_ids(frontier);
        context.step0_near_goal_agent_ids = collect_near_goal_agent_ids(frontier);
        context.step0_local_cluster_agent_ids =
            collect_local_cluster_agent_ids(local_clusters);
        record_step0_selector_candidate_clusters(context, local_clusters);
        context.step0_city_pair_bucket_agent_ids = city_pair_summary.pair_bucket_agent_ids;
        context.step0_city_pair_plus_one_candidate_agent_ids =
            city_pair_summary.pair_plus_one_candidate_agent_ids;
        context.step0_city_pair_bucket_count = city_pair_summary.pair_bucket_count;
        context.step0_city_pair_plus_one_candidate_count =
            city_pair_summary.pair_plus_one_candidate_count;
        return;
    }

    context.step1_ready = true;
    context.step1_focus_stats = focus_stats;
    context.step1_local_focus_summary = local_summary;
}

void finalize_short_horizon_subset_context(
    ShortHorizonSubsetContext& context,
    const ExternalPlannerProposal& base_proposal)
{
    context.base_actionful_slots = base_proposal.actionful_slots;
    context.base_requested_forward = base_proposal.requested_forward;
    context.base_accepted_forward = base_proposal.accepted_forward;
    context.base_blocked_forward = base_proposal.blocked_forward;
    context.base_rejection_reason = base_proposal.rejection_reason;
}

std::vector<std::vector<LocalClusterAgent>> build_windowed_subset_clusters(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts,
    const ExternalPlannerProposal& base_proposal,
    int step)
{
    std::vector<LocalClusterAgent> focus_agents;
    focus_agents.reserve(frontier.size());
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        const Action base_action =
            base_window_action_for_step(base_proposal, candidate.agent_id, step);
        const bool unresolved_forward =
            base_action == Action::W &&
            candidate.next_location != simulated_states[candidate.agent_id].location;
        const bool contested_forward =
            base_action == Action::FW && candidate.next_conflict >= 2;
        const bool terminal_wait =
            candidate.lower_bound <= 2 && base_action == Action::W;

        if (!unresolved_forward && !contested_forward && !terminal_wait)
            continue;

        LocalClusterAgent agent;
        agent.agent_id = candidate.agent_id;
        agent.goal_location = candidate.goal_location;
        agent.lower_bound = candidate.lower_bound;
        agent.next_location = candidate.next_location;
        agent.next_conflict = candidate.next_conflict;
        agent.base_action = base_action;
        focus_agents.push_back(agent);
    }

    if (focus_agents.empty())
        return {};

    std::vector<std::vector<LocalClusterAgent>> clusters;
    std::vector<char> visited(focus_agents.size(), 0);
    for (std::size_t i = 0; i < focus_agents.size(); ++i)
    {
        if (visited[i])
            continue;
        visited[i] = 1;
        std::vector<LocalClusterAgent> cluster;
        std::queue<std::size_t> queue;
        queue.push(i);
        while (!queue.empty())
        {
            const std::size_t current = queue.front();
            queue.pop();
            cluster.push_back(focus_agents[current]);
            for (std::size_t j = 0; j < focus_agents.size(); ++j)
            {
                if (visited[j])
                    continue;
                if (!cluster_agents_connected(
                        focus_agents[current], focus_agents[j], simulated_states))
                {
                    continue;
                }
                visited[j] = 1;
                queue.push(j);
            }
        }
        clusters.push_back(std::move(cluster));
    }

    std::sort(clusters.begin(), clusters.end(), [](const auto& lhs, const auto& rhs) {
        const int lhs_conflict = std::accumulate(
            lhs.begin(), lhs.end(), 0, [](int sum, const LocalClusterAgent& agent) {
                return sum + agent.next_conflict;
            });
        const int rhs_conflict = std::accumulate(
            rhs.begin(), rhs.end(), 0, [](int sum, const LocalClusterAgent& agent) {
                return sum + agent.next_conflict;
            });
        if (lhs_conflict != rhs_conflict)
            return lhs_conflict > rhs_conflict;
        return lhs.size() > rhs.size();
    });
    return clusters;
}

WindowedSubsetFocusStats summarize_windowed_subset_focus(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const ExternalPlannerProposal& base_proposal,
    int step)
{
    WindowedSubsetFocusStats stats;
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        const Action base_action =
            base_window_action_for_step(base_proposal, candidate.agent_id, step);
        const bool unresolved_forward =
            base_action == Action::W &&
            candidate.next_location != simulated_states[candidate.agent_id].location;
        const bool contested_forward =
            base_action == Action::FW && candidate.next_conflict >= 2;
        const bool terminal_wait =
            candidate.lower_bound <= 2 && base_action == Action::W;
        if (!unresolved_forward && !contested_forward && !terminal_wait)
            continue;

        stats.focus_agents += 1;
        if (unresolved_forward)
            stats.unresolved_forward_agents += 1;
        if (contested_forward)
            stats.contested_forward_agents += 1;
        if (terminal_wait)
            stats.terminal_wait_agents += 1;
    }
    return stats;
}

std::vector<std::vector<LocalClusterAgent>> build_blocked_forward_shadow_clusters(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const ExternalPlannerProposal& base_proposal)
{
    std::vector<LocalClusterAgent> focus_agents;
    focus_agents.reserve(frontier.size());
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        const Action base_action =
            base_window_action_for_step(base_proposal, candidate.agent_id, 0);
        const bool unresolved_forward =
            base_action == Action::W &&
            candidate.next_location != simulated_states[candidate.agent_id].location;
        const bool contested_forward = candidate.next_conflict >= 2;
        if (!unresolved_forward || !contested_forward)
            continue;

        LocalClusterAgent agent;
        agent.agent_id = candidate.agent_id;
        agent.goal_location = candidate.goal_location;
        agent.lower_bound = candidate.lower_bound;
        agent.next_location = candidate.next_location;
        agent.next_conflict = candidate.next_conflict;
        agent.base_action = base_action;
        focus_agents.push_back(agent);
    }

    if (focus_agents.empty())
        return {};

    std::vector<std::vector<LocalClusterAgent>> clusters;
    std::vector<char> visited(focus_agents.size(), 0);
    for (std::size_t i = 0; i < focus_agents.size(); ++i)
    {
        if (visited[i])
            continue;
        visited[i] = 1;
        std::vector<LocalClusterAgent> cluster;
        std::queue<std::size_t> queue;
        queue.push(i);
        while (!queue.empty())
        {
            const std::size_t current = queue.front();
            queue.pop();
            cluster.push_back(focus_agents[current]);
            for (std::size_t j = 0; j < focus_agents.size(); ++j)
            {
                if (visited[j])
                    continue;
                if (!cluster_agents_connected(
                        focus_agents[current], focus_agents[j], simulated_states))
                {
                    continue;
                }
                visited[j] = 1;
                queue.push(j);
            }
        }
        clusters.push_back(std::move(cluster));
    }

    std::sort(clusters.begin(), clusters.end(), [](const auto& lhs, const auto& rhs) {
        const int lhs_conflict = std::accumulate(
            lhs.begin(), lhs.end(), 0, [](int sum, const LocalClusterAgent& agent) {
                return sum + agent.next_conflict;
            });
        const int rhs_conflict = std::accumulate(
            rhs.begin(), rhs.end(), 0, [](int sum, const LocalClusterAgent& agent) {
                return sum + agent.next_conflict;
            });
        if (lhs_conflict != rhs_conflict)
            return lhs_conflict > rhs_conflict;
        return lhs.size() > rhs.size();
    });
    return clusters;
}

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
    int option_limit = 5)
{
    max_cluster_size = std::max(1, std::min(max_cluster_size, 6));
    option_limit = std::max(1, std::min(option_limit, 8));
    if (cluster.empty() || static_cast<int>(cluster.size()) > max_cluster_size)
        return false;

    std::vector<LocalClusterAgent> ordered_cluster = cluster;
    std::sort(
        ordered_cluster.begin(),
        ordered_cluster.end(),
        [](const LocalClusterAgent& lhs, const LocalClusterAgent& rhs) {
            if (lhs.dependency_target != rhs.dependency_target)
                return lhs.dependency_target > rhs.dependency_target;
            if (lhs.yield_priority != rhs.yield_priority)
                return lhs.yield_priority > rhs.yield_priority;
            if (lhs.next_conflict != rhs.next_conflict)
                return lhs.next_conflict > rhs.next_conflict;
            if (lhs.lower_bound != rhs.lower_bound)
                return lhs.lower_bound < rhs.lower_bound;
            return lhs.agent_id < rhs.agent_id;
        });

    std::vector<std::vector<LocalActionOption>> option_lists;
    option_lists.reserve(ordered_cluster.size());
    for (const LocalClusterAgent& agent : ordered_cluster)
    {
        option_lists.push_back(enumerate_local_action_options(
            agent,
            simulated_states[agent.agent_id],
            env,
            sparse_mode,
            next_request_counts,
            option_limit));
        if (option_lists.back().empty())
            return false;
    }

    bool found_solution = false;
    LocalClusterJointObjective best_objective;
    std::unordered_map<int, LocalActionOption> best_options;
    std::set<int> current_reserved_locations;
    std::set<std::pair<int, int>> current_edges;
    std::unordered_map<int, LocalActionOption> current_options;

    std::function<void(std::size_t)> dfs = [&](std::size_t index) {
        if (index == ordered_cluster.size())
        {
            const LocalClusterJointObjective objective =
                global_base_objective_baseline != nullptr
                    ? evaluate_local_cluster_joint_objective_against_baseline(
                          ordered_cluster, current_options, *global_base_objective_baseline)
                    : evaluate_local_cluster_joint_objective(ordered_cluster, current_options);
            bool better = !found_solution;
            if (!better)
            {
                better = global_base_objective_baseline != nullptr
                    ? global_base_objective_better_than(objective, best_objective)
                    : joint_objective_better_than(objective, best_objective);
            }
            if (better)
            {
                found_solution = true;
                best_objective = objective;
                best_options = current_options;
            }
            return;
        }

        const LocalClusterAgent& agent = ordered_cluster[index];
        const State& prev_state = simulated_states[agent.agent_id];
        for (const LocalActionOption& option : option_lists[index])
        {
            const int next_location = option.next_state.location;
            const auto edge = std::make_pair(prev_state.location, next_location);
            const auto reverse_edge = std::make_pair(next_location, prev_state.location);
            if (external_reserved_locations.find(next_location) != external_reserved_locations.end())
                continue;
            if (current_reserved_locations.find(next_location) != current_reserved_locations.end())
                continue;
            if (option.moved &&
                (external_accepted_edges.find(reverse_edge) != external_accepted_edges.end() ||
                 current_edges.find(reverse_edge) != current_edges.end()))
            {
                continue;
            }

            current_reserved_locations.insert(next_location);
            if (option.moved)
                current_edges.insert(edge);
            current_options[agent.agent_id] = option;
            dfs(index + 1);

            current_options.erase(agent.agent_id);
            if (option.moved)
                current_edges.erase(edge);
            current_reserved_locations.erase(next_location);
        }
    };

    dfs(0);
    if (!found_solution)
        return false;

    chosen_options = std::move(best_options);
    return true;
}

LocalClusterShadowEvaluation evaluate_local_cluster_baseline(
    const std::vector<LocalClusterAgent>& cluster,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::set<int>& external_reserved_locations,
    const std::set<std::pair<int, int>>& external_accepted_edges)
{
    LocalClusterShadowEvaluation evaluation;
    std::set<int> reserved_locations = external_reserved_locations;
    std::set<std::pair<int, int>> accepted_edges = external_accepted_edges;

    for (const LocalClusterAgent& agent : cluster)
    {
        const State& prev_state = simulated_states[agent.agent_id];
        const Action action = agent.base_action;
        const bool requested_forward = agent.requested_forward;
        const State next_state = rollout_next_state_simple(prev_state, action, env);

        if (!requested_forward)
        {
            if (action != Action::W)
                evaluation.actionful += 1;
            continue;
        }

        const bool requested_forward_action =
            action == Action::FW && next_state.location == agent.next_location;
        if (!requested_forward_action)
        {
            evaluation.blocked_forward += 1;
            continue;
        }

        const auto reverse_edge = std::make_pair(next_state.location, prev_state.location);
        const bool accept_forward =
            reserved_locations.find(next_state.location) == reserved_locations.end() &&
            accepted_edges.find(reverse_edge) == accepted_edges.end();
        if (!accept_forward)
        {
            evaluation.blocked_forward += 1;
            continue;
        }

        evaluation.actionful += 1;
        evaluation.accepted_forward += 1;
        reserved_locations.insert(next_state.location);
        accepted_edges.emplace(prev_state.location, next_state.location);
    }

    return evaluation;
}

LocalClusterShadowEvaluation evaluate_local_cluster_solution(
    const std::vector<LocalClusterAgent>& cluster,
    const std::unordered_map<int, LocalActionOption>& chosen_options)
{
    LocalClusterShadowEvaluation evaluation;
    for (const LocalClusterAgent& agent : cluster)
    {
        auto it = chosen_options.find(agent.agent_id);
        if (it == chosen_options.end())
            continue;
        const LocalActionOption& option = it->second;
        if (option.action != Action::W)
            evaluation.actionful += 1;
        if (agent.requested_forward &&
            !local_option_accepts_requested_forward(agent, option))
        {
            evaluation.blocked_forward += 1;
        }
        if (local_option_accepts_requested_forward(agent, option))
            evaluation.accepted_forward += 1;
    }
    return evaluation;
}

int local_action_option_score(
    const LocalClusterAgent& agent,
    const LocalActionOption& option)
{
    int option_score = 0;
    if (option.goal_reached)
        option_score += 2200;
    if (option.goal_progress)
        option_score += 700;
    if (option.base_action)
        option_score += 220;
    if (option.moved)
        option_score += 160;
    if (agent.yield_priority && option.moved)
        option_score += 900;
    if (agent.yield_priority && option.goal_progress)
        option_score += 500;
    if (agent.yield_priority && option.action == Action::W)
        option_score -= 420;
    option_score -= std::min(option.guidance_total, INT_MAX / 16);
    option_score -= agent.next_conflict * 16;
    if (agent.lower_bound <= 2 && option.goal_progress)
        option_score += 260;
    return option_score;
}

LocalClusterJointObjective evaluate_local_cluster_joint_objective(
    const std::vector<LocalClusterAgent>& cluster,
    const std::unordered_map<int, LocalActionOption>& chosen_options)
{
    LocalClusterJointObjective objective;
    for (const LocalClusterAgent& agent : cluster)
    {
        auto it = chosen_options.find(agent.agent_id);
        if (it == chosen_options.end())
            continue;

        const LocalActionOption& option = it->second;
        const bool accepted_requested_forward =
            local_option_accepts_requested_forward(agent, option);
        if (accepted_requested_forward)
        {
            objective.accepted_forward += 1;
            if (agent.dependency_target)
                objective.dependency_accepted_forward += 1;
        }
        else if (agent.requested_forward)
        {
            objective.blocked_forward += 1;
            if (agent.dependency_target)
                objective.dependency_blocked_forward += 1;
        }

        if (agent.yield_priority && option.moved)
            objective.yield_moved += 1;
        if (option.action != Action::W)
            objective.actionful += 1;
        objective.option_score += local_action_option_score(agent, option);
    }
    return objective;
}

LocalClusterJointObjective evaluate_local_cluster_joint_objective_against_baseline(
    const std::vector<LocalClusterAgent>& cluster,
    const std::unordered_map<int, LocalActionOption>& chosen_options,
    const LocalClusterShadowEvaluation& baseline)
{
    LocalClusterJointObjective objective =
        evaluate_local_cluster_joint_objective(cluster, chosen_options);
    objective.accepted_forward_delta =
        objective.accepted_forward - baseline.accepted_forward;
    objective.blocked_forward_reduction =
        baseline.blocked_forward - objective.blocked_forward;
    objective.actionful_delta = objective.actionful - baseline.actionful;
    return objective;
}

bool joint_objective_better_than(
    const LocalClusterJointObjective& lhs,
    const LocalClusterJointObjective& rhs)
{
    if (lhs.dependency_accepted_forward != rhs.dependency_accepted_forward)
        return lhs.dependency_accepted_forward > rhs.dependency_accepted_forward;
    if (lhs.dependency_blocked_forward != rhs.dependency_blocked_forward)
        return lhs.dependency_blocked_forward < rhs.dependency_blocked_forward;
    if (lhs.accepted_forward != rhs.accepted_forward)
        return lhs.accepted_forward > rhs.accepted_forward;
    if (lhs.blocked_forward != rhs.blocked_forward)
        return lhs.blocked_forward < rhs.blocked_forward;
    if (lhs.yield_moved != rhs.yield_moved)
        return lhs.yield_moved > rhs.yield_moved;
    if (lhs.actionful != rhs.actionful)
        return lhs.actionful > rhs.actionful;
    return lhs.option_score > rhs.option_score;
}

bool global_base_objective_better_than(
    const LocalClusterJointObjective& lhs,
    const LocalClusterJointObjective& rhs)
{
    if (lhs.accepted_forward_delta != rhs.accepted_forward_delta)
        return lhs.accepted_forward_delta > rhs.accepted_forward_delta;
    if (lhs.blocked_forward_reduction != rhs.blocked_forward_reduction)
        return lhs.blocked_forward_reduction > rhs.blocked_forward_reduction;
    if (lhs.actionful_delta != rhs.actionful_delta)
        return lhs.actionful_delta < rhs.actionful_delta;
    return joint_objective_better_than(lhs, rhs);
}

bool solve_local_cluster_priority_step(
    const std::vector<LocalClusterAgent>& cluster,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    bool sparse_mode,
    const std::unordered_map<int, int>& next_request_counts,
    const std::set<int>& external_reserved_locations,
    const std::set<std::pair<int, int>>& external_accepted_edges,
    std::unordered_map<int, LocalActionOption>& chosen_options)
{
    if (cluster.empty())
        return false;

    std::vector<LocalClusterAgent> ordered_cluster = cluster;
    std::sort(
        ordered_cluster.begin(),
        ordered_cluster.end(),
        [](const LocalClusterAgent& lhs, const LocalClusterAgent& rhs) {
            if (lhs.dependency_target != rhs.dependency_target)
                return lhs.dependency_target > rhs.dependency_target;
            if (lhs.yield_priority != rhs.yield_priority)
                return lhs.yield_priority > rhs.yield_priority;
            if (lhs.next_conflict != rhs.next_conflict)
                return lhs.next_conflict > rhs.next_conflict;
            if (lhs.lower_bound != rhs.lower_bound)
                return lhs.lower_bound < rhs.lower_bound;
            return lhs.agent_id < rhs.agent_id;
        });

    std::set<int> current_reserved_locations;
    std::set<std::pair<int, int>> current_edges;
    chosen_options.clear();

    for (const LocalClusterAgent& agent : ordered_cluster)
    {
        const State& prev_state = simulated_states[agent.agent_id];
        std::vector<LocalActionOption> options = enumerate_local_action_options(
            agent, prev_state, env, sparse_mode, next_request_counts);
        if (options.empty())
            return false;

        const LocalActionOption* best_option = nullptr;
        int best_score = INT_MIN;
        for (const LocalActionOption& option : options)
        {
            const int next_location = option.next_state.location;
            const auto edge = std::make_pair(prev_state.location, next_location);
            const auto reverse_edge = std::make_pair(next_location, prev_state.location);
            if (external_reserved_locations.find(next_location) != external_reserved_locations.end())
                continue;
            if (current_reserved_locations.find(next_location) != current_reserved_locations.end())
                continue;
            if (option.moved &&
                (external_accepted_edges.find(reverse_edge) != external_accepted_edges.end() ||
                 current_edges.find(reverse_edge) != current_edges.end()))
            {
                continue;
            }

            const int score = local_action_option_score(agent, option);
            if (score > best_score)
            {
                best_score = score;
                best_option = &option;
            }
        }

        if (best_option == nullptr)
            return false;

        chosen_options[agent.agent_id] = *best_option;
        current_reserved_locations.insert(best_option->next_state.location);
        if (best_option->moved)
        {
            current_edges.emplace(prev_state.location, best_option->next_state.location);
        }
    }

    return true;
}

bool is_pure_unresolved_low_cluster_count_attempt(
    const WindowedSubsetFocusStats& focus_stats,
    const std::vector<std::vector<LocalClusterAgent>>& clusters)
{
    if (focus_stats.focus_agents <= 0)
        return false;

    int max_cluster_size = 0;
    for (const auto& cluster : clusters)
        max_cluster_size = std::max(max_cluster_size, static_cast<int>(cluster.size()));

    return focus_stats.unresolved_forward_agents == focus_stats.focus_agents &&
           focus_stats.terminal_wait_agents == 0 &&
           clusters.size() >= 2 &&
           clusters.size() < 4 &&
           max_cluster_size >= 2;
}

bool is_single_large_cluster_unresolved_step(
    const WindowedSubsetFocusStats& focus_stats,
    const std::vector<std::vector<LocalClusterAgent>>& clusters)
{
    if (focus_stats.focus_agents <= 0 || focus_stats.unresolved_forward_agents != focus_stats.focus_agents ||
        focus_stats.terminal_wait_agents != 0 || clusters.size() != 1)
    {
        return false;
    }
    return static_cast<int>(clusters.front().size()) >= 2;
}

bool repair_better_than_baseline(
    const LocalClusterShadowEvaluation& baseline,
    const LocalClusterShadowEvaluation& repair)
{
    if (repair.accepted_forward != baseline.accepted_forward)
        return repair.accepted_forward > baseline.accepted_forward &&
               repair.blocked_forward <= baseline.blocked_forward;
    if (repair.blocked_forward != baseline.blocked_forward)
        return repair.blocked_forward < baseline.blocked_forward;
    return repair.actionful > baseline.actionful;
}

bool repair_yields_accepted_forward(
    const LocalClusterShadowEvaluation& baseline,
    const LocalClusterShadowEvaluation& repair)
{
    return repair.accepted_forward > baseline.accepted_forward &&
           repair.blocked_forward <= baseline.blocked_forward;
}

bool actionful_preserved_or_supported_by_accepted_yield(
    int reference_actionful,
    int repair_actionful,
    int accepted_forward_gain)
{
    if (repair_actionful >= reference_actionful)
        return true;
    const int actionful_loss = reference_actionful - repair_actionful;
    return accepted_forward_gain > 0 &&
           actionful_loss <= std::max(4, accepted_forward_gain);
}

bool repair_better_than_current(
    const LocalClusterShadowEvaluation& lhs,
    const LocalClusterShadowEvaluation& rhs)
{
    if (lhs.accepted_forward != rhs.accepted_forward)
        return lhs.accepted_forward > rhs.accepted_forward;
    if (lhs.blocked_forward != rhs.blocked_forward)
        return lhs.blocked_forward < rhs.blocked_forward;
    return lhs.actionful > rhs.actionful;
}

void record_two_cluster_shadow_probe(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const ExternalPlannerProposal& base_proposal,
    int step,
    const std::unordered_map<int, int>& next_request_counts,
    const std::vector<std::vector<LocalClusterAgent>>& clusters,
    const WindowedSubsetFocusStats& focus_stats)
{
    const bool sparse_open = is_sparse_open_map(env);
    const bool pure_attempt =
        is_pure_unresolved_low_cluster_count_attempt(focus_stats, clusters);
    if (step != 0 || !sparse_open || !pure_attempt)
    {
        planner_debug_kv(
            "two_cluster_probe_skip",
            "step=" + std::to_string(step) + " sparse_open=" +
                std::to_string(sparse_open ? 1 : 0) + " pure_attempt=" +
                std::to_string(pure_attempt ? 1 : 0) + " focus=" +
                std::to_string(focus_stats.focus_agents) + " unresolved=" +
                std::to_string(focus_stats.unresolved_forward_agents) + " terminal_wait=" +
                std::to_string(focus_stats.terminal_wait_agents) + " clusters=" +
                std::to_string(static_cast<int>(clusters.size())));
        return;
    }

    planner_debug_kv(
        "two_cluster_probe_enter",
        "focus=" + std::to_string(focus_stats.focus_agents) + " unresolved=" +
            std::to_string(focus_stats.unresolved_forward_agents) + " terminal_wait=" +
            std::to_string(focus_stats.terminal_wait_agents) + " clusters=" +
            std::to_string(static_cast<int>(clusters.size())));

    const std::vector<LocalClusterAgent>& cluster_a = clusters[0];
    const std::vector<LocalClusterAgent>& cluster_b = clusters[1];

    std::unordered_set<int> target_agents;
    for (const LocalClusterAgent& agent : cluster_a)
        target_agents.insert(agent.agent_id);
    for (const LocalClusterAgent& agent : cluster_b)
        target_agents.insert(agent.agent_id);

    std::set<int> base_reserved_locations;
    std::set<std::pair<int, int>> base_accepted_edges;
    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        if (target_agents.find(agent_id) != target_agents.end())
            continue;
        const State& prev_state = simulated_states[agent_id];
        const Action base_action = base_window_action_for_step(base_proposal, agent_id, step);
        const State next_state = rollout_next_state_simple(prev_state, base_action, env);
        base_reserved_locations.insert(next_state.location);
        if (next_state.location != prev_state.location)
            base_accepted_edges.emplace(prev_state.location, next_state.location);
    }

    std::vector<LocalClusterAgent> combined_cluster = cluster_a;
    combined_cluster.insert(combined_cluster.end(), cluster_b.begin(), cluster_b.end());
    const LocalClusterShadowEvaluation baseline = evaluate_local_cluster_baseline(
        combined_cluster,
        simulated_states,
        env,
        base_reserved_locations,
        base_accepted_edges);

    auto try_priority_order =
        [&](const std::vector<LocalClusterAgent>& first,
            const std::vector<LocalClusterAgent>& second,
            LocalClusterShadowEvaluation& evaluation) -> bool {
        std::set<int> reserved_locations = base_reserved_locations;
        std::set<std::pair<int, int>> accepted_edges = base_accepted_edges;
        std::unordered_map<int, LocalActionOption> combined_solution;

        std::unordered_map<int, LocalActionOption> first_solution;
        if (!solve_local_cluster_priority_step(
                first,
                simulated_states,
                env,
                true,
                next_request_counts,
                reserved_locations,
                accepted_edges,
                first_solution))
        {
            return false;
        }
        for (const LocalClusterAgent& agent : first)
        {
            const LocalActionOption& option = first_solution.at(agent.agent_id);
            combined_solution[agent.agent_id] = option;
            reserved_locations.insert(option.next_state.location);
            if (option.moved)
            {
                const State& prev_state = simulated_states[agent.agent_id];
                accepted_edges.emplace(prev_state.location, option.next_state.location);
            }
        }

        std::unordered_map<int, LocalActionOption> second_solution;
        if (!solve_local_cluster_priority_step(
                second,
                simulated_states,
                env,
                true,
                next_request_counts,
                reserved_locations,
                accepted_edges,
                second_solution))
        {
            return false;
        }
        for (const LocalClusterAgent& agent : second)
            combined_solution[agent.agent_id] = second_solution.at(agent.agent_id);

        evaluation = evaluate_local_cluster_solution(combined_cluster, combined_solution);
        return true;
    };

    LocalClusterShadowEvaluation best_repair = baseline;
    bool solved = false;

    LocalClusterShadowEvaluation ab_repair;
    if (try_priority_order(cluster_a, cluster_b, ab_repair))
    {
        solved = true;
        if (repair_better_than_current(ab_repair, best_repair))
            best_repair = ab_repair;
    }

    LocalClusterShadowEvaluation ba_repair;
    if (try_priority_order(cluster_b, cluster_a, ba_repair))
    {
        solved = true;
        if (repair_better_than_current(ba_repair, best_repair))
            best_repair = ba_repair;
    }

    external_planner_diagnostics_accumulator.two_cluster_shadow_probes += 1;
    external_planner_diagnostics_accumulator.two_cluster_shadow_cluster_agents +=
        static_cast<std::int64_t>(combined_cluster.size());
    external_planner_diagnostics_accumulator.two_cluster_shadow_cluster_count += 2;
    external_planner_diagnostics_accumulator.two_cluster_shadow_max_cluster_size =
        std::max<std::int64_t>(
            external_planner_diagnostics_accumulator.two_cluster_shadow_max_cluster_size,
            std::max(cluster_a.size(), cluster_b.size()));
    external_planner_diagnostics_accumulator.two_cluster_shadow_baseline_actionful +=
        baseline.actionful;
    external_planner_diagnostics_accumulator.two_cluster_shadow_baseline_accepted_forward +=
        baseline.accepted_forward;
    external_planner_diagnostics_accumulator.two_cluster_shadow_baseline_blocked_forward +=
        baseline.blocked_forward;
    external_planner_diagnostics_accumulator.two_cluster_shadow_repair_actionful +=
        best_repair.actionful;
    external_planner_diagnostics_accumulator.two_cluster_shadow_repair_accepted_forward +=
        best_repair.accepted_forward;
    external_planner_diagnostics_accumulator.two_cluster_shadow_repair_blocked_forward +=
        best_repair.blocked_forward;

    external_planner_diagnostics_accumulator.last_two_cluster_shadow_probe = 1;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_cluster_agents =
        static_cast<int>(combined_cluster.size());
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_cluster_count = 2;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_max_cluster_size =
        std::max(static_cast<int>(cluster_a.size()), static_cast<int>(cluster_b.size()));
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_baseline_actionful =
        baseline.actionful;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_baseline_accepted_forward =
        baseline.accepted_forward;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_baseline_blocked_forward =
        baseline.blocked_forward;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_repair_actionful =
        best_repair.actionful;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_repair_accepted_forward =
        best_repair.accepted_forward;
    external_planner_diagnostics_accumulator.last_two_cluster_shadow_repair_blocked_forward =
        best_repair.blocked_forward;

    const bool improved = solved && repair_better_than_baseline(baseline, best_repair);
    if (improved)
    {
        external_planner_diagnostics_accumulator.two_cluster_shadow_improved_probes += 1;
        external_planner_diagnostics_accumulator.last_two_cluster_shadow_improved_probe = 1;
    }
}

void record_carry_over_shadow_probe(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const ExternalPlannerProposal& base_proposal,
    int step,
    const std::unordered_map<int, int>& next_request_counts,
    const std::vector<LocalClusterAgent>& step0_cluster,
    const std::vector<LocalClusterAgent>& step1_cluster,
    const WindowedSubsetFocusStats& step0_focus_stats,
    const WindowedSubsetFocusStats& step1_focus_stats)
{
    if (step != 1 || !is_sparse_open_map(env) || step0_cluster.empty() || step1_cluster.empty())
        return;
    if (step0_focus_stats.focus_agents <= 0 || step1_focus_stats.focus_agents <= 0)
        return;

    std::unordered_set<int> step0_agents;
    for (const LocalClusterAgent& agent : step0_cluster)
        step0_agents.insert(agent.agent_id);

    std::vector<LocalClusterAgent> combined_cluster = step1_cluster;
    int overlap_agents = 0;
    for (const LocalClusterAgent& agent : step1_cluster)
    {
        if (step0_agents.find(agent.agent_id) != step0_agents.end())
            overlap_agents += 1;
    }
    if (overlap_agents <= 0)
        return;

    std::unordered_set<int> target_agents;
    for (const LocalClusterAgent& agent : combined_cluster)
        target_agents.insert(agent.agent_id);

    std::set<int> base_reserved_locations;
    std::set<std::pair<int, int>> base_accepted_edges;
    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        if (target_agents.find(agent_id) != target_agents.end())
            continue;
        const State& prev_state = simulated_states[agent_id];
        const Action base_action = base_window_action_for_step(base_proposal, agent_id, step);
        const State next_state = rollout_next_state_simple(prev_state, base_action, env);
        base_reserved_locations.insert(next_state.location);
        if (next_state.location != prev_state.location)
            base_accepted_edges.emplace(prev_state.location, next_state.location);
    }

    const LocalClusterShadowEvaluation baseline = evaluate_local_cluster_baseline(
        combined_cluster, simulated_states, env, base_reserved_locations, base_accepted_edges);

    LocalClusterShadowEvaluation repair = baseline;
    bool solved = false;
    std::unordered_map<int, LocalActionOption> cluster_solution;
    if (solve_local_cluster_priority_step(
            combined_cluster,
            simulated_states,
            env,
            true,
            next_request_counts,
            base_reserved_locations,
            base_accepted_edges,
            cluster_solution))
    {
        solved = true;
        repair = evaluate_local_cluster_solution(combined_cluster, cluster_solution);
    }

    external_planner_diagnostics_accumulator.carry_over_shadow_probes += 1;
    external_planner_diagnostics_accumulator.carry_over_shadow_cluster_agents +=
        static_cast<std::int64_t>(combined_cluster.size());
    external_planner_diagnostics_accumulator.carry_over_shadow_overlap_agents += overlap_agents;
    external_planner_diagnostics_accumulator.carry_over_shadow_step0_max_cluster_size =
        std::max<std::int64_t>(
            external_planner_diagnostics_accumulator.carry_over_shadow_step0_max_cluster_size,
            static_cast<int>(step0_cluster.size()));
    external_planner_diagnostics_accumulator.carry_over_shadow_step1_max_cluster_size =
        std::max<std::int64_t>(
            external_planner_diagnostics_accumulator.carry_over_shadow_step1_max_cluster_size,
            static_cast<int>(step1_cluster.size()));
    external_planner_diagnostics_accumulator.carry_over_shadow_baseline_actionful +=
        baseline.actionful;
    external_planner_diagnostics_accumulator.carry_over_shadow_baseline_accepted_forward +=
        baseline.accepted_forward;
    external_planner_diagnostics_accumulator.carry_over_shadow_baseline_blocked_forward +=
        baseline.blocked_forward;
    external_planner_diagnostics_accumulator.carry_over_shadow_repair_actionful +=
        repair.actionful;
    external_planner_diagnostics_accumulator.carry_over_shadow_repair_accepted_forward +=
        repair.accepted_forward;
    external_planner_diagnostics_accumulator.carry_over_shadow_repair_blocked_forward +=
        repair.blocked_forward;

    external_planner_diagnostics_accumulator.last_carry_over_shadow_probe = 1;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_cluster_agents =
        static_cast<int>(combined_cluster.size());
    external_planner_diagnostics_accumulator.last_carry_over_shadow_overlap_agents =
        overlap_agents;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_step0_max_cluster_size =
        static_cast<int>(step0_cluster.size());
    external_planner_diagnostics_accumulator.last_carry_over_shadow_step1_max_cluster_size =
        static_cast<int>(step1_cluster.size());
    external_planner_diagnostics_accumulator.last_carry_over_shadow_baseline_actionful =
        baseline.actionful;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_baseline_accepted_forward =
        baseline.accepted_forward;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_baseline_blocked_forward =
        baseline.blocked_forward;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_repair_actionful =
        repair.actionful;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_repair_accepted_forward =
        repair.accepted_forward;
    external_planner_diagnostics_accumulator.last_carry_over_shadow_repair_blocked_forward =
        repair.blocked_forward;

    const bool improved = solved && repair_better_than_baseline(baseline, repair);
    if (improved)
    {
        external_planner_diagnostics_accumulator.carry_over_shadow_improved_probes += 1;
        external_planner_diagnostics_accumulator.last_carry_over_shadow_improved_probe = 1;
    }
}

void record_sparse_step0_shadow_probe(
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env)
{
    external_planner_diagnostics_accumulator.sparse_step0_shadow_probes += 1;
    external_planner_diagnostics_accumulator.last_sparse_step0_shadow_probe = 1;

    std::vector<PlannerFrontierCandidate> frontier =
        collect_active_frontier(env, simulated_states);
    if (frontier.empty())
        return;

    std::vector<int> unique_goals;
    std::vector<int> agent_locations;
    std::vector<int> agent_goal_indices;
    std::unordered_map<int, int> goal_to_index;
    unique_goals.reserve(frontier.size());
    agent_locations.reserve(frontier.size());
    agent_goal_indices.reserve(frontier.size());
    for (PlannerFrontierCandidate& candidate : frontier)
    {
        auto [it, inserted] =
            goal_to_index.emplace(candidate.goal_location, static_cast<int>(unique_goals.size()));
        if (inserted)
            unique_goals.push_back(candidate.goal_location);
        candidate.goal_index = it->second;
        agent_locations.push_back(candidate.agent_location);
        agent_goal_indices.push_back(candidate.goal_index);
    }

    CombinedTrackCuda::PlannerPathBatch batched_paths =
        CombinedTrackCuda::batch_plan_guided_paths(
            env, agent_locations, unique_goals, agent_goal_indices);

    std::unordered_map<int, int> next_request_counts;
    for (std::size_t i = 0; i < frontier.size(); ++i)
    {
        frontier[i].lower_bound = batched_paths.exact_distances[i];
        frontier[i].next_location = batched_paths.next_locations[i];
        next_request_counts[frontier[i].next_location] += 1;
    }
    for (PlannerFrontierCandidate& candidate : frontier)
        candidate.next_conflict = next_request_counts[candidate.next_location];

    std::vector<std::vector<LocalClusterAgent>> clusters =
        build_local_focus_clusters(frontier, simulated_states, env, next_request_counts);
    if (clusters.empty())
        return;

    std::set<int> reserved_locations;
    for (const State& state : simulated_states)
        reserved_locations.insert(state.location);

    for (const std::vector<LocalClusterAgent>& cluster : clusters)
    {
        std::set<int> cluster_reserved = reserved_locations;
        for (const LocalClusterAgent& agent : cluster)
            cluster_reserved.erase(simulated_states[agent.agent_id].location);

        std::unordered_map<int, LocalActionOption> cluster_solution;
        if (!solve_local_cluster_joint_step(
                cluster,
                simulated_states,
                env,
                true,
                next_request_counts,
                cluster_reserved,
                {},
                cluster_solution))
        {
            continue;
        }

        const LocalClusterShadowEvaluation baseline =
            evaluate_local_cluster_baseline(cluster, simulated_states, env, cluster_reserved, {});
        const LocalClusterShadowEvaluation solution =
            evaluate_local_cluster_solution(cluster, cluster_solution);
        const bool improved =
            solution.accepted_forward > baseline.accepted_forward ||
            (solution.accepted_forward == baseline.accepted_forward &&
             solution.actionful > baseline.actionful);

        external_planner_diagnostics_accumulator.sparse_step0_shadow_solved_clusters += 1;
        external_planner_diagnostics_accumulator.sparse_step0_shadow_cluster_agents +=
            static_cast<std::int64_t>(cluster.size());
        external_planner_diagnostics_accumulator.sparse_step0_shadow_max_cluster_size =
            std::max<std::int64_t>(
                external_planner_diagnostics_accumulator.sparse_step0_shadow_max_cluster_size,
                static_cast<std::int64_t>(cluster.size()));
        external_planner_diagnostics_accumulator.sparse_step0_shadow_baseline_actionful +=
            baseline.actionful;
        external_planner_diagnostics_accumulator
            .sparse_step0_shadow_baseline_accepted_forward += baseline.accepted_forward;
        external_planner_diagnostics_accumulator.sparse_step0_shadow_step2_actionful +=
            solution.actionful;
        external_planner_diagnostics_accumulator.sparse_step0_shadow_step2_accepted_forward +=
            solution.accepted_forward;
        if (improved)
            external_planner_diagnostics_accumulator.sparse_step0_shadow_improved_clusters += 1;

        external_planner_diagnostics_accumulator.last_sparse_step0_shadow_solved_clusters += 1;
        external_planner_diagnostics_accumulator.last_sparse_step0_shadow_cluster_agents +=
            static_cast<int>(cluster.size());
        external_planner_diagnostics_accumulator.last_sparse_step0_shadow_max_cluster_size =
            std::max(
                external_planner_diagnostics_accumulator
                    .last_sparse_step0_shadow_max_cluster_size,
                static_cast<int>(cluster.size()));
        external_planner_diagnostics_accumulator.last_sparse_step0_shadow_baseline_actionful +=
            baseline.actionful;
        external_planner_diagnostics_accumulator
            .last_sparse_step0_shadow_baseline_accepted_forward += baseline.accepted_forward;
        external_planner_diagnostics_accumulator.last_sparse_step0_shadow_step2_actionful +=
            solution.actionful;
        external_planner_diagnostics_accumulator
            .last_sparse_step0_shadow_step2_accepted_forward += solution.accepted_forward;
        if (improved)
        {
            external_planner_diagnostics_accumulator.last_sparse_step0_shadow_improved_clusters +=
                1;
        }
    }
}

void record_destroy_repair_shadow_probe(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal)
{
    external_planner_diagnostics_accumulator.destroy_repair_shadow_probes += 1;
    external_planner_diagnostics_accumulator.last_destroy_repair_shadow_probe = 1;

    if (base_proposal.actions.empty() || base_proposal.horizon <= 0)
        return;

    const bool sparse_mode = is_sparse_open_map(env);
    std::vector<State> simulated_states = env.curr_states;
    const int horizon = std::min<int>(
        base_proposal.horizon,
        base_proposal.actions.empty() ? 0 : static_cast<int>(base_proposal.actions[0].size()));

    for (int step = 0; step < horizon; ++step)
    {
        std::vector<PlannerFrontierCandidate> frontier =
            collect_active_frontier(env, simulated_states);
        if (frontier.empty())
            break;

        std::vector<int> unique_goals;
        std::vector<int> agent_locations;
        std::vector<int> agent_goal_indices;
        std::unordered_map<int, int> goal_to_index;
        unique_goals.reserve(frontier.size());
        agent_locations.reserve(frontier.size());
        agent_goal_indices.reserve(frontier.size());
        for (PlannerFrontierCandidate& candidate : frontier)
        {
            auto [it, inserted] =
                goal_to_index.emplace(candidate.goal_location, static_cast<int>(unique_goals.size()));
            if (inserted)
                unique_goals.push_back(candidate.goal_location);
            candidate.goal_index = it->second;
            agent_locations.push_back(candidate.agent_location);
            agent_goal_indices.push_back(candidate.goal_index);
        }

        CombinedTrackCuda::PlannerPathBatch batched_paths =
            CombinedTrackCuda::batch_plan_guided_paths(
                env, agent_locations, unique_goals, agent_goal_indices);

        std::unordered_map<int, int> next_request_counts;
        for (std::size_t i = 0; i < frontier.size(); ++i)
        {
            frontier[i].lower_bound = batched_paths.exact_distances[i];
            frontier[i].next_location = batched_paths.next_locations[i];
            next_request_counts[frontier[i].next_location] += 1;
        }
        for (PlannerFrontierCandidate& candidate : frontier)
            candidate.next_conflict = next_request_counts[candidate.next_location];

        std::vector<std::vector<LocalClusterAgent>> clusters =
            build_windowed_subset_clusters(
                frontier,
                simulated_states,
                env,
                next_request_counts,
                base_proposal,
                step);

        std::vector<State> base_next_states = simulated_states;
        std::set<int> base_reserved_locations;
        std::set<std::pair<int, int>> base_accepted_edges;
        for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
        {
            const State& prev_state = simulated_states[agent_id];
            const Action base_action = base_window_action_for_step(base_proposal, agent_id, step);
            const State next_state = rollout_next_state_simple(prev_state, base_action, env);
            base_next_states[agent_id] = next_state;
            base_reserved_locations.insert(next_state.location);
            if (next_state.location != prev_state.location)
                base_accepted_edges.emplace(prev_state.location, next_state.location);
        }

        for (const std::vector<LocalClusterAgent>& cluster : clusters)
        {
            if (cluster.empty())
                continue;

            std::set<int> cluster_reserved = base_reserved_locations;
            std::set<std::pair<int, int>> cluster_edges = base_accepted_edges;
            for (const LocalClusterAgent& agent : cluster)
            {
                const State& prev_state = simulated_states[agent.agent_id];
                const Action base_action =
                    base_window_action_for_step(base_proposal, agent.agent_id, step);
                const State next_state = rollout_next_state_simple(prev_state, base_action, env);
                cluster_reserved.erase(next_state.location);
                if (next_state.location != prev_state.location)
                    cluster_edges.erase(std::make_pair(prev_state.location, next_state.location));
            }

            std::unordered_map<int, LocalActionOption> cluster_solution;
            if (!solve_local_cluster_joint_step(
                    cluster,
                    simulated_states,
                    env,
                    sparse_mode,
                    next_request_counts,
                    cluster_reserved,
                    cluster_edges,
                    cluster_solution))
            {
                continue;
            }

            const LocalClusterShadowEvaluation baseline =
                evaluate_local_cluster_baseline(
                    cluster, simulated_states, env, cluster_reserved, cluster_edges);
            const LocalClusterShadowEvaluation repair =
                evaluate_local_cluster_solution(cluster, cluster_solution);
            const bool improved =
                repair.accepted_forward > baseline.accepted_forward ||
                (repair.accepted_forward == baseline.accepted_forward &&
                 repair.actionful > baseline.actionful);

            external_planner_diagnostics_accumulator.destroy_repair_shadow_solved_clusters += 1;
            external_planner_diagnostics_accumulator.destroy_repair_shadow_cluster_agents +=
                static_cast<std::int64_t>(cluster.size());
            external_planner_diagnostics_accumulator.destroy_repair_shadow_max_cluster_size =
                std::max<std::int64_t>(
                    external_planner_diagnostics_accumulator
                        .destroy_repair_shadow_max_cluster_size,
                    static_cast<std::int64_t>(cluster.size()));
            external_planner_diagnostics_accumulator.destroy_repair_shadow_baseline_actionful +=
                baseline.actionful;
            external_planner_diagnostics_accumulator
                .destroy_repair_shadow_baseline_accepted_forward += baseline.accepted_forward;
            external_planner_diagnostics_accumulator.destroy_repair_shadow_repair_actionful +=
                repair.actionful;
            external_planner_diagnostics_accumulator
                .destroy_repair_shadow_repair_accepted_forward += repair.accepted_forward;
            if (improved)
            {
                external_planner_diagnostics_accumulator.destroy_repair_shadow_improved_clusters +=
                    1;
            }

            external_planner_diagnostics_accumulator.last_destroy_repair_shadow_solved_clusters +=
                1;
            external_planner_diagnostics_accumulator.last_destroy_repair_shadow_cluster_agents +=
                static_cast<int>(cluster.size());
            external_planner_diagnostics_accumulator.last_destroy_repair_shadow_max_cluster_size =
                std::max(
                    external_planner_diagnostics_accumulator
                        .last_destroy_repair_shadow_max_cluster_size,
                    static_cast<int>(cluster.size()));
            external_planner_diagnostics_accumulator
                .last_destroy_repair_shadow_baseline_actionful += baseline.actionful;
            external_planner_diagnostics_accumulator
                .last_destroy_repair_shadow_baseline_accepted_forward +=
                baseline.accepted_forward;
            external_planner_diagnostics_accumulator.last_destroy_repair_shadow_repair_actionful +=
                repair.actionful;
            external_planner_diagnostics_accumulator
                .last_destroy_repair_shadow_repair_accepted_forward += repair.accepted_forward;
            if (improved)
            {
                external_planner_diagnostics_accumulator
                    .last_destroy_repair_shadow_improved_clusters += 1;
            }
        }

        simulated_states.swap(base_next_states);
    }
}

bool should_probe_blocked_forward_shadow(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& proposal)
{
    const bool random_family = CombinedTrackProfile::scene_matches_profile(
        env,
        CombinedTrackProfile::SceneProfile::Random);
    return random_family && proposal.policy_name == "open_relaxed" &&
           (proposal.rejection_reason == "blocked_forward_ratio" ||
            proposal.rejection_reason == "raw_blocked_forward_ratio");
}

void record_blocked_forward_shadow_probe(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal)
{
    external_planner_diagnostics_accumulator.blocked_forward_shadow_probes += 1;
    external_planner_diagnostics_accumulator.last_blocked_forward_shadow_probe = 1;

    std::vector<State> simulated_states = env.curr_states;
    std::vector<PlannerFrontierCandidate> frontier =
        collect_active_frontier(env, simulated_states);
    if (frontier.empty())
        return;

    std::vector<int> unique_goals;
    std::vector<int> agent_locations;
    std::vector<int> agent_goal_indices;
    std::unordered_map<int, int> goal_to_index;
    unique_goals.reserve(frontier.size());
    agent_locations.reserve(frontier.size());
    agent_goal_indices.reserve(frontier.size());
    for (PlannerFrontierCandidate& candidate : frontier)
    {
        auto [it, inserted] =
            goal_to_index.emplace(candidate.goal_location, static_cast<int>(unique_goals.size()));
        if (inserted)
            unique_goals.push_back(candidate.goal_location);
        candidate.goal_index = it->second;
        agent_locations.push_back(candidate.agent_location);
        agent_goal_indices.push_back(candidate.goal_index);
    }

    CombinedTrackCuda::PlannerPathBatch batched_paths =
        CombinedTrackCuda::batch_plan_guided_paths(
            env, agent_locations, unique_goals, agent_goal_indices);

    std::unordered_map<int, int> next_request_counts;
    for (std::size_t i = 0; i < frontier.size(); ++i)
    {
        frontier[i].lower_bound = batched_paths.exact_distances[i];
        frontier[i].next_location = batched_paths.next_locations[i];
        next_request_counts[frontier[i].next_location] += 1;
    }
    for (PlannerFrontierCandidate& candidate : frontier)
        candidate.next_conflict = next_request_counts[candidate.next_location];

    std::vector<std::vector<LocalClusterAgent>> clusters =
        build_blocked_forward_shadow_clusters(frontier, simulated_states, base_proposal);
    if (clusters.empty())
        return;

    std::set<int> reserved_locations;
    for (const State& state : simulated_states)
        reserved_locations.insert(state.location);

    for (const std::vector<LocalClusterAgent>& cluster : clusters)
    {
        std::set<int> cluster_reserved = reserved_locations;
        for (const LocalClusterAgent& agent : cluster)
            cluster_reserved.erase(simulated_states[agent.agent_id].location);

        std::unordered_map<int, LocalActionOption> cluster_solution;
        if (!solve_local_cluster_joint_step(
                cluster,
                simulated_states,
                env,
                false,
                next_request_counts,
                cluster_reserved,
                {},
                cluster_solution))
        {
            continue;
        }

        const LocalClusterShadowEvaluation baseline =
            evaluate_local_cluster_baseline(cluster, simulated_states, env, cluster_reserved, {});
        const LocalClusterShadowEvaluation repair =
            evaluate_local_cluster_solution(cluster, cluster_solution);
        const bool improved =
            repair.accepted_forward > baseline.accepted_forward ||
            (repair.accepted_forward == baseline.accepted_forward &&
             repair.actionful > baseline.actionful);

        external_planner_diagnostics_accumulator.blocked_forward_shadow_solved_clusters += 1;
        external_planner_diagnostics_accumulator.blocked_forward_shadow_cluster_agents +=
            static_cast<std::int64_t>(cluster.size());
        external_planner_diagnostics_accumulator.blocked_forward_shadow_max_cluster_size =
            std::max<std::int64_t>(
                external_planner_diagnostics_accumulator
                    .blocked_forward_shadow_max_cluster_size,
                static_cast<std::int64_t>(cluster.size()));
        external_planner_diagnostics_accumulator.blocked_forward_shadow_baseline_actionful +=
            baseline.actionful;
        external_planner_diagnostics_accumulator
            .blocked_forward_shadow_baseline_accepted_forward += baseline.accepted_forward;
        external_planner_diagnostics_accumulator.blocked_forward_shadow_repair_actionful +=
            repair.actionful;
        external_planner_diagnostics_accumulator
            .blocked_forward_shadow_repair_accepted_forward += repair.accepted_forward;
        if (improved)
            external_planner_diagnostics_accumulator.blocked_forward_shadow_improved_clusters += 1;

        external_planner_diagnostics_accumulator.last_blocked_forward_shadow_solved_clusters += 1;
        external_planner_diagnostics_accumulator.last_blocked_forward_shadow_cluster_agents +=
            static_cast<int>(cluster.size());
        external_planner_diagnostics_accumulator.last_blocked_forward_shadow_max_cluster_size =
            std::max(
                external_planner_diagnostics_accumulator
                    .last_blocked_forward_shadow_max_cluster_size,
                static_cast<int>(cluster.size()));
        external_planner_diagnostics_accumulator.last_blocked_forward_shadow_baseline_actionful +=
            baseline.actionful;
        external_planner_diagnostics_accumulator
            .last_blocked_forward_shadow_baseline_accepted_forward += baseline.accepted_forward;
        external_planner_diagnostics_accumulator.last_blocked_forward_shadow_repair_actionful +=
            repair.actionful;
        external_planner_diagnostics_accumulator
            .last_blocked_forward_shadow_repair_accepted_forward += repair.accepted_forward;
        if (improved)
            external_planner_diagnostics_accumulator.last_blocked_forward_shadow_improved_clusters +=
                1;
    }
}

void record_windowed_subset_profile(
    int focus_agents,
    int unresolved_forward_agents,
    int contested_forward_agents,
    int terminal_wait_agents,
    int cluster_count,
    int max_cluster_size,
    int repaired_clusters,
    int improved_clusters,
    int repaired_agents)
{
    external_planner_diagnostics_accumulator.windowed_subset_profile_episodes += 1;
    external_planner_diagnostics_accumulator.windowed_subset_profile_focus_agents += focus_agents;
    external_planner_diagnostics_accumulator.windowed_subset_profile_unresolved_forward_agents +=
        unresolved_forward_agents;
    external_planner_diagnostics_accumulator.windowed_subset_profile_contested_forward_agents +=
        contested_forward_agents;
    external_planner_diagnostics_accumulator.windowed_subset_profile_terminal_wait_agents +=
        terminal_wait_agents;
    external_planner_diagnostics_accumulator.windowed_subset_profile_cluster_count += cluster_count;
    external_planner_diagnostics_accumulator.windowed_subset_profile_max_cluster_size =
        std::max<std::int64_t>(
            external_planner_diagnostics_accumulator.windowed_subset_profile_max_cluster_size,
            max_cluster_size);
    external_planner_diagnostics_accumulator.windowed_subset_profile_repaired_clusters +=
        repaired_clusters;
    external_planner_diagnostics_accumulator.windowed_subset_profile_improved_clusters +=
        improved_clusters;
    external_planner_diagnostics_accumulator.windowed_subset_profile_repaired_agents +=
        repaired_agents;

    external_planner_diagnostics_accumulator.last_windowed_subset_profile_episode = 1;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_focus_agents =
        focus_agents;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_unresolved_forward_agents =
        unresolved_forward_agents;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_contested_forward_agents =
        contested_forward_agents;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_terminal_wait_agents =
        terminal_wait_agents;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_cluster_count =
        cluster_count;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_max_cluster_size =
        max_cluster_size;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_repaired_clusters =
        repaired_clusters;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_improved_clusters =
        improved_clusters;
    external_planner_diagnostics_accumulator.last_windowed_subset_profile_repaired_agents =
        repaired_agents;
}

void record_windowed_subset_attempt(
    bool shadow_hit,
    bool low_forward_mass_shadow_hit,
    bool singleton_fragmented_shadow_hit,
    bool committed,
    const std::string& reason,
    int focus_agents,
    int unresolved_forward_agents,
    int contested_forward_agents,
    int terminal_wait_agents,
    int cluster_count,
    int max_cluster_size,
    int repaired_clusters,
    int improved_clusters,
    int repaired_agents,
    const ExternalPlannerProposal& proposal)
{
    external_planner_diagnostics_accumulator.windowed_subset_attempts += 1;
    if (committed)
        external_planner_diagnostics_accumulator.windowed_subset_commits += 1;
    else
        external_planner_diagnostics_accumulator.windowed_subset_fallbacks += 1;
    if (shadow_hit)
    {
        external_planner_diagnostics_accumulator.windowed_subset_preattempt_shadow_hits += 1;
        if (committed)
        {
            external_planner_diagnostics_accumulator.windowed_subset_preattempt_shadow_commits +=
                1;
        }
        else if (reason == "windowed_subset_no_gain")
        {
            external_planner_diagnostics_accumulator.windowed_subset_preattempt_shadow_no_gain += 1;
        }
    }
    if (low_forward_mass_shadow_hit)
    {
        external_planner_diagnostics_accumulator.windowed_subset_low_forward_mass_shadow_hits += 1;
        if (committed)
        {
            external_planner_diagnostics_accumulator
                .windowed_subset_low_forward_mass_shadow_commits += 1;
        }
        else if (reason == "windowed_subset_no_gain")
        {
            external_planner_diagnostics_accumulator
                .windowed_subset_low_forward_mass_shadow_no_gain += 1;
        }
    }
    if (singleton_fragmented_shadow_hit)
    {
        external_planner_diagnostics_accumulator
            .windowed_subset_singleton_fragmented_shadow_hits += 1;
        if (committed)
        {
            external_planner_diagnostics_accumulator
                .windowed_subset_singleton_fragmented_shadow_commits += 1;
        }
        else if (reason == "windowed_subset_no_gain")
        {
            external_planner_diagnostics_accumulator
                .windowed_subset_singleton_fragmented_shadow_no_gain += 1;
        }
    }

    external_planner_diagnostics_accumulator.last_windowed_subset_attempt = 1;
    external_planner_diagnostics_accumulator.last_windowed_subset_commit = committed ? 1 : 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_preattempt_shadow_hit =
        shadow_hit ? 1 : 0;
    external_planner_diagnostics_accumulator.last_windowed_subset_focus_agents = focus_agents;
    external_planner_diagnostics_accumulator.last_windowed_subset_unresolved_forward_agents =
        unresolved_forward_agents;
    external_planner_diagnostics_accumulator.last_windowed_subset_contested_forward_agents =
        contested_forward_agents;
    external_planner_diagnostics_accumulator.last_windowed_subset_terminal_wait_agents =
        terminal_wait_agents;
    external_planner_diagnostics_accumulator.last_windowed_subset_cluster_count = cluster_count;
    external_planner_diagnostics_accumulator.last_windowed_subset_max_cluster_size =
        max_cluster_size;
    external_planner_diagnostics_accumulator.last_windowed_subset_repaired_clusters =
        repaired_clusters;
    external_planner_diagnostics_accumulator.last_windowed_subset_improved_clusters =
        improved_clusters;
    external_planner_diagnostics_accumulator.last_windowed_subset_repaired_agents =
        repaired_agents;
    external_planner_diagnostics_accumulator.last_windowed_subset_active_slots =
        proposal.active_slots;
    external_planner_diagnostics_accumulator.last_windowed_subset_actionful_slots =
        proposal.actionful_slots;
    external_planner_diagnostics_accumulator.last_windowed_subset_requested_forward =
        proposal.requested_forward;
    external_planner_diagnostics_accumulator.last_windowed_subset_accepted_forward =
        proposal.accepted_forward;
    external_planner_diagnostics_accumulator.last_windowed_subset_blocked_forward =
        proposal.blocked_forward;
    external_planner_diagnostics_accumulator.last_windowed_subset_reason = reason;
}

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
    const LocalFocusClusterSummary& summary)
{
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_attempts += 1;
    if (committed)
        external_planner_diagnostics_accumulator.short_horizon_subset_primary_commits += 1;
    else
        external_planner_diagnostics_accumulator.short_horizon_subset_primary_fallbacks += 1;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_frontier_size +=
        frontier_size;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_subset_size +=
        subset_size;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_horizon += horizon;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_base_accepted_forward +=
        base_accepted_forward;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_final_accepted_forward +=
        final_accepted_forward;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_base_blocked_forward +=
        base_blocked_forward;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_final_blocked_forward +=
        final_blocked_forward;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_base_actionful_slots +=
        base_actionful_slots;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_final_actionful_slots +=
        final_actionful_slots;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_changed_agents +=
        changed_agents;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_changed_slots +=
        changed_slots;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_solved_clusters +=
        solved_clusters;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_cluster_count +=
        summary.cluster_count;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_max_cluster_size +=
        summary.max_cluster_size;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_near_goal_agents +=
        summary.near_goal_agents;
    external_planner_diagnostics_accumulator.short_horizon_subset_primary_contested_agents +=
        summary.contested_agents;

    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_attempt = 1;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_commit =
        committed ? 1 : 0;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_profile = profile;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_reason = reason;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_frontier_size =
        frontier_size;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_subset_size =
        subset_size;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_horizon = horizon;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_base_accepted_forward = base_accepted_forward;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_final_accepted_forward = final_accepted_forward;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_base_blocked_forward = base_blocked_forward;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_final_blocked_forward = final_blocked_forward;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_base_actionful_slots = base_actionful_slots;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_final_actionful_slots = final_actionful_slots;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_changed_agents =
        changed_agents;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_changed_slots =
        changed_slots;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_solved_clusters =
        solved_clusters;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_cluster_count =
        summary.cluster_count;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_max_cluster_size = summary.max_cluster_size;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_near_goal_agents =
        summary.near_goal_agents;
    external_planner_diagnostics_accumulator.last_short_horizon_subset_primary_contested_agents =
        summary.contested_agents;
}

void record_short_horizon_subset_primary_selector_diagnostics(
    const ShortHorizonSubsetContext& context,
    int selector_pair_plus_one_selected_count,
    int selector_contested_pair_selected_count)
{
    const int pair_bucket_count = context.step0_city_pair_bucket_count;
    const int pair_plus_one_candidate_count = context.step0_city_pair_plus_one_candidate_count;
    const int pair_plus_one_unselected_count =
        std::max(0, pair_plus_one_candidate_count - selector_pair_plus_one_selected_count);

    external_planner_diagnostics_accumulator
        .short_horizon_subset_primary_step0_pair_bucket_count += pair_bucket_count;
    external_planner_diagnostics_accumulator
        .short_horizon_subset_primary_step0_pair_plus_one_candidate_count +=
        pair_plus_one_candidate_count;
    external_planner_diagnostics_accumulator
        .short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count +=
        selector_pair_plus_one_selected_count;
    external_planner_diagnostics_accumulator
        .short_horizon_subset_primary_step0_selector_contested_pair_selected_count +=
        selector_contested_pair_selected_count;
    external_planner_diagnostics_accumulator
        .short_horizon_subset_primary_step0_pair_plus_one_unselected_count +=
        pair_plus_one_unselected_count;

    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_pair_bucket_count = pair_bucket_count;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_pair_plus_one_candidate_count =
        pair_plus_one_candidate_count;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count =
        selector_pair_plus_one_selected_count;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_selector_contested_pair_selected_count =
        selector_contested_pair_selected_count;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_step0_pair_plus_one_unselected_count =
        pair_plus_one_unselected_count;
}

int count_short_horizon_subset_primary_executor_pair_plus_one_expanded(
    const std::vector<std::vector<LocalClusterAgent>>& clusters,
    const std::unordered_set<int>& dependency_target_agent_ids)
{
    int expanded_count = 0;
    for (const auto& cluster : clusters)
    {
        int dependency_target_count = 0;
        int extra_agent_count = 0;
        for (const LocalClusterAgent& agent : cluster)
        {
            if (dependency_target_agent_ids.find(agent.agent_id) != dependency_target_agent_ids.end())
                dependency_target_count += 1;
            else
                extra_agent_count += 1;
        }
        if (dependency_target_count == 2 && extra_agent_count > 0)
            expanded_count += 1;
    }
    return expanded_count;
}

std::vector<std::vector<int>> collect_short_horizon_subset_primary_executor_pair_plus_one_clusters(
    const std::vector<std::vector<LocalClusterAgent>>& clusters,
    const std::unordered_set<int>& dependency_target_agent_ids)
{
    std::vector<std::vector<int>> expanded_clusters;
    for (const auto& cluster : clusters)
    {
        int dependency_target_count = 0;
        int extra_agent_count = 0;
        std::vector<int> cluster_agent_ids;
        cluster_agent_ids.reserve(cluster.size());
        for (const LocalClusterAgent& agent : cluster)
        {
            cluster_agent_ids.push_back(agent.agent_id);
            if (dependency_target_agent_ids.find(agent.agent_id) != dependency_target_agent_ids.end())
                dependency_target_count += 1;
            else
                extra_agent_count += 1;
        }
        if (dependency_target_count == 2 && extra_agent_count > 0)
        {
            std::sort(cluster_agent_ids.begin(), cluster_agent_ids.end());
            expanded_clusters.push_back(std::move(cluster_agent_ids));
        }
    }
    return expanded_clusters;
}

void emit_short_horizon_subset_primary_trace(
    const SharedEnvironment& env,
    const ShortHorizonSubsetContext& context,
    const CitySubsetPrimarySelection& selection,
    const std::vector<std::vector<int>>& executor_pair_plus_one_clusters,
    bool force_trace = false,
    const std::string& trigger = "auto")
{
    const ShortHorizonSubsetPrimaryTraceConfig trace_config =
        short_horizon_subset_primary_trace_config();
    const ShortHorizonSubsetPrimaryTraceConfig break_config =
        short_horizon_subset_primary_break_config();
    const bool selector_or_executor_hit =
        !context.step0_city_pair_plus_one_candidate_agent_ids.empty() ||
        !selection.selector_pair_plus_one_cluster_agent_ids.empty() ||
        !selection.selector_contested_pair_cluster_agent_ids.empty() ||
        !executor_pair_plus_one_clusters.empty();
    const bool forced_trace =
        short_horizon_subset_primary_trace_config_matches(
            trace_config, env.curr_timestep, current_planner_cycle()) ||
        short_horizon_subset_primary_trace_config_matches(
            break_config, env.curr_timestep, current_planner_cycle());
    if (!(selector_or_executor_hit || forced_trace || force_trace))
        return;

    std::cout << "[LORR_SHORT_HORIZON_SUBSET_PRIMARY_TRACE]"
              << " trigger=" << trigger
              << " timestep=" << env.curr_timestep
              << " planner_cycle=" << current_planner_cycle()
              << " frontier_size=" << context.frontier_size
              << " pair_buckets="
              << format_nested_int_vectors(context.step0_city_pair_bucket_agent_ids)
              << " pair_plus_one_candidates="
              << format_nested_int_vectors(context.step0_city_pair_plus_one_candidate_agent_ids)
              << " selector_dependency_targets="
              << format_int_set(selection.dependency_target_agent_ids)
              << " selector_repair_agents="
              << format_int_set(selection.repair_agent_ids)
              << " selector_pair_plus_one_clusters="
              << format_nested_int_vectors(selection.selector_pair_plus_one_cluster_agent_ids)
              << " selector_contested_pair_clusters="
              << format_nested_int_vectors(selection.selector_contested_pair_cluster_agent_ids)
              << " executor_pair_plus_one_clusters="
              << format_nested_int_vectors(executor_pair_plus_one_clusters)
              << std::endl;

    if (short_horizon_subset_primary_trace_config_matches(
            break_config, env.curr_timestep, current_planner_cycle()))
    {
        throw std::runtime_error(
            "short_horizon_subset_primary_breakpoint timestep=" +
            std::to_string(env.curr_timestep) +
            " planner_cycle=" + std::to_string(current_planner_cycle()));
    }
}

void copy_city_strict_builder_bridge_to_proposal(
    ExternalPlannerProposal& proposal,
    const ExternalFacadeBuildResult& build_result,
    bool build_succeeded,
    const CitySubsetPrimarySelection& selector_preview,
    const std::string& selector_skip_reason)
{
    proposal.city_strict_builder_build_succeeded = build_succeeded;
    proposal.city_strict_builder_subset_context_ready =
        build_result.subset_context.step0_ready;
    proposal.city_strict_builder_frontier_size = build_result.subset_context.frontier_size;
    proposal.city_strict_builder_focus_agents =
        build_result.subset_context.step0_local_focus_summary.focus_agents;
    proposal.city_strict_builder_near_goal_agents =
        build_result.subset_context.step0_local_focus_summary.near_goal_agents;
    proposal.city_strict_builder_contested_agents =
        build_result.subset_context.step0_local_focus_summary.contested_agents;
    proposal.city_strict_builder_cluster_count =
        build_result.subset_context.step0_local_focus_summary.cluster_count;
    proposal.city_strict_builder_max_cluster_size =
        build_result.subset_context.step0_local_focus_summary.max_cluster_size;
    proposal.city_strict_builder_size2_near_goal_cluster_count =
        build_result.subset_context.step0_local_focus_summary
            .size2_near_goal_cluster_count;
    proposal.city_strict_builder_size2_contested_cluster_count =
        build_result.subset_context.step0_local_focus_summary
            .size2_contested_cluster_count;
    proposal.city_strict_builder_step0_focus_agents =
        build_result.subset_context.step0_focus_stats.focus_agents;
    proposal.city_strict_builder_step0_unresolved_forward_agents =
        build_result.subset_context.step0_focus_stats.unresolved_forward_agents;
    proposal.city_strict_builder_step0_contested_forward_agents =
        build_result.subset_context.step0_focus_stats.contested_forward_agents;
    proposal.city_strict_builder_step0_terminal_wait_agents =
        build_result.subset_context.step0_focus_stats.terminal_wait_agents;
    proposal.city_strict_builder_pair_bucket_count =
        build_result.subset_context.step0_city_pair_bucket_count;
    proposal.city_strict_builder_pair_plus_one_candidate_count =
        build_result.subset_context.step0_city_pair_plus_one_candidate_count;
    proposal.city_strict_builder_cluster_size_histogram =
        build_result.subset_context.step0_local_focus_summary.cluster_size_histogram;
    proposal.city_strict_builder_pair_bucket_agent_ids =
        build_result.subset_context.step0_city_pair_bucket_agent_ids;
    proposal.city_strict_builder_pair_plus_one_candidate_agent_ids =
        build_result.subset_context.step0_city_pair_plus_one_candidate_agent_ids;
    proposal.city_strict_selector_candidate_cluster_agent_ids =
        build_result.subset_context.step0_selector_candidate_cluster_agent_ids;
    proposal.city_strict_selector_candidate_near_goal_counts =
        build_result.subset_context.step0_selector_candidate_near_goal_counts;
    proposal.city_strict_selector_candidate_contested_counts =
        build_result.subset_context.step0_selector_candidate_contested_counts;
    proposal.city_strict_selector_candidate_match_types =
        build_result.subset_context.step0_selector_candidate_match_types;
    proposal.city_strict_builder_rejection_reason =
        build_result.proposal.rejection_reason.empty()
            ? "n/a"
            : build_result.proposal.rejection_reason;
    proposal.city_strict_selector_skip_reason = selector_skip_reason;
    proposal.city_strict_selector_dependency_target_count =
        static_cast<int>(selector_preview.dependency_target_agent_ids.size());
    proposal.city_strict_selector_repair_agent_count =
        static_cast<int>(selector_preview.repair_agent_ids.size());
    proposal.city_strict_selector_pair_plus_one_selected_count =
        static_cast<int>(
            selector_preview.selector_pair_plus_one_cluster_agent_ids.size());
    proposal.city_strict_selector_contested_pair_selected_count =
        static_cast<int>(
            selector_preview.selector_contested_pair_cluster_agent_ids.size());
    proposal.city_strict_selector_contested_pair_cluster_agent_ids =
        selector_preview.selector_contested_pair_cluster_agent_ids;
}

void emit_city_strict_builder_bridge_trace(
    const SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result,
    bool build_succeeded,
    const CitySubsetPrimarySelection& selector_preview,
    const std::string& selector_skip_reason)
{
    const ShortHorizonSubsetContext& context = build_result.subset_context;
    const LocalFocusClusterSummary& local_summary = context.step0_local_focus_summary;
    const WindowedSubsetFocusStats& focus_stats = context.step0_focus_stats;
    std::cout << "[LORR_CITY_STRICT_BRIDGE_TRACE]"
              << " phase=disabled_build"
              << " timestep=" << env.curr_timestep
              << " planner_cycle=" << current_planner_cycle()
              << " build_succeeded=" << (build_succeeded ? 1 : 0)
              << " builder_rejection_reason="
              << (build_result.proposal.rejection_reason.empty()
                      ? "n/a"
                      : build_result.proposal.rejection_reason)
              << " builder_subset_context_ready=" << (context.step0_ready ? 1 : 0)
              << " builder_frontier_size=" << context.frontier_size
              << " builder_focus_agents=" << local_summary.focus_agents
              << " builder_near_goal_agents=" << local_summary.near_goal_agents
              << " builder_contested_agents=" << local_summary.contested_agents
              << " builder_cluster_count=" << local_summary.cluster_count
              << " builder_max_cluster_size=" << local_summary.max_cluster_size
              << " builder_cluster_size_histogram="
              << format_int_vector(local_summary.cluster_size_histogram)
              << " builder_size2_near_goal_cluster_count="
              << local_summary.size2_near_goal_cluster_count
              << " builder_size2_contested_cluster_count="
              << local_summary.size2_contested_cluster_count
              << " builder_step0_focus_agents=" << focus_stats.focus_agents
              << " builder_step0_unresolved_forward_agents="
              << focus_stats.unresolved_forward_agents
              << " builder_step0_contested_forward_agents="
              << focus_stats.contested_forward_agents
              << " builder_step0_terminal_wait_agents="
              << focus_stats.terminal_wait_agents
              << " builder_pair_bucket_count="
              << context.step0_city_pair_bucket_count
              << " builder_pair_plus_one_candidate_count="
              << context.step0_city_pair_plus_one_candidate_count
              << " selector_skip_reason=" << selector_skip_reason
              << " selector_dependency_target_count="
              << selector_preview.dependency_target_agent_ids.size()
              << " selector_repair_agent_count="
              << selector_preview.repair_agent_ids.size()
              << " selector_pair_plus_one_selected_count="
              << selector_preview.selector_pair_plus_one_cluster_agent_ids.size()
              << " selector_contested_pair_selected_count="
              << selector_preview.selector_contested_pair_cluster_agent_ids.size()
              << " selector_contested_pair_clusters="
              << format_nested_int_vectors(
                     selector_preview.selector_contested_pair_cluster_agent_ids)
              << " selector_candidate_clusters="
              << format_nested_int_vectors(
                     context.step0_selector_candidate_cluster_agent_ids)
              << " selector_candidate_near_goal_counts="
              << format_int_vector(
                     context.step0_selector_candidate_near_goal_counts)
              << " selector_candidate_contested_counts="
              << format_int_vector(
                     context.step0_selector_candidate_contested_counts)
              << " selector_candidate_match_types="
              << format_selector_candidate_match_types(
                     context.step0_selector_candidate_match_types)
              << " builder_pair_buckets="
              << format_nested_int_vectors(context.step0_city_pair_bucket_agent_ids)
              << " builder_pair_plus_one_candidates="
              << format_nested_int_vectors(
                     context.step0_city_pair_plus_one_candidate_agent_ids)
              << std::endl;
}

void emit_city_strict_local_cluster_bridge_trace(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& rejected_proposal,
    const LocalFocusClusterSummary& local_summary,
    const CityStep0PairCandidateSummary& local_pair_summary,
    const ExternalPlannerProposal& local_cluster_proposal)
{
    if (local_cluster_proposal.policy_name !=
            "city_strict_short_horizon_local_cluster" ||
        !local_cluster_proposal.success ||
        !local_cluster_proposal.rejection_reason.empty())
    {
        return;
    }

    const bool builder_pair_empty =
        rejected_proposal.city_strict_builder_pair_bucket_count == 0;
    const bool local_pair_nonempty = local_pair_summary.pair_bucket_count > 0;
    std::cout << "[LORR_CITY_STRICT_BRIDGE_TRACE]"
              << " phase=local_cluster_accepted"
              << " timestep=" << env.curr_timestep
              << " planner_cycle=" << current_planner_cycle()
              << " builder_build_succeeded="
              << (rejected_proposal.city_strict_builder_build_succeeded ? 1 : 0)
              << " builder_rejection_reason="
              << rejected_proposal.city_strict_builder_rejection_reason
              << " builder_subset_context_ready="
              << (rejected_proposal.city_strict_builder_subset_context_ready ? 1 : 0)
              << " builder_frontier_size="
              << rejected_proposal.city_strict_builder_frontier_size
              << " builder_focus_agents="
              << rejected_proposal.city_strict_builder_focus_agents
              << " builder_near_goal_agents="
              << rejected_proposal.city_strict_builder_near_goal_agents
              << " builder_contested_agents="
              << rejected_proposal.city_strict_builder_contested_agents
              << " builder_cluster_count="
              << rejected_proposal.city_strict_builder_cluster_count
              << " builder_max_cluster_size="
              << rejected_proposal.city_strict_builder_max_cluster_size
              << " builder_cluster_size_histogram="
              << format_int_vector(
                     rejected_proposal.city_strict_builder_cluster_size_histogram)
              << " builder_size2_near_goal_cluster_count="
              << rejected_proposal
                     .city_strict_builder_size2_near_goal_cluster_count
              << " builder_size2_contested_cluster_count="
              << rejected_proposal
                     .city_strict_builder_size2_contested_cluster_count
              << " builder_step0_focus_agents="
              << rejected_proposal.city_strict_builder_step0_focus_agents
              << " builder_step0_unresolved_forward_agents="
              << rejected_proposal
                     .city_strict_builder_step0_unresolved_forward_agents
              << " builder_step0_contested_forward_agents="
              << rejected_proposal
                     .city_strict_builder_step0_contested_forward_agents
              << " builder_step0_terminal_wait_agents="
              << rejected_proposal
                     .city_strict_builder_step0_terminal_wait_agents
              << " builder_pair_bucket_count="
              << rejected_proposal.city_strict_builder_pair_bucket_count
              << " builder_pair_plus_one_candidate_count="
              << rejected_proposal.city_strict_builder_pair_plus_one_candidate_count
              << " selector_skip_reason="
              << rejected_proposal.city_strict_selector_skip_reason
              << " selector_dependency_target_count="
              << rejected_proposal.city_strict_selector_dependency_target_count
              << " selector_repair_agent_count="
              << rejected_proposal.city_strict_selector_repair_agent_count
              << " selector_pair_plus_one_selected_count="
              << rejected_proposal
                     .city_strict_selector_pair_plus_one_selected_count
              << " selector_contested_pair_selected_count="
              << rejected_proposal
                     .city_strict_selector_contested_pair_selected_count
              << " selector_contested_pair_clusters="
              << format_nested_int_vectors(
                     rejected_proposal
                         .city_strict_selector_contested_pair_cluster_agent_ids)
              << " selector_candidate_clusters="
              << format_nested_int_vectors(
                     rejected_proposal
                         .city_strict_selector_candidate_cluster_agent_ids)
              << " selector_candidate_near_goal_counts="
              << format_int_vector(
                     rejected_proposal
                         .city_strict_selector_candidate_near_goal_counts)
              << " selector_candidate_contested_counts="
              << format_int_vector(
                     rejected_proposal
                         .city_strict_selector_candidate_contested_counts)
              << " selector_candidate_match_types="
              << format_selector_candidate_match_types(
                     rejected_proposal
                         .city_strict_selector_candidate_match_types)
              << " builder_pair_empty=" << (builder_pair_empty ? 1 : 0)
              << " builder_pair_buckets="
              << format_nested_int_vectors(
                     rejected_proposal.city_strict_builder_pair_bucket_agent_ids)
              << " builder_pair_plus_one_candidates="
              << format_nested_int_vectors(
                     rejected_proposal
                         .city_strict_builder_pair_plus_one_candidate_agent_ids)
              << " local_profile=" << local_cluster_proposal.policy_name
              << " local_focus_agents=" << local_summary.focus_agents
              << " local_near_goal_agents=" << local_summary.near_goal_agents
              << " local_contested_agents=" << local_summary.contested_agents
              << " local_cluster_count=" << local_summary.cluster_count
              << " local_max_cluster_size=" << local_summary.max_cluster_size
              << " local_size2_near_goal_cluster_count="
              << local_summary.size2_near_goal_cluster_count
              << " local_size2_contested_cluster_count="
              << local_summary.size2_contested_cluster_count
              << " local_pair_bucket_count="
              << local_pair_summary.pair_bucket_count
              << " local_pair_plus_one_candidate_count="
              << local_pair_summary.pair_plus_one_candidate_count
              << " local_pair_nonempty=" << (local_pair_nonempty ? 1 : 0)
              << " builder_empty_local_nonempty="
              << ((builder_pair_empty && local_pair_nonempty) ? 1 : 0)
              << " local_pair_buckets="
              << format_nested_int_vectors(local_pair_summary.pair_bucket_agent_ids)
              << " local_pair_plus_one_candidates="
              << format_nested_int_vectors(
                     local_pair_summary.pair_plus_one_candidate_agent_ids)
              << std::endl;
}

void emit_city_strict_local_cluster_pair_trace(
    const SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    int frontier_size,
    const LocalFocusClusterSummary& local_summary,
    const CityStep0PairCandidateSummary& pair_summary,
    const ExternalPlannerProposal& proposal)
{
    if (policy.name != "city_strict" ||
        proposal.policy_name != "city_strict_short_horizon_local_cluster" ||
        !proposal.success || !proposal.rejection_reason.empty())
    {
        return;
    }

    std::cout << "[LORR_LOCAL_CLUSTER_PAIR_TRACE]"
              << " trigger=accepted"
              << " timestep=" << env.curr_timestep
              << " planner_cycle=" << current_planner_cycle()
              << " profile=" << proposal.policy_name
              << " frontier_size=" << frontier_size
              << " focus_agents=" << local_summary.focus_agents
              << " near_goal_agents=" << local_summary.near_goal_agents
              << " contested_agents=" << local_summary.contested_agents
              << " cluster_count=" << local_summary.cluster_count
              << " max_cluster_size=" << local_summary.max_cluster_size
              << " cluster_size_histogram="
              << format_int_vector(local_summary.cluster_size_histogram)
              << " size2_near_goal_cluster_count="
              << local_summary.size2_near_goal_cluster_count
              << " size2_contested_cluster_count="
              << local_summary.size2_contested_cluster_count
              << " requested_fw=" << proposal.requested_forward
              << " accepted_fw=" << proposal.accepted_forward
              << " blocked_fw=" << proposal.blocked_forward
              << " actionful_slots=" << proposal.actionful_slots
              << " pair_bucket_count=" << pair_summary.pair_bucket_count
              << " pair_plus_one_candidate_count="
              << pair_summary.pair_plus_one_candidate_count
              << " pair_buckets="
              << format_nested_int_vectors(pair_summary.pair_bucket_agent_ids)
              << " pair_plus_one_candidates="
              << format_nested_int_vectors(pair_summary.pair_plus_one_candidate_agent_ids)
              << std::endl;
}

void record_short_horizon_subset_primary_executor_diagnostics(
    int executor_pair_plus_one_expanded_count)
{
    external_planner_diagnostics_accumulator
        .short_horizon_subset_primary_executor_pair_plus_one_expanded_count +=
        executor_pair_plus_one_expanded_count;
    external_planner_diagnostics_accumulator
        .last_short_horizon_subset_primary_executor_pair_plus_one_expanded_count =
        executor_pair_plus_one_expanded_count;
}

std::pair<int, int> count_short_horizon_subset_primary_deltas(
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& proposal,
    const std::unordered_set<int>& selected_agent_ids,
    int horizon)
{
    int changed_agents = 0;
    int changed_slots = 0;
    for (int agent_id : selected_agent_ids)
    {
        bool agent_changed = false;
        for (int step = 0; step < horizon; ++step)
        {
            if (base_window_action_for_step(base_proposal, agent_id, step) !=
                base_window_action_for_step(proposal, agent_id, step))
            {
                agent_changed = true;
                changed_slots += 1;
            }
        }
        if (agent_changed)
            changed_agents += 1;
    }
    return {changed_agents, changed_slots};
}

bool city_subset_blocker_neighbor_connected(
    const LocalClusterAgent& selected_agent,
    const LocalClusterAgent& candidate,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env)
{
    if (cluster_agents_connected(selected_agent, candidate, simulated_states))
        return true;

    const State& selected_state = simulated_states[selected_agent.agent_id];
    const State& candidate_state = simulated_states[candidate.agent_id];
    return locations_adjacent(env, candidate_state.location, selected_state.location) ||
           locations_adjacent(env, candidate_state.location, selected_agent.next_location) ||
           locations_adjacent(env, candidate.next_location, selected_state.location) ||
           locations_adjacent(env, candidate.next_location, selected_agent.next_location);
}

int choose_city_subset_blocker_escape_goal(
    int blocker_location,
    const std::vector<LocalClusterAgent>& selected_focus_agents,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env)
{
    int best_location = blocker_location;
    int best_score = INT_MIN;
    for (int candidate_location : adjacent_locations(env, blocker_location))
    {
        int score = 0;
        for (const LocalClusterAgent& selected_agent : selected_focus_agents)
        {
            const State& selected_state = simulated_states[selected_agent.agent_id];
            if (candidate_location == selected_state.location)
                score -= 1000;
            if (candidate_location == selected_agent.next_location)
                score -= 1000;
            if (!locations_adjacent(env, candidate_location, selected_state.location))
                score += 60;
            if (!locations_adjacent(env, candidate_location, selected_agent.next_location))
                score += 80;
        }
        if (score > best_score)
        {
            best_score = score;
            best_location = candidate_location;
        }
    }
    return best_location;
}

std::unordered_set<int> collect_city_subset_blocker_candidate_locations(
    const std::vector<LocalClusterAgent>& selected_focus_agents,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env)
{
    std::unordered_set<int> candidate_locations;
    for (const LocalClusterAgent& selected_agent : selected_focus_agents)
    {
        if (selected_agent.agent_id < 0 ||
            selected_agent.agent_id >= static_cast<int>(simulated_states.size()))
        {
            continue;
        }

        const int current_location =
            simulated_states[selected_agent.agent_id].location;
        auto add_location_with_neighbors = [&](int location) {
            if (location < 0 || location >= static_cast<int>(env.map.size()))
                return;
            candidate_locations.insert(location);
            for (int neighbor : adjacent_locations(env, location))
                candidate_locations.insert(neighbor);
        };

        add_location_with_neighbors(current_location);
        add_location_with_neighbors(selected_agent.next_location);
    }
    return candidate_locations;
}

std::vector<std::vector<LocalClusterAgent>> build_selected_local_clusters(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_set<int>& selected_agent_ids,
    const std::unordered_set<int>& dependency_target_agent_ids,
    int step,
    const ExternalPlannerProposal& base_proposal,
    std::unordered_set<int>* expanded_agent_ids)
{
    std::vector<LocalClusterAgent> selected_focus_agents;
    std::vector<LocalClusterAgent> blocker_candidates;
    std::unordered_set<int> frontier_agent_ids;
    selected_focus_agents.reserve(selected_agent_ids.size());
    blocker_candidates.reserve(frontier.size());
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        frontier_agent_ids.insert(candidate.agent_id);
        Action base_action = base_window_action_for_step(base_proposal, candidate.agent_id, step);
        if (base_action == Action::W &&
            !try_resolve_action_for_next_location(
                simulated_states[candidate.agent_id], candidate.next_location, env, base_action))
        {
            base_action = Action::W;
        }
        LocalClusterAgent agent;
        agent.agent_id = candidate.agent_id;
        agent.goal_location = candidate.goal_location;
        agent.lower_bound = candidate.lower_bound;
        agent.next_location = candidate.next_location;
        agent.next_conflict = candidate.next_conflict;
        agent.base_action = base_action;
        Action guided_action = Action::W;
        agent.requested_forward =
            try_resolve_action_for_next_location(
                simulated_states[candidate.agent_id], candidate.next_location, env, guided_action) &&
            guided_action == Action::FW;
        if (selected_agent_ids.find(candidate.agent_id) != selected_agent_ids.end())
        {
            agent.dependency_target =
                dependency_target_agent_ids.find(candidate.agent_id) !=
                dependency_target_agent_ids.end();
            selected_focus_agents.push_back(agent);
        }
        else
            blocker_candidates.push_back(agent);
    }

    const std::unordered_set<int> blocker_candidate_locations =
        collect_city_subset_blocker_candidate_locations(
            selected_focus_agents, simulated_states, env);
    for (int agent_id = 0;
         agent_id < env.num_of_agents &&
         agent_id < static_cast<int>(simulated_states.size());
         ++agent_id)
    {
        if (selected_agent_ids.find(agent_id) != selected_agent_ids.end())
            continue;
        if (frontier_agent_ids.find(agent_id) != frontier_agent_ids.end())
            continue;

        const State& state = simulated_states[agent_id];
        if (blocker_candidate_locations.find(state.location) ==
            blocker_candidate_locations.end())
        {
            continue;
        }

        LocalClusterAgent blocker;
        blocker.agent_id = agent_id;
        blocker.goal_location = state.location;
        blocker.lower_bound = 0;
        blocker.next_location = state.location;
        blocker.next_conflict = 0;
        blocker.base_action = Action::W;

        bool connected = false;
        for (const LocalClusterAgent& selected_agent : selected_focus_agents)
        {
            if (city_subset_blocker_neighbor_connected(
                    selected_agent, blocker, simulated_states, env))
            {
                connected = true;
                break;
            }
        }
        if (!connected)
            continue;

        blocker.goal_location = choose_city_subset_blocker_escape_goal(
            state.location, selected_focus_agents, simulated_states, env);
        blocker.lower_bound = blocker.goal_location == state.location ? 0 : 1;
        blocker_candidates.push_back(blocker);
    }

    std::vector<std::vector<LocalClusterAgent>> clusters;
    std::vector<char> visited(selected_focus_agents.size(), 0);
    for (std::size_t i = 0; i < selected_focus_agents.size(); ++i)
    {
        if (visited[i])
            continue;
        visited[i] = 1;
        std::vector<LocalClusterAgent> cluster;
        std::queue<std::size_t> queue;
        queue.push(i);
        while (!queue.empty())
        {
            const std::size_t current = queue.front();
            queue.pop();
            cluster.push_back(selected_focus_agents[current]);
            for (std::size_t j = 0; j < selected_focus_agents.size(); ++j)
            {
                if (visited[j])
                    continue;
                if (!cluster_agents_connected(
                        selected_focus_agents[current], selected_focus_agents[j], simulated_states))
                {
                    continue;
                }
                visited[j] = 1;
                queue.push(j);
            }
        }
        clusters.push_back(std::move(cluster));
    }

    const std::size_t max_extra_agents =
        std::min<std::size_t>(8, std::max<std::size_t>(2, selected_focus_agents.size()));
    std::size_t assigned_extra_agents = 0;
    std::sort(
        blocker_candidates.begin(),
        blocker_candidates.end(),
        [](const LocalClusterAgent& lhs, const LocalClusterAgent& rhs) {
            if (lhs.next_conflict != rhs.next_conflict)
                return lhs.next_conflict > rhs.next_conflict;
            if (lhs.lower_bound != rhs.lower_bound)
                return lhs.lower_bound < rhs.lower_bound;
            return lhs.agent_id < rhs.agent_id;
        });
    for (const LocalClusterAgent& raw_candidate : blocker_candidates)
    {
        if (assigned_extra_agents >= max_extra_agents)
            break;

        int best_cluster_index = -1;
        int best_connection_score = INT_MIN;
        for (std::size_t cluster_index = 0; cluster_index < clusters.size(); ++cluster_index)
        {
            if (clusters[cluster_index].size() >= 4)
                continue;

            int connection_score = 0;
            bool connected = false;
            for (const LocalClusterAgent& member : clusters[cluster_index])
            {
                if (city_subset_blocker_neighbor_connected(
                        member, raw_candidate, simulated_states, env))
                {
                    connected = true;
                    connection_score += 1;
                    if (member.next_location == raw_candidate.next_location)
                        connection_score += 4;
                    if (member.next_location == simulated_states[raw_candidate.agent_id].location ||
                        raw_candidate.next_location == simulated_states[member.agent_id].location)
                    {
                        connection_score += 6;
                    }
                }
            }
            if (!connected)
                continue;
            if (connection_score > best_connection_score)
            {
                best_connection_score = connection_score;
                best_cluster_index = static_cast<int>(cluster_index);
            }
        }
        if (best_cluster_index < 0)
            continue;

        LocalClusterAgent candidate = raw_candidate;
        const State& candidate_state = simulated_states[candidate.agent_id];
        candidate.goal_location = choose_city_subset_blocker_escape_goal(
            candidate_state.location, clusters[best_cluster_index], simulated_states, env);
        candidate.lower_bound = CombinedTrackGuidance::shortest_path_cost(
            env, candidate_state.location, candidate.goal_location);
        if (candidate.lower_bound >= INT_MAX / 8)
            candidate.lower_bound = candidate.goal_location == candidate_state.location ? 0 : 1;
        candidate.base_action = Action::W;
        candidate.yield_priority = true;
        clusters[best_cluster_index].push_back(candidate);
        assigned_extra_agents += 1;
    }

    if (expanded_agent_ids != nullptr)
    {
        expanded_agent_ids->clear();
        for (const auto& cluster : clusters)
        {
            for (const LocalClusterAgent& agent : cluster)
                expanded_agent_ids->insert(agent.agent_id);
        }
    }

    std::sort(clusters.begin(), clusters.end(), [](const auto& lhs, const auto& rhs) {
        const int lhs_conflict = std::accumulate(
            lhs.begin(), lhs.end(), 0, [](int sum, const LocalClusterAgent& agent) {
                return sum + agent.next_conflict;
            });
        const int rhs_conflict = std::accumulate(
            rhs.begin(), rhs.end(), 0, [](int sum, const LocalClusterAgent& agent) {
                return sum + agent.next_conflict;
            });
        if (lhs_conflict != rhs_conflict)
            return lhs_conflict > rhs_conflict;
        return lhs.size() > rhs.size();
    });
    return clusters;
}

#include "combined_track_planner_epibt_macro_repair.cpp"

#include "combined_track_planner_huge_instance_route.cpp"

#include "combined_track_planner_huge_instance_pipeline.cpp"

bool iron_default_fallback_guided_final_leg_progress_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_ENABLE",
        env_flag_enabled(
            "LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_ENABLE",
            false));
}

int iron_default_fallback_guided_final_leg_progress_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_default_fallback_guided_final_leg_progress_budget(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_BUDGET",
        value);
    return std::max(0, std::min(1024, value));
}

int iron_default_fallback_guided_final_leg_progress_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_default_fallback_guided_final_leg_progress_max_candidates(
    const SharedEnvironment& env)
{
    int value = 128;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_default_fallback_guided_final_leg_progress_max_ms(
    const SharedEnvironment& env)
{
    int value = 8;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_MAX_MS",
        value);
    return std::max(0, std::min(100, value));
}

bool iron_default_fallback_guided_final_leg_progress_cache_only(
    const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_CACHE_ONLY",
        env_flag_enabled(
            "LORR_IRON_DEFAULT_FALLBACK_GUIDED_FINAL_LEG_PROGRESS_CACHE_ONLY",
            true));
}

int apply_iron_default_fallback_guided_final_leg_progress(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_default_fallback_guided_final_leg_progress_enabled(env))
        return 0;
    if (!CombinedTrackGuidance::available())
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_default_fallback_guided_final_leg_progress_guidance_unavailable");
        return 0;
    }

    const int start_timestep =
        iron_default_fallback_guided_final_leg_progress_start_timestep(env);
    if (observed_timestep(env) < start_timestep)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_default_fallback_guided_final_leg_progress_start_gate_skipped");
        return 0;
    }

    const int budget =
        iron_default_fallback_guided_final_leg_progress_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;
    const int max_candidates =
        iron_default_fallback_guided_final_leg_progress_max_candidates(env);
    if (max_candidates <= 0)
        return 0;
    const int max_ms =
        iron_default_fallback_guided_final_leg_progress_max_ms(env);
    const bool cache_only =
        iron_default_fallback_guided_final_leg_progress_cache_only(env);
    const auto started_at = std::chrono::steady_clock::now();

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    std::unordered_set<int> current_occupied;
    current_occupied.reserve(env.curr_states.size() * 2 + 1);
    std::unordered_map<int, int> planned_next_counts;
    planned_next_counts.reserve(env.curr_states.size() * 2 + 1);
    std::unordered_set<std::uint64_t> planned_edges;
    planned_edges.reserve(env.curr_states.size() * 2 + 1);
    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        current_occupied.insert(state.location);
        const Action action =
            actions[agent_id].empty() ? Action::W : actions[agent_id][0];
        const State next_state = rollout_next_state_simple(state, action, env);
        planned_next_counts[next_state.location] += 1;
        if (next_state.location != state.location)
            planned_edges.insert(edge_key(state.location, next_state.location));
    }

    const int min_distance =
        iron_default_fallback_guided_final_leg_progress_min_distance(env);
    int candidates = 0;
    int no_guided_step = 0;
    int no_guidance_progress = 0;
    int rejected_current_occupied = 0;
    int rejected_planned_next = 0;
    int rejected_reverse_edge = 0;
    int time_gate_hit = 0;
    int repaired_forward = 0;
    int repaired_turn = 0;
    int repaired = 0;
    for (int agent_id = 0;
         agent_id < agent_count &&
         repaired < budget &&
         candidates < max_candidates;
         ++agent_id)
    {
        if (actions[agent_id].empty() || actions[agent_id][0] != Action::W)
            continue;

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;

        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
            continue;

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int manhattan_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (manhattan_distance < min_distance)
            continue;

        candidates += 1;
        if (max_ms > 0 && (candidates % 8) == 1)
        {
            const auto elapsed_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - started_at)
                    .count();
            if (elapsed_ms >= max_ms)
            {
                time_gate_hit = 1;
                break;
            }
        }
        LargeInstancePreferredStep guided;
        if (cache_only)
        {
            const std::uint64_t key =
                large_instance_opened_wait_guided_step_key(
                    state.location,
                    state.orientation,
                    target_location);
            const auto cached =
                large_instance_opened_wait_guided_next_location_cache.find(key);
            if (cached !=
                large_instance_opened_wait_guided_next_location_cache.end())
            {
                Action cached_action = Action::W;
                if (cached->second >= 0 &&
                    try_resolve_action_for_next_location(
                        state,
                        cached->second,
                        env,
                        cached_action) &&
                    cached_action != Action::W)
                {
                    guided.action = cached_action;
                    guided.target_location = cached->second;
                    guided.has_target = true;
                }
            }
        }
        else
        {
            guided =
                choose_large_instance_guided_step(
                    state,
                    target_location,
                    env,
                    true);
        }
        if (!guided.has_target || guided.action == Action::W)
        {
            no_guided_step += 1;
            continue;
        }

        const int guided_manhattan_distance =
            large_instance_manhattan_distance(
                env,
                guided.target_location,
                target_location);
        if (guided_manhattan_distance >= manhattan_distance)
        {
            no_guidance_progress += 1;
            continue;
        }

        if (guided.action == Action::FW)
        {
            const State guided_state =
                rollout_next_state_simple(state, guided.action, env);
            if (guided_state.location == state.location ||
                guided_state.location != guided.target_location)
            {
                no_guided_step += 1;
                continue;
            }
            if (current_occupied.find(guided_state.location) !=
                current_occupied.end())
            {
                rejected_current_occupied += 1;
                continue;
            }
            const auto next_count_it =
                planned_next_counts.find(guided_state.location);
            if (next_count_it != planned_next_counts.end() &&
                next_count_it->second > 0)
            {
                rejected_planned_next += 1;
                continue;
            }
            if (planned_edges.find(
                    edge_key(guided_state.location, state.location)) !=
                planned_edges.end())
            {
                rejected_reverse_edge += 1;
                continue;
            }

            actions[agent_id][0] = guided.action;
            planned_next_counts[state.location] -= 1;
            planned_next_counts[guided_state.location] += 1;
            planned_edges.insert(edge_key(state.location, guided_state.location));
            repaired_forward += 1;
            repaired += 1;
            continue;
        }

        actions[agent_id][0] = guided.action;
        repaired_turn += 1;
        repaired += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_no_guided_step",
        no_guided_step);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_no_guidance_progress",
        no_guidance_progress);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_rejected_current_occupied",
        rejected_current_occupied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_rejected_planned_next",
        rejected_planned_next);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_rejected_reverse_edge",
        rejected_reverse_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_time_gate_hit",
        time_gate_hit);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_forward_applied",
        repaired_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_turn_applied",
        repaired_turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_guided_final_leg_progress_applied",
        repaired);
    return repaired;
}

bool iron_post_window_final_leg_lane_intent_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_LANE_INTENT_ENABLE",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_INTENT_ENABLE",
            false));
}

int iron_post_window_final_leg_lane_intent_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_INTENT_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_final_leg_lane_intent_budget(
    const SharedEnvironment& env)
{
    int value = 128;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_INTENT_BUDGET",
        value);
    return std::max(0, std::min(1024, value));
}

int iron_post_window_final_leg_lane_intent_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_INTENT_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_final_leg_lane_intent_min_stable_ticks(
    const SharedEnvironment& env)
{
    int value = 1;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_INTENT_MIN_STABLE_TICKS",
        value);
    return std::max(0, std::min(128, value));
}

int iron_post_window_final_leg_lane_intent_max_candidates(
    const SharedEnvironment& env)
{
    int value = 512;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_INTENT_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(10000, value));
}

int iron_post_window_final_leg_lane_intent_prune_after_ticks(
    const SharedEnvironment& env)
{
    int value = 50;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_INTENT_PRUNE_AFTER_TICKS",
        value);
    return std::max(1, std::min(10000, value));
}

bool iron_post_window_final_leg_lane_intent_require_turn_forward_clear(
    const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_LANE_INTENT_REQUIRE_TURN_FORWARD_CLEAR",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_INTENT_REQUIRE_TURN_FORWARD_CLEAR",
            true));
}

int iron_post_window_lane_delta_for_orientation(
    const SharedEnvironment& env,
    int orientation)
{
    if (orientation == 0)
        return 1;
    if (orientation == 1)
        return env.cols;
    if (orientation == 2)
        return -1;
    if (orientation == 3)
        return -env.cols;
    return 0;
}

int iron_post_window_final_leg_desired_orientation(
    const SharedEnvironment& env,
    const State& state,
    int target_location)
{
    if (env.cols <= 0 || state.location < 0 || target_location < 0)
        return -1;
    const int row = state.location / env.cols;
    const int col = state.location % env.cols;
    const int target_row = target_location / env.cols;
    const int target_col = target_location % env.cols;
    const int row_delta = target_row - row;
    const int col_delta = target_col - col;

    std::vector<int> preferred_orientations;
    preferred_orientations.reserve(4);
    const auto push_unique = [&](int orientation) {
        if (orientation < 0)
            return;
        if (std::find(
                preferred_orientations.begin(),
                preferred_orientations.end(),
                orientation) == preferred_orientations.end())
        {
            preferred_orientations.push_back(orientation);
        }
    };

    const int horizontal_orientation =
        col_delta > 0 ? 0 : (col_delta < 0 ? 2 : -1);
    const int vertical_orientation =
        row_delta > 0 ? 1 : (row_delta < 0 ? 3 : -1);
    if (std::abs(col_delta) >= std::abs(row_delta))
    {
        push_unique(horizontal_orientation);
        push_unique(vertical_orientation);
    }
    else
    {
        push_unique(vertical_orientation);
        push_unique(horizontal_orientation);
    }

    if (state.orientation >= 0)
        push_unique(state.orientation);
    push_unique(0);
    push_unique(1);
    push_unique(2);
    push_unique(3);

    const int current_distance =
        large_instance_manhattan_distance(env, state.location, target_location);
    for (int orientation : preferred_orientations)
    {
        const int next_location =
            state.location +
            iron_post_window_lane_delta_for_orientation(env, orientation);
        if (next_location < 0 ||
            next_location >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(state.location, next_location, &env))
        {
            continue;
        }
        const int next_distance =
            large_instance_manhattan_distance(
                env,
                next_location,
                target_location);
        if (next_distance < current_distance)
            return orientation;
    }
    return -1;
}

int apply_iron_post_window_final_leg_lane_intent(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_final_leg_lane_intent_enabled(env))
        return 0;
    if (observed_timestep(env) <
        iron_post_window_final_leg_lane_intent_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_lane_intent_start_gate_skipped");
        return 0;
    }

    const int budget = iron_post_window_final_leg_lane_intent_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    auto& intents = iron_final_leg_lane_intents[&env];
    if (static_cast<int>(intents.size()) < agent_count)
        intents.resize(agent_count);

    std::unordered_set<int> current_occupied;
    current_occupied.reserve(env.curr_states.size() * 2 + 1);
    std::unordered_map<int, int> planned_next_counts;
    planned_next_counts.reserve(env.curr_states.size() * 2 + 1);
    std::unordered_set<std::uint64_t> planned_edges;
    planned_edges.reserve(env.curr_states.size() * 2 + 1);
    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        current_occupied.insert(state.location);
        const Action action =
            actions[agent_id].empty() ? Action::W : actions[agent_id][0];
        const State next_state = rollout_next_state_simple(state, action, env);
        planned_next_counts[next_state.location] += 1;
        if (next_state.location != state.location)
            planned_edges.insert(edge_key(state.location, next_state.location));
    }

    const int now = observed_timestep(env);
    const int min_distance =
        iron_post_window_final_leg_lane_intent_min_distance(env);
    const int min_stable_ticks =
        iron_post_window_final_leg_lane_intent_min_stable_ticks(env);
    const int max_candidates =
        iron_post_window_final_leg_lane_intent_max_candidates(env);
    const int prune_after =
        iron_post_window_final_leg_lane_intent_prune_after_ticks(env);
    const bool require_turn_forward_clear =
        iron_post_window_final_leg_lane_intent_require_turn_forward_clear(env);

    int candidates = 0;
    int stable_candidates = 0;
    int no_orientation = 0;
    int rejected_current_occupied = 0;
    int rejected_planned_next = 0;
    int rejected_reverse_edge = 0;
    int rejected_turn_forward_blocked = 0;
    int applied_forward = 0;
    int applied_turn = 0;
    int applied = 0;
    for (int agent_id = 0;
         agent_id < agent_count &&
         applied < budget &&
         candidates < max_candidates;
         ++agent_id)
    {
        IronFinalLegLaneIntent& intent = intents[agent_id];
        if (now - intent.last_seen_timestep > prune_after)
            intent = IronFinalLegLaneIntent{};

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }

        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (distance < min_distance)
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }

        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0)
        {
            intent = IronFinalLegLaneIntent{};
            no_orientation += 1;
            continue;
        }

        if (intent.task_id == task_id &&
            intent.target_location == target_location &&
            intent.desired_orientation == desired_orientation)
        {
            intent.stable_ticks += 1;
        }
        else
        {
            intent.task_id = task_id;
            intent.target_location = target_location;
            intent.desired_orientation = desired_orientation;
            intent.stable_ticks = 0;
        }
        intent.last_seen_timestep = now;

        if (actions[agent_id].empty() || actions[agent_id][0] != Action::W)
            continue;

        candidates += 1;
        if (intent.stable_ticks < min_stable_ticks)
            continue;
        stable_candidates += 1;

        const int next_location =
            state.location +
            iron_post_window_lane_delta_for_orientation(
                env,
                desired_orientation);
        Action action = Action::W;
        if (!try_resolve_action_for_next_location(
                state,
                next_location,
                env,
                action) ||
            action == Action::W)
        {
            no_orientation += 1;
            continue;
        }

        if (action == Action::FW)
        {
            if (current_occupied.find(next_location) != current_occupied.end())
            {
                rejected_current_occupied += 1;
                continue;
            }
            const auto next_count_it = planned_next_counts.find(next_location);
            if (next_count_it != planned_next_counts.end() &&
                next_count_it->second > 0)
            {
                rejected_planned_next += 1;
                continue;
            }
            if (planned_edges.find(edge_key(next_location, state.location)) !=
                planned_edges.end())
            {
                rejected_reverse_edge += 1;
                continue;
            }

            actions[agent_id][0] = action;
            planned_next_counts[state.location] -= 1;
            planned_next_counts[next_location] += 1;
            planned_edges.insert(edge_key(state.location, next_location));
            applied_forward += 1;
            applied += 1;
            continue;
        }

        if (require_turn_forward_clear)
        {
            if (current_occupied.find(next_location) != current_occupied.end())
            {
                rejected_turn_forward_blocked += 1;
                continue;
            }
            const auto next_count_it = planned_next_counts.find(next_location);
            if (next_count_it != planned_next_counts.end() &&
                next_count_it->second > 0)
            {
                rejected_turn_forward_blocked += 1;
                continue;
            }
            if (planned_edges.find(edge_key(next_location, state.location)) !=
                planned_edges.end())
            {
                rejected_turn_forward_blocked += 1;
                continue;
            }
        }
        actions[agent_id][0] = action;
        applied_turn += 1;
        applied += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_stable_candidates",
        stable_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_no_orientation",
        no_orientation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_rejected_current_occupied",
        rejected_current_occupied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_rejected_planned_next",
        rejected_planned_next);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_rejected_reverse_edge",
        rejected_reverse_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_rejected_turn_forward_blocked",
        rejected_turn_forward_blocked);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_forward_applied",
        applied_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_turn_applied",
        applied_turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_intent_applied",
        applied);
    return applied;
}

bool iron_post_window_final_leg_local_rhpp_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_LOCAL_RHPP_ENABLE",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_ENABLE",
            false));
}

int iron_post_window_final_leg_local_rhpp_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_final_leg_local_rhpp_budget(
    const SharedEnvironment& env)
{
    int value = 32;
    env_override_int("LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_BUDGET", value);
    return std::max(0, std::min(512, value));
}

int iron_post_window_final_leg_local_rhpp_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_final_leg_local_rhpp_max_candidates(
    const SharedEnvironment& env)
{
    int value = 128;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(10000, value));
}

int iron_post_window_final_leg_local_rhpp_option_limit(
    const SharedEnvironment& env)
{
    int value = 4;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_OPTION_LIMIT",
        value);
    return std::max(1, std::min(8, value));
}

bool iron_post_window_final_leg_local_rhpp_require_forward_request(
    const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_LOCAL_RHPP_REQUIRE_FORWARD_REQUEST",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_REQUIRE_FORWARD_REQUEST",
            true));
}

bool iron_post_window_final_leg_local_rhpp_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_post_window_final_leg_local_rhpp_enabled(env) &&
           env_flag_enabled(
               "LORR_IRON_POST_WINDOW_FINAL_LEG_LOCAL_RHPP_STDOUT",
               false);
}

bool iron_post_window_final_leg_turn_forward_commit_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_ENABLE",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_ENABLE",
            false));
}

int iron_post_window_final_leg_turn_forward_commit_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_final_leg_turn_forward_commit_budget(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_BUDGET",
        value);
    return std::max(0, std::min(1024, value));
}

int iron_post_window_final_leg_turn_forward_commit_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_final_leg_turn_forward_commit_max_candidates(
    const SharedEnvironment& env)
{
    int value = 512;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_COMMIT_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(20000, value));
}

struct IronPostWindowTurnForwardMemoryEntry
{
    int task_id = -1;
    int target_location = -1;
    int origin_location = -1;
    int desired_orientation = -1;
    int set_timestep = -1;
};

std::unordered_map<
    const SharedEnvironment*,
    std::vector<IronPostWindowTurnForwardMemoryEntry>>
    iron_post_window_turn_forward_memory_states;

bool iron_post_window_final_leg_turn_forward_memory_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_ENABLE",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_ENABLE",
            false));
}

int iron_post_window_final_leg_turn_forward_memory_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_final_leg_turn_forward_memory_turn_budget(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_TURN_BUDGET",
        value);
    return std::max(0, std::min(1024, value));
}

int iron_post_window_final_leg_turn_forward_memory_forward_budget(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_FORWARD_BUDGET",
        value);
    return std::max(0, std::min(1024, value));
}

int iron_post_window_final_leg_turn_forward_memory_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_final_leg_turn_forward_memory_max_candidates(
    const SharedEnvironment& env)
{
    int value = 512;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(20000, value));
}

int iron_post_window_final_leg_turn_forward_memory_ttl(
    const SharedEnvironment& env)
{
    int value = 2;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_TURN_FORWARD_MEMORY_TTL",
        value);
    return std::max(1, std::min(20, value));
}

int iron_post_window_agent_goal_location(
    const SharedEnvironment& env,
    int agent_id)
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(env.curr_task_schedule.size()))
    {
        return -1;
    }
    const int task_id = env.curr_task_schedule[agent_id];
    const auto task_it = env.task_pool.find(task_id);
    if (task_id < 0 || task_it == env.task_pool.end())
        return -1;
    const Task& task = task_it->second;
    if (task.idx_next_loc < 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return -1;
    }
    return task.locations[task.idx_next_loc];
}

int apply_iron_post_window_final_leg_turn_forward_memory(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_final_leg_turn_forward_memory_enabled(env))
        return 0;
    const int now = observed_timestep(env);
    if (now <
        iron_post_window_final_leg_turn_forward_memory_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_turn_forward_memory_start_gate_skipped");
        return 0;
    }

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return 0;

    auto& memory = iron_post_window_turn_forward_memory_states[&env];
    if (static_cast<int>(memory.size()) < agent_count)
    {
        memory.resize(agent_count);
    }

    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    std::unordered_map<int, int> planned_next_counts;
    planned_next_counts.reserve(agent_count * 2 + 1);
    std::unordered_set<std::uint64_t> planned_edges;
    planned_edges.reserve(agent_count * 2 + 1);
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const Action action =
            actions[agent_id].empty() ? Action::W : actions[agent_id][0];
        const State next_state =
            rollout_next_state_simple(env.curr_states[agent_id], action, env);
        planned_next_counts[next_state.location] += 1;
        if (next_state.location != env.curr_states[agent_id].location)
        {
            planned_edges.insert(
                edge_key(
                    env.curr_states[agent_id].location,
                    next_state.location));
        }
    }

    auto clear_memory = [&](int agent_id) {
        if (agent_id >= 0 && agent_id < static_cast<int>(memory.size()))
            memory[agent_id] = IronPostWindowTurnForwardMemoryEntry{};
    };

    const int ttl = iron_post_window_final_leg_turn_forward_memory_ttl(env);
    const int min_distance =
        iron_post_window_final_leg_turn_forward_memory_min_distance(env);
    const int max_candidates =
        iron_post_window_final_leg_turn_forward_memory_max_candidates(env);
    int forward_budget =
        iron_post_window_final_leg_turn_forward_memory_forward_budget(env);
    int turn_budget =
        iron_post_window_final_leg_turn_forward_memory_turn_budget(env);

    int memory_candidates = 0;
    int memory_expired = 0;
    int memory_invalid = 0;
    int memory_forward_applied = 0;
    int memory_forward_blocked = 0;
    int turn_candidates = 0;
    int turn_recorded = 0;
    int turn_rejected_no_forward = 0;
    int turn_rejected_not_turn = 0;

    for (int agent_id = 0;
         agent_id < agent_count && forward_budget > 0;
         ++agent_id)
    {
        if (actions[agent_id].empty() || actions[agent_id][0] != Action::W)
            continue;
        IronPostWindowTurnForwardMemoryEntry& entry = memory[agent_id];
        if (entry.task_id < 0)
            continue;
        memory_candidates += 1;
        if (entry.set_timestep < 0 || now - entry.set_timestep > ttl)
        {
            memory_expired += 1;
            clear_memory(agent_id);
            continue;
        }

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id != entry.task_id ||
            task_id < 0 ||
            task_it == env.task_pool.end())
        {
            memory_invalid += 1;
            clear_memory(agent_id);
            continue;
        }
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg ||
            task.locations[task.idx_next_loc] != entry.target_location)
        {
            memory_invalid += 1;
            clear_memory(agent_id);
            continue;
        }

        const State& state = env.curr_states[agent_id];
        if (state.location != entry.origin_location ||
            state.orientation != entry.desired_orientation)
        {
            memory_invalid += 1;
            clear_memory(agent_id);
            continue;
        }
        const int forward_location =
            state.location +
            iron_post_window_lane_delta_for_orientation(
                env,
                state.orientation);
        if (forward_location < 0 ||
            forward_location >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(
                state.location,
                forward_location,
                &env))
        {
            memory_invalid += 1;
            clear_memory(agent_id);
            continue;
        }
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                entry.target_location);
        const int forward_distance =
            large_instance_manhattan_distance(
                env,
                forward_location,
                entry.target_location);
        if (forward_distance >= current_distance)
        {
            memory_invalid += 1;
            clear_memory(agent_id);
            continue;
        }

        const auto current_count_it =
            planned_next_counts.find(state.location);
        if (current_count_it != planned_next_counts.end() &&
            current_count_it->second > 0)
        {
            current_count_it->second -= 1;
        }
        const auto target_count_it =
            planned_next_counts.find(forward_location);
        const bool vertex_blocked =
            target_count_it != planned_next_counts.end() &&
            target_count_it->second > 0;
        const bool edge_blocked =
            planned_edges.find(edge_key(forward_location, state.location)) !=
            planned_edges.end();
        if (vertex_blocked || edge_blocked)
        {
            if (current_count_it != planned_next_counts.end())
                current_count_it->second += 1;
            memory_forward_blocked += 1;
            continue;
        }

        actions[agent_id][0] = Action::FW;
        planned_next_counts[forward_location] += 1;
        planned_edges.insert(edge_key(state.location, forward_location));
        clear_memory(agent_id);
        forward_budget -= 1;
        memory_forward_applied += 1;
    }

    for (int agent_id = 0;
         agent_id < agent_count &&
         turn_budget > 0 &&
         turn_candidates < max_candidates;
         ++agent_id)
    {
        if (actions[agent_id].empty() || actions[agent_id][0] != Action::W)
            continue;

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
        {
            clear_memory(agent_id);
            continue;
        }
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
        {
            clear_memory(agent_id);
            continue;
        }

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (current_distance < min_distance)
            continue;
        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0 ||
            desired_orientation == state.orientation)
        {
            clear_memory(agent_id);
            continue;
        }
        turn_candidates += 1;

        Action turn_action = Action::W;
        if ((state.orientation + 1) % 4 == desired_orientation)
            turn_action = Action::CR;
        else if ((state.orientation + 3) % 4 == desired_orientation)
            turn_action = Action::CCR;
        else
        {
            turn_rejected_not_turn += 1;
            clear_memory(agent_id);
            continue;
        }

        const int forward_location =
            state.location +
            iron_post_window_lane_delta_for_orientation(
                env,
                desired_orientation);
        if (forward_location < 0 ||
            forward_location >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(
                state.location,
                forward_location,
                &env))
        {
            turn_rejected_no_forward += 1;
            clear_memory(agent_id);
            continue;
        }
        const int forward_distance =
            large_instance_manhattan_distance(
                env,
                forward_location,
                target_location);
        if (forward_distance >= current_distance)
        {
            turn_rejected_no_forward += 1;
            clear_memory(agent_id);
            continue;
        }

        actions[agent_id][0] = turn_action;
        memory[agent_id].task_id = task_id;
        memory[agent_id].target_location = target_location;
        memory[agent_id].origin_location = state.location;
        memory[agent_id].desired_orientation = desired_orientation;
        memory[agent_id].set_timestep = now;
        turn_budget -= 1;
        turn_recorded += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_memory_candidates",
        memory_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_memory_expired",
        memory_expired);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_memory_invalid",
        memory_invalid);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_memory_forward_applied",
        memory_forward_applied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_memory_forward_blocked",
        memory_forward_blocked);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_memory_turn_candidates",
        turn_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_memory_turn_recorded",
        turn_recorded);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_memory_turn_rejected_no_forward",
        turn_rejected_no_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_memory_turn_rejected_not_turn",
        turn_rejected_not_turn);
    return memory_forward_applied + turn_recorded;
}

int apply_iron_post_window_final_leg_turn_forward_commit(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_final_leg_turn_forward_commit_enabled(env))
        return 0;
    if (observed_timestep(env) <
        iron_post_window_final_leg_turn_forward_commit_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_turn_forward_commit_start_gate_skipped");
        return 0;
    }

    const int budget =
        iron_post_window_final_leg_turn_forward_commit_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return 0;

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        if (static_cast<int>(actions[agent_id].size()) < 2)
            actions[agent_id].resize(2, Action::W);
    }

    std::vector<State> step0_states(agent_count);
    std::vector<State> baseline_step1_next(agent_count);
    std::unordered_map<int, int> baseline_step1_next_counts;
    baseline_step1_next_counts.reserve(agent_count * 2 + 1);
    std::unordered_set<std::uint64_t> baseline_step1_edges;
    baseline_step1_edges.reserve(agent_count * 2 + 1);
    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        const Action step0_action = actions[agent_id][0];
        step0_states[agent_id] =
            rollout_next_state_simple(state, step0_action, env);
        const Action step1_action = actions[agent_id][1];
        baseline_step1_next[agent_id] =
            rollout_next_state_simple(
                step0_states[agent_id],
                step1_action,
                env);
        baseline_step1_next_counts[baseline_step1_next[agent_id].location] += 1;
        if (baseline_step1_next[agent_id].location !=
            step0_states[agent_id].location)
        {
            baseline_step1_edges.insert(
                edge_key(
                    step0_states[agent_id].location,
                    baseline_step1_next[agent_id].location));
        }
    }

    const int min_distance =
        iron_post_window_final_leg_turn_forward_commit_min_distance(env);
    const int max_candidates =
        iron_post_window_final_leg_turn_forward_commit_max_candidates(env);

    int candidates = 0;
    int rejected_not_turn = 0;
    int rejected_no_forward = 0;
    int rejected_step1_vertex = 0;
    int rejected_step1_edge = 0;
    int applied = 0;
    for (int agent_id = 0;
         agent_id < agent_count &&
         candidates < max_candidates &&
         applied < budget;
         ++agent_id)
    {
        if (actions[agent_id][0] != Action::W ||
            actions[agent_id][1] != Action::W)
        {
            continue;
        }

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
            continue;

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (current_distance < min_distance)
            continue;

        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0 ||
            desired_orientation == state.orientation)
        {
            continue;
        }
        candidates += 1;

        Action turn_action = Action::W;
        if ((state.orientation + 1) % 4 == desired_orientation)
            turn_action = Action::CR;
        else if ((state.orientation + 3) % 4 == desired_orientation)
            turn_action = Action::CCR;
        else
        {
            rejected_not_turn += 1;
            continue;
        }

        State turned_state = state;
        turned_state.orientation = desired_orientation;
        const int forward_location =
            state.location +
            iron_post_window_lane_delta_for_orientation(
                env,
                desired_orientation);
        if (forward_location < 0 ||
            forward_location >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(
                state.location,
                forward_location,
                &env))
        {
            rejected_no_forward += 1;
            continue;
        }
        const int forward_distance =
            large_instance_manhattan_distance(
                env,
                forward_location,
                target_location);
        if (forward_distance >= current_distance)
        {
            rejected_no_forward += 1;
            continue;
        }

        const auto current_next_count =
            baseline_step1_next_counts.find(state.location);
        if (current_next_count != baseline_step1_next_counts.end() &&
            current_next_count->second > 0)
        {
            baseline_step1_next_counts[state.location] -= 1;
        }
        const auto target_next_count =
            baseline_step1_next_counts.find(forward_location);
        if (target_next_count != baseline_step1_next_counts.end() &&
            target_next_count->second > 0)
        {
            if (current_next_count != baseline_step1_next_counts.end())
                baseline_step1_next_counts[state.location] += 1;
            rejected_step1_vertex += 1;
            continue;
        }
        if (baseline_step1_edges.find(edge_key(forward_location, state.location)) !=
            baseline_step1_edges.end())
        {
            if (current_next_count != baseline_step1_next_counts.end())
                baseline_step1_next_counts[state.location] += 1;
            rejected_step1_edge += 1;
            continue;
        }

        actions[agent_id][0] = turn_action;
        actions[agent_id][1] = Action::FW;
        baseline_step1_next_counts[forward_location] += 1;
        baseline_step1_edges.insert(edge_key(state.location, forward_location));
        applied += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_commit_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_commit_rejected_not_turn",
        rejected_not_turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_commit_rejected_no_forward",
        rejected_no_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_commit_rejected_step1_vertex",
        rejected_step1_vertex);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_commit_rejected_step1_edge",
        rejected_step1_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_turn_forward_commit_applied",
        applied);
    return applied;
}

bool iron_post_window_final_leg_reverse_turn_commit_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_ENABLE",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_ENABLE",
            false));
}

int iron_post_window_final_leg_reverse_turn_commit_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_final_leg_reverse_turn_commit_budget(
    const SharedEnvironment& env)
{
    int value = 16;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_BUDGET",
        value);
    return std::max(0, std::min(256, value));
}

int iron_post_window_final_leg_reverse_turn_commit_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_final_leg_reverse_turn_commit_max_candidates(
    const SharedEnvironment& env)
{
    int value = 512;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(20000, value));
}

bool iron_post_window_final_leg_reverse_turn_commit_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_post_window_final_leg_reverse_turn_commit_enabled(env) &&
           env_flag_enabled(
               "LORR_IRON_POST_WINDOW_FINAL_LEG_REVERSE_TURN_COMMIT_STDOUT",
               false);
}

int apply_iron_post_window_final_leg_reverse_turn_commit(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_final_leg_reverse_turn_commit_enabled(env))
        return 0;
    const int now = observed_timestep(env);
    if (now <
        iron_post_window_final_leg_reverse_turn_commit_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_reverse_turn_commit_start_gate_skipped");
        return 0;
    }

    const int budget =
        iron_post_window_final_leg_reverse_turn_commit_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return 0;

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        if (static_cast<int>(actions[agent_id].size()) < 3)
            actions[agent_id].resize(3, Action::W);
    }

    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    std::vector<State> step1_states(agent_count);
    std::vector<State> step2_source_states(agent_count);
    std::vector<State> step2_next_states(agent_count);
    std::unordered_map<int, int> step2_next_counts;
    step2_next_counts.reserve(agent_count * 2 + 1);
    std::unordered_set<std::uint64_t> step2_edges;
    step2_edges.reserve(agent_count * 2 + 1);
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        step1_states[agent_id] =
            rollout_next_state_simple(state, actions[agent_id][0], env);
        step2_source_states[agent_id] =
            rollout_next_state_simple(
                step1_states[agent_id],
                actions[agent_id][1],
                env);
        step2_next_states[agent_id] =
            rollout_next_state_simple(
                step2_source_states[agent_id],
                actions[agent_id][2],
                env);
        step2_next_counts[step2_next_states[agent_id].location] += 1;
        if (step2_next_states[agent_id].location !=
            step2_source_states[agent_id].location)
        {
            step2_edges.insert(
                edge_key(
                    step2_source_states[agent_id].location,
                    step2_next_states[agent_id].location));
        }
    }

    const int min_distance =
        iron_post_window_final_leg_reverse_turn_commit_min_distance(env);
    const int max_candidates =
        iron_post_window_final_leg_reverse_turn_commit_max_candidates(env);

    int candidates = 0;
    int rejected_not_wait3 = 0;
    int rejected_not_reverse = 0;
    int rejected_no_forward = 0;
    int rejected_step2_vertex = 0;
    int rejected_step2_edge = 0;
    int forward_gain = 0;
    int actionful_gain = 0;
    int applied = 0;

    for (int agent_id = 0;
         agent_id < agent_count &&
         candidates < max_candidates &&
         applied < budget;
         ++agent_id)
    {
        if (actions[agent_id][0] != Action::W ||
            actions[agent_id][1] != Action::W ||
            actions[agent_id][2] != Action::W)
        {
            rejected_not_wait3 += 1;
            continue;
        }

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
            continue;

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (current_distance < min_distance)
            continue;

        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0)
            continue;
        candidates += 1;
        if (state.orientation < 0 ||
            state.orientation >= 4 ||
            desired_orientation != (state.orientation + 2) % 4)
        {
            rejected_not_reverse += 1;
            continue;
        }

        const int forward_location =
            state.location +
            iron_post_window_lane_delta_for_orientation(
                env,
                desired_orientation);
        if (forward_location < 0 ||
            forward_location >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(
                state.location,
                forward_location,
                &env))
        {
            rejected_no_forward += 1;
            continue;
        }
        const int forward_distance =
            large_instance_manhattan_distance(
                env,
                forward_location,
                target_location);
        if (forward_distance >= current_distance)
        {
            rejected_no_forward += 1;
            continue;
        }

        const auto source_count_it =
            step2_next_counts.find(state.location);
        if (source_count_it != step2_next_counts.end() &&
            source_count_it->second > 0)
        {
            source_count_it->second -= 1;
        }
        const auto target_count_it =
            step2_next_counts.find(forward_location);
        if (target_count_it != step2_next_counts.end() &&
            target_count_it->second > 0)
        {
            if (source_count_it != step2_next_counts.end())
                source_count_it->second += 1;
            rejected_step2_vertex += 1;
            continue;
        }
        if (step2_edges.find(edge_key(forward_location, state.location)) !=
            step2_edges.end())
        {
            if (source_count_it != step2_next_counts.end())
                source_count_it->second += 1;
            rejected_step2_edge += 1;
            continue;
        }

        actions[agent_id][0] = Action::CR;
        actions[agent_id][1] = Action::CR;
        actions[agent_id][2] = Action::FW;
        step2_next_counts[forward_location] += 1;
        step2_edges.insert(edge_key(state.location, forward_location));
        forward_gain += 1;
        actionful_gain += 3;
        applied += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_rejected_not_wait3",
        rejected_not_wait3);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_rejected_not_reverse",
        rejected_not_reverse);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_rejected_no_forward",
        rejected_no_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_rejected_step2_vertex",
        rejected_step2_vertex);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_rejected_step2_edge",
        rejected_step2_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_forward_gain",
        forward_gain);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_actionful_gain",
        actionful_gain);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_applied",
        applied);
    if (iron_post_window_final_leg_reverse_turn_commit_stdout_enabled(env) &&
        (now % 100) == 0)
    {
        std::cout << "[LORR_IRON_REVERSE_TURN_COMMIT]"
                  << " timestep=" << now
                  << " budget=" << budget
                  << " min_distance=" << min_distance
                  << " candidates=" << candidates
                  << " rejected_not_wait3=" << rejected_not_wait3
                  << " rejected_not_reverse=" << rejected_not_reverse
                  << " rejected_no_forward=" << rejected_no_forward
                  << " rejected_step2_vertex=" << rejected_step2_vertex
                  << " rejected_step2_edge=" << rejected_step2_edge
                  << " forward_gain=" << forward_gain
                  << " actionful_gain=" << actionful_gain
                  << " applied=" << applied
                  << std::endl;
    }
    return applied;
}

bool iron_post_window_final_leg_stable_route_slot_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
               env,
               "POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_ENABLE",
               env_flag_enabled(
	               "LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_ENABLE",
	               false)) ||
	           CombinedTrackIronArchitecture::
	               long_admission_owner_route_slot_enabled(env) ||
	           CombinedTrackIronArchitecture::
	               near_completion_owner_route_slot_enabled(env) ||
	           CombinedTrackIronArchitecture::
	               bucket4_raw_owner_route_slot_enabled(env);
}

int iron_post_window_final_leg_stable_route_slot_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    if (CombinedTrackIronArchitecture::long_admission_owner_route_slot_enabled(env))
    {
        value =
            CombinedTrackIronArchitecture::
                long_admission_owner_route_slot_start_timestep(env);
    }
    if (CombinedTrackIronArchitecture::near_completion_owner_route_slot_enabled(env))
    {
        value =
            std::min(
                value,
                CombinedTrackIronArchitecture::
                    near_completion_owner_route_slot_start_timestep(env));
    }
    if (CombinedTrackIronArchitecture::bucket4_raw_owner_route_slot_enabled(env))
    {
        value =
            std::min(
                value,
                CombinedTrackIronArchitecture::
                    bucket4_raw_owner_route_slot_start_timestep(env));
    }
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_final_leg_stable_route_slot_budget(
    const SharedEnvironment& env)
{
    int value = 32;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_BUDGET",
        value);
    return std::max(0, std::min(512, value));
}

int iron_post_window_final_leg_stable_route_slot_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_final_leg_stable_route_slot_min_stable_ticks(
    const SharedEnvironment& env)
{
    int value = 2;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_MIN_STABLE_TICKS",
        value);
    return std::max(0, std::min(128, value));
}

int iron_post_window_final_leg_stable_route_slot_max_candidates(
    const SharedEnvironment& env)
{
    int value = 512;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(20000, value));
}

int iron_post_window_final_leg_stable_route_slot_prune_after_ticks(
    const SharedEnvironment& env)
{
    int value = 50;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_PRUNE_AFTER_TICKS",
        value);
    return std::max(1, std::min(10000, value));
}

bool iron_post_window_final_leg_stable_route_slot_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_post_window_final_leg_stable_route_slot_enabled(env) &&
           (env_flag_enabled(
                "LORR_IRON_POST_WINDOW_FINAL_LEG_STABLE_ROUTE_SLOT_STDOUT",
                false) ||
            env_flag_enabled(
                "LORR_IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_STDOUT",
                false) ||
            env_flag_enabled(
                "LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_STDOUT",
                false));
}

int apply_iron_post_window_final_leg_stable_route_slot(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_final_leg_stable_route_slot_enabled(env))
        return 0;
    const int now = observed_timestep(env);
    const bool long_admission_owner_mode =
        CombinedTrackIronArchitecture::
            long_admission_owner_route_slot_enabled(env);
    const bool near_completion_owner_mode =
        CombinedTrackIronArchitecture::
            near_completion_owner_route_slot_enabled(env);
    const bool bucket4_raw_owner_mode =
        CombinedTrackIronArchitecture::
            bucket4_raw_owner_route_slot_enabled(env);
    if (long_admission_owner_mode)
        CombinedTrackIronArchitecture::prune_long_admission_owners(env, now);
    if (near_completion_owner_mode)
        CombinedTrackIronArchitecture::prune_near_completion_owners(env, now);
    if (bucket4_raw_owner_mode)
        CombinedTrackIronArchitecture::prune_bucket4_raw_owners(env, now);
    CombinedTrackIronArchitecture::
        emit_bucket4_raw_owner_progress_diagnostics_if_due(env, now);
    if (now <
        iron_post_window_final_leg_stable_route_slot_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_stable_route_slot_start_gate_skipped");
        return 0;
    }

    const int budget =
        iron_post_window_final_leg_stable_route_slot_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return 0;

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        if (static_cast<int>(actions[agent_id].size()) < 2)
            actions[agent_id].resize(2, Action::W);
    }

    auto& intents = iron_final_leg_stable_route_slot_intents[&env];
    if (static_cast<int>(intents.size()) < agent_count)
        intents.resize(agent_count);

    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    std::unordered_set<int> step0_current_occupied;
    step0_current_occupied.reserve(agent_count * 2 + 1);
    std::unordered_map<int, int> step0_next_counts;
    step0_next_counts.reserve(agent_count * 2 + 1);
    std::unordered_set<std::uint64_t> step0_edges;
    step0_edges.reserve(agent_count * 2 + 1);
    std::vector<State> step0_states(agent_count);
    std::unordered_map<int, int> step1_next_counts;
    step1_next_counts.reserve(agent_count * 2 + 1);
    std::unordered_set<std::uint64_t> step1_edges;
    step1_edges.reserve(agent_count * 2 + 1);
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        step0_current_occupied.insert(state.location);
        const Action action0 = actions[agent_id][0];
        const State next0 = rollout_next_state_simple(state, action0, env);
        step0_states[agent_id] = next0;
        step0_next_counts[next0.location] += 1;
        if (next0.location != state.location)
            step0_edges.insert(edge_key(state.location, next0.location));

        const Action action1 = actions[agent_id][1];
        const State next1 =
            rollout_next_state_simple(next0, action1, env);
        step1_next_counts[next1.location] += 1;
        if (next1.location != next0.location)
            step1_edges.insert(edge_key(next0.location, next1.location));
    }

    const int min_distance =
        iron_post_window_final_leg_stable_route_slot_min_distance(env);
    const int min_stable_ticks =
        iron_post_window_final_leg_stable_route_slot_min_stable_ticks(env);
    const int max_candidates =
        iron_post_window_final_leg_stable_route_slot_max_candidates(env);
    const int prune_after =
        iron_post_window_final_leg_stable_route_slot_prune_after_ticks(env);

    int candidates = 0;
    int stable_candidates = 0;
    int no_orientation = 0;
    int rejected_not_wait = 0;
    int rejected_not_turn = 0;
    int rejected_no_forward = 0;
    int rejected_step0_vertex = 0;
    int rejected_step0_planned = 0;
    int rejected_step0_edge = 0;
    int rejected_step1_vertex = 0;
    int rejected_step1_edge = 0;
    int forward_applied = 0;
    int turn_forward_applied = 0;
    int applied = 0;
    int non_cohort_skipped = 0;

    for (int agent_id = 0;
         agent_id < agent_count &&
         candidates < max_candidates &&
         applied < budget;
         ++agent_id)
    {
        IronFinalLegLaneIntent& intent = intents[agent_id];
        if (now - intent.last_seen_timestep > prune_after)
            intent = IronFinalLegLaneIntent{};

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }
        if ((long_admission_owner_mode ||
             near_completion_owner_mode ||
             bucket4_raw_owner_mode) &&
            !(long_admission_owner_mode &&
              CombinedTrackIronArchitecture::is_long_admission_owner(
                  env,
                  now,
                  agent_id,
                  task_id)) &&
            !(near_completion_owner_mode &&
              CombinedTrackIronArchitecture::is_near_completion_owner(
                  env,
                  now,
                  agent_id,
                  task_id)) &&
            !(bucket4_raw_owner_mode &&
              CombinedTrackIronArchitecture::is_bucket4_raw_owner(
                  env,
                  now,
                  agent_id,
                  task_id)))
        {
            non_cohort_skipped += 1;
            continue;
        }
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (current_distance < min_distance)
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }

        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0)
        {
            intent = IronFinalLegLaneIntent{};
            no_orientation += 1;
            continue;
        }

        if (intent.task_id == task_id &&
            intent.target_location == target_location &&
            intent.desired_orientation == desired_orientation)
        {
            intent.stable_ticks += 1;
        }
        else
        {
            intent.task_id = task_id;
            intent.target_location = target_location;
            intent.desired_orientation = desired_orientation;
            intent.stable_ticks = 0;
        }
        intent.last_seen_timestep = now;

        if (actions[agent_id][0] != Action::W ||
            actions[agent_id][1] != Action::W)
        {
            rejected_not_wait += 1;
            continue;
        }

        candidates += 1;
        if (intent.stable_ticks < min_stable_ticks)
            continue;
        stable_candidates += 1;

        const int forward_location =
            state.location +
            iron_post_window_lane_delta_for_orientation(
                env,
                desired_orientation);
        if (forward_location < 0 ||
            forward_location >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(
                state.location,
                forward_location,
                &env))
        {
            rejected_no_forward += 1;
            continue;
        }
        const int forward_distance =
            large_instance_manhattan_distance(
                env,
                forward_location,
                target_location);
        if (forward_distance >= current_distance)
        {
            rejected_no_forward += 1;
            continue;
        }

        if (desired_orientation == state.orientation)
        {
            if (step0_current_occupied.find(forward_location) !=
                step0_current_occupied.end())
            {
                rejected_step0_vertex += 1;
                continue;
            }
            const auto target0_it = step0_next_counts.find(forward_location);
            if (target0_it != step0_next_counts.end() &&
                target0_it->second > 0)
            {
                rejected_step0_planned += 1;
                continue;
            }
            if (step0_edges.find(edge_key(forward_location, state.location)) !=
                step0_edges.end())
            {
                rejected_step0_edge += 1;
                continue;
            }

            const auto source0_it = step0_next_counts.find(state.location);
            if (source0_it != step0_next_counts.end() &&
                source0_it->second > 0)
            {
                source0_it->second -= 1;
            }
            const auto source1_it = step1_next_counts.find(state.location);
            if (source1_it != step1_next_counts.end() &&
                source1_it->second > 0)
            {
                source1_it->second -= 1;
            }
            actions[agent_id][0] = Action::FW;
            step0_next_counts[forward_location] += 1;
            step0_edges.insert(edge_key(state.location, forward_location));
            step1_next_counts[forward_location] += 1;
            forward_applied += 1;
            applied += 1;
            continue;
        }

        Action turn_action = Action::W;
        if ((state.orientation + 1) % 4 == desired_orientation)
            turn_action = Action::CR;
        else if ((state.orientation + 3) % 4 == desired_orientation)
            turn_action = Action::CCR;
        else
        {
            rejected_not_turn += 1;
            continue;
        }

        const auto source1_it = step1_next_counts.find(state.location);
        if (source1_it != step1_next_counts.end() &&
            source1_it->second > 0)
        {
            source1_it->second -= 1;
        }
        const auto target1_it = step1_next_counts.find(forward_location);
        if (target1_it != step1_next_counts.end() &&
            target1_it->second > 0)
        {
            if (source1_it != step1_next_counts.end())
                source1_it->second += 1;
            rejected_step1_vertex += 1;
            continue;
        }
        if (step1_edges.find(edge_key(forward_location, state.location)) !=
            step1_edges.end())
        {
            if (source1_it != step1_next_counts.end())
                source1_it->second += 1;
            rejected_step1_edge += 1;
            continue;
        }

        actions[agent_id][0] = turn_action;
        actions[agent_id][1] = Action::FW;
        step1_next_counts[forward_location] += 1;
        step1_edges.insert(edge_key(state.location, forward_location));
        turn_forward_applied += 1;
        applied += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_stable_candidates",
        stable_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_no_orientation",
        no_orientation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_rejected_not_wait",
        rejected_not_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_rejected_not_turn",
        rejected_not_turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_rejected_no_forward",
        rejected_no_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_rejected_step0_vertex",
        rejected_step0_vertex);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_rejected_step0_planned",
        rejected_step0_planned);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_rejected_step0_edge",
        rejected_step0_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_rejected_step1_vertex",
        rejected_step1_vertex);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_rejected_step1_edge",
        rejected_step1_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_forward_applied",
        forward_applied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_turn_forward_applied",
        turn_forward_applied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_applied",
        applied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_stable_route_slot_non_cohort_skipped",
        non_cohort_skipped);
    if (long_admission_owner_mode)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_stable_route_slot_long_admission_owner_mode");
    }
    if (near_completion_owner_mode)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_stable_route_slot_near_completion_owner_mode");
    }
    if (bucket4_raw_owner_mode)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_stable_route_slot_bucket4_raw_owner_mode");
    }
    if (iron_post_window_final_leg_stable_route_slot_stdout_enabled(env) &&
        (now % 100) == 0)
    {
        std::cout << "[LORR_IRON_STABLE_ROUTE_SLOT]"
                  << " timestep=" << now
                  << " candidates=" << candidates
                  << " stable_candidates=" << stable_candidates
                  << " no_orientation=" << no_orientation
                  << " rejected_not_wait=" << rejected_not_wait
                  << " rejected_not_turn=" << rejected_not_turn
                  << " rejected_no_forward=" << rejected_no_forward
                  << " rejected_step0_vertex=" << rejected_step0_vertex
                  << " rejected_step0_planned=" << rejected_step0_planned
                  << " rejected_step0_edge=" << rejected_step0_edge
                  << " rejected_step1_vertex=" << rejected_step1_vertex
                  << " rejected_step1_edge=" << rejected_step1_edge
                  << " forward_applied=" << forward_applied
                  << " turn_forward_applied=" << turn_forward_applied
                  << " non_cohort_skipped=" << non_cohort_skipped
                  << " applied=" << applied
                  << std::endl;
    }
    return applied;
}

bool iron_post_window_final_leg_lane_owner_queue_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_ENABLE",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_ENABLE",
            false));
}

int iron_post_window_final_leg_lane_owner_queue_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_final_leg_lane_owner_queue_budget(
    const SharedEnvironment& env)
{
    int value = 48;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_BUDGET",
        value);
    return std::max(0, std::min(1024, value));
}

int iron_post_window_final_leg_lane_owner_queue_max_per_lane(
    const SharedEnvironment& env)
{
    int value = 2;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_MAX_PER_LANE",
        value);
    return std::max(1, std::min(64, value));
}

int iron_post_window_final_leg_lane_owner_queue_lane_stride(
    const SharedEnvironment& env)
{
    int value = 1;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_LANE_STRIDE",
        value);
    return std::max(1, std::min(128, value));
}

int iron_post_window_final_leg_lane_owner_queue_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_final_leg_lane_owner_queue_min_stable_ticks(
    const SharedEnvironment& env)
{
    int value = 2;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_MIN_STABLE_TICKS",
        value);
    return std::max(0, std::min(128, value));
}

int iron_post_window_final_leg_lane_owner_queue_max_candidates(
    const SharedEnvironment& env)
{
    int value = 2048;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(20000, value));
}

int iron_post_window_final_leg_lane_owner_queue_prune_after_ticks(
    const SharedEnvironment& env)
{
    int value = 50;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_PRUNE_AFTER_TICKS",
        value);
    return std::max(1, std::min(10000, value));
}

bool iron_post_window_final_leg_lane_owner_queue_allow_turn_forward(
    const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_ALLOW_TURN_FORWARD",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_ALLOW_TURN_FORWARD",
            true));
}

bool iron_post_window_final_leg_lane_owner_queue_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_post_window_final_leg_lane_owner_queue_enabled(env) &&
           env_flag_enabled(
               "LORR_IRON_POST_WINDOW_FINAL_LEG_LANE_OWNER_QUEUE_STDOUT",
               false);
}

int iron_post_window_final_leg_lane_owner_queue_key(
    const SharedEnvironment& env,
    int location,
    int desired_orientation,
    int lane_stride)
{
    if (env.cols <= 0 || location < 0)
        return desired_orientation * 1000000;
    const int row = location / env.cols;
    const int col = location % env.cols;
    const int lane_index =
        (desired_orientation == 0 || desired_orientation == 2) ? row : col;
    return desired_orientation * 1000000 + lane_index / lane_stride;
}

int apply_iron_post_window_final_leg_lane_owner_queue(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_final_leg_lane_owner_queue_enabled(env))
        return 0;
    const int now = observed_timestep(env);
    if (now <
        iron_post_window_final_leg_lane_owner_queue_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_lane_owner_queue_start_gate_skipped");
        return 0;
    }

    const int budget =
        iron_post_window_final_leg_lane_owner_queue_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return 0;

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        if (static_cast<int>(actions[agent_id].size()) < 2)
            actions[agent_id].resize(2, Action::W);
    }

    auto& intents = iron_final_leg_lane_owner_queue_intents[&env];
    if (static_cast<int>(intents.size()) < agent_count)
        intents.resize(agent_count);

    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    std::unordered_set<int> step0_current_occupied;
    step0_current_occupied.reserve(agent_count * 2 + 1);
    std::unordered_map<int, int> step0_next_counts;
    step0_next_counts.reserve(agent_count * 2 + 1);
    std::unordered_set<std::uint64_t> step0_edges;
    step0_edges.reserve(agent_count * 2 + 1);
    std::vector<State> step0_states(agent_count);
    std::unordered_map<int, int> step1_next_counts;
    step1_next_counts.reserve(agent_count * 2 + 1);
    std::unordered_set<std::uint64_t> step1_edges;
    step1_edges.reserve(agent_count * 2 + 1);
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        step0_current_occupied.insert(state.location);
        const Action action0 = actions[agent_id][0];
        const State next0 = rollout_next_state_simple(state, action0, env);
        step0_states[agent_id] = next0;
        step0_next_counts[next0.location] += 1;
        if (next0.location != state.location)
            step0_edges.insert(edge_key(state.location, next0.location));

        const Action action1 = actions[agent_id][1];
        const State next1 =
            rollout_next_state_simple(next0, action1, env);
        step1_next_counts[next1.location] += 1;
        if (next1.location != next0.location)
            step1_edges.insert(edge_key(next0.location, next1.location));
    }

    struct LaneOwnerCandidate
    {
        int agent_id = -1;
        int lane_key = 0;
        int task_id = -1;
        int target_location = -1;
        int desired_orientation = -1;
        int forward_location = -1;
        int distance = 0;
        int stable_ticks = 0;
    };

    const int min_distance =
        iron_post_window_final_leg_lane_owner_queue_min_distance(env);
    const int min_stable_ticks =
        iron_post_window_final_leg_lane_owner_queue_min_stable_ticks(env);
    const int max_candidates =
        iron_post_window_final_leg_lane_owner_queue_max_candidates(env);
    const int prune_after =
        iron_post_window_final_leg_lane_owner_queue_prune_after_ticks(env);
    const int lane_stride =
        iron_post_window_final_leg_lane_owner_queue_lane_stride(env);
    const int max_per_lane =
        iron_post_window_final_leg_lane_owner_queue_max_per_lane(env);
    const bool allow_turn_forward =
        iron_post_window_final_leg_lane_owner_queue_allow_turn_forward(env);

    std::vector<LaneOwnerCandidate> candidates;
    candidates.reserve(std::min(max_candidates, agent_count));
    int final_leg_seen = 0;
    int wait0_seen = 0;
    int no_orientation = 0;
    int rejected_no_forward = 0;
    int unstable = 0;
    for (int agent_id = 0;
         agent_id < agent_count &&
         static_cast<int>(candidates.size()) < max_candidates;
         ++agent_id)
    {
        IronFinalLegLaneIntent& intent = intents[agent_id];
        if (now - intent.last_seen_timestep > prune_after)
            intent = IronFinalLegLaneIntent{};

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }
        final_leg_seen += 1;

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (current_distance < min_distance)
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }

        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0)
        {
            intent = IronFinalLegLaneIntent{};
            no_orientation += 1;
            continue;
        }

        if (intent.task_id == task_id &&
            intent.target_location == target_location &&
            intent.desired_orientation == desired_orientation)
        {
            intent.stable_ticks += 1;
        }
        else
        {
            intent.task_id = task_id;
            intent.target_location = target_location;
            intent.desired_orientation = desired_orientation;
            intent.stable_ticks = 0;
        }
        intent.last_seen_timestep = now;

        if (actions[agent_id][0] != Action::W)
            continue;
        wait0_seen += 1;
        if (intent.stable_ticks < min_stable_ticks)
        {
            unstable += 1;
            continue;
        }

        const int forward_location =
            state.location +
            iron_post_window_lane_delta_for_orientation(
                env,
                desired_orientation);
        if (forward_location < 0 ||
            forward_location >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(
                state.location,
                forward_location,
                &env))
        {
            rejected_no_forward += 1;
            continue;
        }
        const int forward_distance =
            large_instance_manhattan_distance(
                env,
                forward_location,
                target_location);
        if (forward_distance >= current_distance)
        {
            rejected_no_forward += 1;
            continue;
        }

        LaneOwnerCandidate candidate;
        candidate.agent_id = agent_id;
        candidate.lane_key =
            iron_post_window_final_leg_lane_owner_queue_key(
                env,
                state.location,
                desired_orientation,
                lane_stride);
        candidate.task_id = task_id;
        candidate.target_location = target_location;
        candidate.desired_orientation = desired_orientation;
        candidate.forward_location = forward_location;
        candidate.distance = current_distance;
        candidate.stable_ticks = intent.stable_ticks;
        candidates.push_back(candidate);
    }

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const LaneOwnerCandidate& lhs, const LaneOwnerCandidate& rhs) {
            if (lhs.stable_ticks != rhs.stable_ticks)
                return lhs.stable_ticks > rhs.stable_ticks;
            if (lhs.distance != rhs.distance)
                return lhs.distance > rhs.distance;
            if (lhs.lane_key != rhs.lane_key)
                return lhs.lane_key < rhs.lane_key;
            return lhs.agent_id < rhs.agent_id;
        });

    std::unordered_map<int, int> lane_accepted;
    lane_accepted.reserve(candidates.size() * 2 + 1);
    int stable_candidates = static_cast<int>(candidates.size());
    int lane_overflow = 0;
    int rejected_step0_vertex = 0;
    int rejected_step0_planned = 0;
    int rejected_step0_edge = 0;
    int rejected_step1_vertex = 0;
    int rejected_step1_edge = 0;
    int rejected_not_two_wait = 0;
    int rejected_reverse_turn = 0;
    int forward_applied = 0;
    int turn_forward_applied = 0;
    int applied = 0;

    for (const LaneOwnerCandidate& candidate : candidates)
    {
        if (applied >= budget)
            break;
        int& lane_count = lane_accepted[candidate.lane_key];
        if (lane_count >= max_per_lane)
        {
            lane_overflow += 1;
            continue;
        }

        const int agent_id = candidate.agent_id;
        const State& state = env.curr_states[agent_id];
        if (candidate.desired_orientation == state.orientation)
        {
            if (step0_current_occupied.find(candidate.forward_location) !=
                step0_current_occupied.end())
            {
                rejected_step0_vertex += 1;
                continue;
            }
            const auto target0_it =
                step0_next_counts.find(candidate.forward_location);
            if (target0_it != step0_next_counts.end() &&
                target0_it->second > 0)
            {
                rejected_step0_planned += 1;
                continue;
            }
            if (step0_edges.find(
                    edge_key(candidate.forward_location, state.location)) !=
                step0_edges.end())
            {
                rejected_step0_edge += 1;
                continue;
            }

            const auto source0_it = step0_next_counts.find(state.location);
            if (source0_it != step0_next_counts.end() &&
                source0_it->second > 0)
            {
                source0_it->second -= 1;
            }
            const auto source1_it = step1_next_counts.find(state.location);
            if (source1_it != step1_next_counts.end() &&
                source1_it->second > 0)
            {
                source1_it->second -= 1;
            }
            actions[agent_id][0] = Action::FW;
            step0_next_counts[candidate.forward_location] += 1;
            step0_edges.insert(
                edge_key(state.location, candidate.forward_location));
            step1_next_counts[candidate.forward_location] += 1;
            lane_count += 1;
            forward_applied += 1;
            applied += 1;
            continue;
        }

        if (!allow_turn_forward || actions[agent_id][1] != Action::W)
        {
            rejected_not_two_wait += 1;
            continue;
        }

        Action turn_action = Action::W;
        if ((state.orientation + 1) % 4 == candidate.desired_orientation)
            turn_action = Action::CR;
        else if ((state.orientation + 3) % 4 == candidate.desired_orientation)
            turn_action = Action::CCR;
        else
        {
            rejected_reverse_turn += 1;
            continue;
        }

        const auto source1_it = step1_next_counts.find(state.location);
        if (source1_it != step1_next_counts.end() &&
            source1_it->second > 0)
        {
            source1_it->second -= 1;
        }
        const auto target1_it =
            step1_next_counts.find(candidate.forward_location);
        if (target1_it != step1_next_counts.end() &&
            target1_it->second > 0)
        {
            if (source1_it != step1_next_counts.end())
                source1_it->second += 1;
            rejected_step1_vertex += 1;
            continue;
        }
        if (step1_edges.find(
                edge_key(candidate.forward_location, state.location)) !=
            step1_edges.end())
        {
            if (source1_it != step1_next_counts.end())
                source1_it->second += 1;
            rejected_step1_edge += 1;
            continue;
        }

        actions[agent_id][0] = turn_action;
        actions[agent_id][1] = Action::FW;
        step1_next_counts[candidate.forward_location] += 1;
        step1_edges.insert(
            edge_key(state.location, candidate.forward_location));
        lane_count += 1;
        turn_forward_applied += 1;
        applied += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_final_leg_seen",
        final_leg_seen);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_wait0_seen",
        wait0_seen);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_unstable",
        unstable);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_candidates",
        stable_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_no_orientation",
        no_orientation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_rejected_no_forward",
        rejected_no_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_lane_overflow",
        lane_overflow);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_rejected_step0_vertex",
        rejected_step0_vertex);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_rejected_step0_planned",
        rejected_step0_planned);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_rejected_step0_edge",
        rejected_step0_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_rejected_step1_vertex",
        rejected_step1_vertex);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_rejected_step1_edge",
        rejected_step1_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_rejected_not_two_wait",
        rejected_not_two_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_rejected_reverse_turn",
        rejected_reverse_turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_forward_applied",
        forward_applied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_turn_forward_applied",
        turn_forward_applied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_lane_owner_queue_applied",
        applied);

    if (iron_post_window_final_leg_lane_owner_queue_stdout_enabled(env) &&
        (now % 100) == 0)
    {
        std::cout << "[LORR_IRON_LANE_OWNER_QUEUE]"
                  << " timestep=" << now
                  << " budget=" << budget
                  << " max_per_lane=" << max_per_lane
                  << " lane_stride=" << lane_stride
                  << " final_leg_seen=" << final_leg_seen
                  << " wait0_seen=" << wait0_seen
                  << " unstable=" << unstable
                  << " candidates=" << stable_candidates
                  << " lanes=" << lane_accepted.size()
                  << " lane_overflow=" << lane_overflow
                  << " rejected_no_forward=" << rejected_no_forward
                  << " rejected_step0_vertex=" << rejected_step0_vertex
                  << " rejected_step0_planned=" << rejected_step0_planned
                  << " rejected_step0_edge=" << rejected_step0_edge
                  << " rejected_step1_vertex=" << rejected_step1_vertex
                  << " rejected_step1_edge=" << rejected_step1_edge
                  << " rejected_not_two_wait=" << rejected_not_two_wait
                  << " rejected_reverse_turn=" << rejected_reverse_turn
                  << " forward_applied=" << forward_applied
                  << " turn_forward_applied=" << turn_forward_applied
                  << " applied=" << applied
                  << std::endl;
    }

    return applied;
}

bool iron_post_window_final_leg_short_segment_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_ENABLE",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_ENABLE",
            false));
}

int iron_post_window_final_leg_short_segment_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_final_leg_short_segment_horizon(
    const SharedEnvironment& env)
{
    int value = 4;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_HORIZON",
        value);
    return std::max(2, std::min(8, value));
}

int iron_post_window_final_leg_short_segment_budget(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_BUDGET",
        value);
    return std::max(0, std::min(1024, value));
}

int iron_post_window_final_leg_short_segment_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_final_leg_short_segment_min_stable_ticks(
    const SharedEnvironment& env)
{
    int value = 2;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_MIN_STABLE_TICKS",
        value);
    return std::max(0, std::min(128, value));
}

int iron_post_window_final_leg_short_segment_max_candidates(
    const SharedEnvironment& env)
{
    int value = 2048;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(20000, value));
}

int iron_post_window_final_leg_short_segment_min_score_gain(
    const SharedEnvironment& env)
{
    int value = 12;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_MIN_SCORE_GAIN",
        value);
    return std::max(0, std::min(10000, value));
}

int iron_post_window_final_leg_short_segment_prune_after_ticks(
    const SharedEnvironment& env)
{
    int value = 50;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_PRUNE_AFTER_TICKS",
        value);
    return std::max(1, std::min(10000, value));
}

bool iron_post_window_final_leg_short_segment_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_post_window_final_leg_short_segment_enabled(env) &&
           env_flag_enabled(
               "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_STDOUT",
               false);
}

bool iron_post_window_final_leg_short_segment_blocker_yield_enabled(
    const SharedEnvironment& env)
{
    return iron_post_window_final_leg_short_segment_enabled(env) &&
           env_flag_enabled(
               "LORR_IRON_POST_WINDOW_FINAL_LEG_SHORT_SEGMENT_BLOCKER_YIELD_ENABLE",
               false);
}

struct IronShortSegmentEval
{
    int start_distance = 0;
    int end_distance = 0;
    int distance_gain = 0;
    int forward_count = 0;
    int actionful_count = 0;
    int wait_count = 0;
    int score = 0;
};

IronShortSegmentEval evaluate_iron_short_segment(
    const SharedEnvironment& env,
    const std::vector<State>& states,
    const std::vector<Action>& actions,
    int target_location)
{
    IronShortSegmentEval eval;
    if (states.empty())
        return eval;
    eval.start_distance =
        large_instance_manhattan_distance(
            env,
            states.front().location,
            target_location);
    eval.end_distance =
        large_instance_manhattan_distance(
            env,
            states.back().location,
            target_location);
    if (eval.start_distance >= INT_MAX / 8 ||
        eval.end_distance >= INT_MAX / 8)
    {
        eval.distance_gain = 0;
    }
    else
    {
        eval.distance_gain = eval.start_distance - eval.end_distance;
    }
    for (Action action : actions)
    {
        if (action == Action::FW)
            eval.forward_count += 1;
        if (action != Action::W)
            eval.actionful_count += 1;
        else
            eval.wait_count += 1;
    }
    eval.score =
        eval.distance_gain * 12 +
        eval.forward_count * 4 +
        eval.actionful_count -
        eval.wait_count * 2;
    return eval;
}

std::vector<Action> build_iron_final_leg_greedy_segment(
    const SharedEnvironment& env,
    const State& start_state,
    int target_location,
    int horizon,
    std::vector<State>& states)
{
    std::vector<Action> segment(horizon, Action::W);
    states.clear();
    states.reserve(horizon + 1);
    states.push_back(start_state);
    State current = start_state;
    for (int step = 0; step < horizon; ++step)
    {
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                current.location,
                target_location);
        if (current_distance <= 0 || current_distance >= INT_MAX / 8)
        {
            states.push_back(current);
            continue;
        }

        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                current,
                target_location);
        Action action = Action::W;
        if (desired_orientation >= 0)
        {
            if (desired_orientation == current.orientation)
            {
                const int forward_location =
                    current.location +
                    iron_post_window_lane_delta_for_orientation(
                        env,
                        desired_orientation);
                const int forward_distance =
                    large_instance_manhattan_distance(
                        env,
                        forward_location,
                        target_location);
                if (forward_location >= 0 &&
                    forward_location < static_cast<int>(env.map.size()) &&
                    DefaultPlanner::validateMove(
                        current.location,
                        forward_location,
                        &env) &&
                    forward_distance < current_distance)
                {
                    action = Action::FW;
                }
            }
            else if ((current.orientation + 1) % 4 == desired_orientation)
            {
                action = Action::CR;
            }
            else if ((current.orientation + 3) % 4 == desired_orientation)
            {
                action = Action::CCR;
            }
            else
            {
                action = Action::CR;
            }
        }
        segment[step] = action;
        current = rollout_next_state_simple(current, action, env);
        states.push_back(current);
    }
    return segment;
}

int find_iron_short_segment_unique_blocker(
    const std::vector<std::vector<State>>& baseline_states,
    int owner_agent_id,
    int step,
    int location)
{
    int blocker_id = -1;
    for (int agent_id = 0;
         agent_id < static_cast<int>(baseline_states.size());
         ++agent_id)
    {
        if (agent_id == owner_agent_id ||
            step >= static_cast<int>(baseline_states[agent_id].size()) ||
            baseline_states[agent_id][step].location != location)
        {
            continue;
        }
        if (blocker_id >= 0)
            return -1;
        blocker_id = agent_id;
    }
    return blocker_id;
}

int apply_iron_post_window_final_leg_short_segment_arbitration(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_final_leg_short_segment_enabled(env))
        return 0;
    const int now = observed_timestep(env);
    if (now <
        iron_post_window_final_leg_short_segment_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_short_segment_start_gate_skipped");
        return 0;
    }

    const int horizon =
        iron_post_window_final_leg_short_segment_horizon(env);
    const int budget =
        iron_post_window_final_leg_short_segment_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return 0;

    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        if (static_cast<int>(actions[agent_id].size()) < horizon)
            actions[agent_id].resize(horizon, Action::W);
    }

    auto& intents = iron_final_leg_short_segment_intents[&env];
    if (static_cast<int>(intents.size()) < agent_count)
        intents.resize(agent_count);

    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    std::vector<std::vector<State>> baseline_states(
        agent_count,
        std::vector<State>(horizon + 1));
    std::vector<std::unordered_map<int, int>> location_counts(horizon + 1);
    std::vector<std::unordered_map<std::uint64_t, int>> edge_counts(horizon + 1);
    for (int step = 0; step <= horizon; ++step)
    {
        location_counts[step].reserve(agent_count * 2 + 1);
        edge_counts[step].reserve(agent_count * 2 + 1);
    }
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        State state = env.curr_states[agent_id];
        baseline_states[agent_id][0] = state;
        location_counts[0][state.location] += 1;
        for (int step = 0; step < horizon; ++step)
        {
            const State next_state =
                rollout_next_state_simple(
                    state,
                    actions[agent_id][step],
                    env);
            baseline_states[agent_id][step + 1] = next_state;
            location_counts[step + 1][next_state.location] += 1;
            if (next_state.location != state.location)
            {
                edge_counts[step + 1][
                    edge_key(state.location, next_state.location)] += 1;
            }
            state = next_state;
        }
    }

    const int min_distance =
        iron_post_window_final_leg_short_segment_min_distance(env);
    const int min_stable_ticks =
        iron_post_window_final_leg_short_segment_min_stable_ticks(env);
    const int max_candidates =
        iron_post_window_final_leg_short_segment_max_candidates(env);
    const int min_score_gain =
        iron_post_window_final_leg_short_segment_min_score_gain(env);
    const int prune_after =
        iron_post_window_final_leg_short_segment_prune_after_ticks(env);
    const bool blocker_yield_enabled =
        iron_post_window_final_leg_short_segment_blocker_yield_enabled(env);

    int candidates = 0;
    int stable_candidates = 0;
    int rejected_no_orientation = 0;
    int rejected_no_score_gain = 0;
    int rejected_vertex = 0;
    int rejected_edge = 0;
    int blocker_yield_candidates = 0;
    int blocker_yield_applied = 0;
    int blocker_yield_rejected = 0;
    int applied = 0;
    int changed_slots = 0;
    int baseline_score_sum = 0;
    int proposal_score_sum = 0;

    for (int agent_id = 0;
         agent_id < agent_count &&
         candidates < max_candidates &&
         applied < budget;
         ++agent_id)
    {
        IronFinalLegLaneIntent& intent = intents[agent_id];
        if (now - intent.last_seen_timestep > prune_after)
            intent = IronFinalLegLaneIntent{};

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int current_distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (current_distance < min_distance)
        {
            intent = IronFinalLegLaneIntent{};
            continue;
        }

        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0)
        {
            intent = IronFinalLegLaneIntent{};
            rejected_no_orientation += 1;
            continue;
        }
        candidates += 1;

        if (intent.task_id == task_id &&
            intent.target_location == target_location &&
            intent.desired_orientation == desired_orientation)
        {
            intent.stable_ticks += 1;
        }
        else
        {
            intent.task_id = task_id;
            intent.target_location = target_location;
            intent.desired_orientation = desired_orientation;
            intent.stable_ticks = 0;
        }
        intent.last_seen_timestep = now;
        if (intent.stable_ticks < min_stable_ticks)
            continue;
        stable_candidates += 1;

        std::vector<Action> baseline_segment(horizon, Action::W);
        for (int step = 0; step < horizon; ++step)
            baseline_segment[step] = actions[agent_id][step];
        const IronShortSegmentEval baseline_eval =
            evaluate_iron_short_segment(
                env,
                baseline_states[agent_id],
                baseline_segment,
                target_location);

        std::vector<State> proposal_states;
        const std::vector<Action> proposal_segment =
            build_iron_final_leg_greedy_segment(
                env,
                state,
                target_location,
                horizon,
                proposal_states);
        const IronShortSegmentEval proposal_eval =
            evaluate_iron_short_segment(
                env,
                proposal_states,
                proposal_segment,
                target_location);
        if (proposal_eval.score < baseline_eval.score + min_score_gain ||
            proposal_eval.distance_gain <= baseline_eval.distance_gain)
        {
            rejected_no_score_gain += 1;
            continue;
        }

        for (int step = 1; step <= horizon; ++step)
        {
            location_counts[step][baseline_states[agent_id][step].location] -= 1;
            const int from = baseline_states[agent_id][step - 1].location;
            const int to = baseline_states[agent_id][step].location;
            if (from != to)
                edge_counts[step][edge_key(from, to)] -= 1;
        }

        bool conflict = false;
        bool edge_conflict = false;
        int vertex_conflict_step = -1;
        int vertex_conflict_location = -1;
        for (int step = 1; step <= horizon; ++step)
        {
            const int location = proposal_states[step].location;
            const auto loc_it = location_counts[step].find(location);
            if (loc_it != location_counts[step].end() && loc_it->second > 0)
            {
                conflict = true;
                vertex_conflict_step = step;
                vertex_conflict_location = location;
                break;
            }
            const int from = proposal_states[step - 1].location;
            const int to = proposal_states[step].location;
            if (from != to)
            {
                const auto edge_it = edge_counts[step].find(edge_key(to, from));
                if (edge_it != edge_counts[step].end() && edge_it->second > 0)
                {
                    conflict = true;
                    edge_conflict = true;
                    break;
                }
            }
        }
        if (conflict)
        {
            bool paired_yield_committed = false;
            if (blocker_yield_enabled &&
                !edge_conflict &&
                vertex_conflict_step == 1)
            {
                blocker_yield_candidates += 1;
                const int blocker_id =
                    find_iron_short_segment_unique_blocker(
                        baseline_states,
                        agent_id,
                        vertex_conflict_step,
                        vertex_conflict_location);
                if (blocker_id >= 0 &&
                    blocker_id < agent_count &&
                    static_cast<int>(actions[blocker_id].size()) >= horizon &&
                    baseline_states[blocker_id][0].location ==
                        vertex_conflict_location &&
                    baseline_states[blocker_id][1].location ==
                        vertex_conflict_location)
                {
                    const State blocker_start = baseline_states[blocker_id][0];
                    const int blocker_forward_location =
                        blocker_start.location +
                        iron_post_window_lane_delta_for_orientation(
                            env,
                            blocker_start.orientation);
                    const bool blocker_forward_valid =
                        blocker_forward_location >= 0 &&
                        blocker_forward_location <
                            static_cast<int>(env.map.size()) &&
                        DefaultPlanner::validateMove(
                            blocker_start.location,
                            blocker_forward_location,
                            &env);
                    if (blocker_forward_valid)
                    {
                        std::vector<Action> blocker_segment(
                            horizon,
                            Action::W);
                        std::vector<State> blocker_states(horizon + 1);
                        blocker_segment[0] = Action::FW;
                        blocker_states[0] = blocker_start;
                        for (int step = 0; step < horizon; ++step)
                        {
                            blocker_states[step + 1] =
                                rollout_next_state_simple(
                                    blocker_states[step],
                                    blocker_segment[step],
                                    env);
                        }

                        for (int step = 1; step <= horizon; ++step)
                        {
                            location_counts[step][
                                baseline_states[blocker_id][step].location] -= 1;
                            const int from =
                                baseline_states[blocker_id][step - 1].location;
                            const int to =
                                baseline_states[blocker_id][step].location;
                            if (from != to)
                                edge_counts[step][edge_key(from, to)] -= 1;
                        }

                        bool paired_conflict = false;
                        for (int step = 1; step <= horizon; ++step)
                        {
                            const int owner_location =
                                proposal_states[step].location;
                            const int blocker_location =
                                blocker_states[step].location;
                            if (owner_location == blocker_location)
                            {
                                paired_conflict = true;
                                break;
                            }
                            const auto owner_loc_it =
                                location_counts[step].find(owner_location);
                            const auto blocker_loc_it =
                                location_counts[step].find(blocker_location);
                            if ((owner_loc_it != location_counts[step].end() &&
                                 owner_loc_it->second > 0) ||
                                (blocker_loc_it != location_counts[step].end() &&
                                 blocker_loc_it->second > 0))
                            {
                                paired_conflict = true;
                                break;
                            }

                            const int owner_from =
                                proposal_states[step - 1].location;
                            const int owner_to =
                                proposal_states[step].location;
                            const int blocker_from =
                                blocker_states[step - 1].location;
                            const int blocker_to =
                                blocker_states[step].location;
                            const bool owner_moves = owner_from != owner_to;
                            const bool blocker_moves = blocker_from != blocker_to;
                            if (owner_moves)
                            {
                                const auto reverse_it =
                                    edge_counts[step].find(
                                        edge_key(owner_to, owner_from));
                                if (reverse_it != edge_counts[step].end() &&
                                    reverse_it->second > 0)
                                {
                                    paired_conflict = true;
                                    break;
                                }
                            }
                            if (blocker_moves)
                            {
                                const auto reverse_it =
                                    edge_counts[step].find(
                                        edge_key(blocker_to, blocker_from));
                                if (reverse_it != edge_counts[step].end() &&
                                    reverse_it->second > 0)
                                {
                                    paired_conflict = true;
                                    break;
                                }
                            }
                            if (owner_moves &&
                                blocker_moves &&
                                owner_from == blocker_to &&
                                owner_to == blocker_from)
                            {
                                paired_conflict = true;
                                break;
                            }
                        }

                        if (paired_conflict)
                        {
                            for (int step = 1; step <= horizon; ++step)
                            {
                                location_counts[step][
                                    baseline_states[blocker_id][step].location] += 1;
                                const int from =
                                    baseline_states[blocker_id][step - 1].location;
                                const int to =
                                    baseline_states[blocker_id][step].location;
                                if (from != to)
                                    edge_counts[step][edge_key(from, to)] += 1;
                            }
                        }
                        else
                        {
                            for (int step = 0; step < horizon; ++step)
                            {
                                if (actions[agent_id][step] !=
                                    proposal_segment[step])
                                {
                                    changed_slots += 1;
                                    actions[agent_id][step] =
                                        proposal_segment[step];
                                }
                                if (actions[blocker_id][step] !=
                                    blocker_segment[step])
                                {
                                    changed_slots += 1;
                                    actions[blocker_id][step] =
                                        blocker_segment[step];
                                }
                                baseline_states[agent_id][step + 1] =
                                    proposal_states[step + 1];
                                baseline_states[blocker_id][step + 1] =
                                    blocker_states[step + 1];
                            }
                            for (int step = 1; step <= horizon; ++step)
                            {
                                location_counts[step][
                                    proposal_states[step].location] += 1;
                                int from = proposal_states[step - 1].location;
                                int to = proposal_states[step].location;
                                if (from != to)
                                    edge_counts[step][edge_key(from, to)] += 1;

                                location_counts[step][
                                    blocker_states[step].location] += 1;
                                from = blocker_states[step - 1].location;
                                to = blocker_states[step].location;
                                if (from != to)
                                    edge_counts[step][edge_key(from, to)] += 1;
                            }
                            baseline_score_sum += baseline_eval.score;
                            proposal_score_sum += proposal_eval.score;
                            applied += 1;
                            blocker_yield_applied += 1;
                            paired_yield_committed = true;
                        }
                    }
                }
                if (!paired_yield_committed)
                    blocker_yield_rejected += 1;
            }
            if (paired_yield_committed)
                continue;

            for (int step = 1; step <= horizon; ++step)
            {
                location_counts[step][baseline_states[agent_id][step].location] += 1;
                const int from = baseline_states[agent_id][step - 1].location;
                const int to = baseline_states[agent_id][step].location;
                if (from != to)
                    edge_counts[step][edge_key(from, to)] += 1;
            }
            if (edge_conflict)
                rejected_edge += 1;
            else
                rejected_vertex += 1;
            continue;
        }

        for (int step = 0; step < horizon; ++step)
        {
            if (actions[agent_id][step] != proposal_segment[step])
            {
                changed_slots += 1;
                actions[agent_id][step] = proposal_segment[step];
            }
            baseline_states[agent_id][step + 1] = proposal_states[step + 1];
        }
        for (int step = 1; step <= horizon; ++step)
        {
            location_counts[step][proposal_states[step].location] += 1;
            const int from = proposal_states[step - 1].location;
            const int to = proposal_states[step].location;
            if (from != to)
                edge_counts[step][edge_key(from, to)] += 1;
        }
        baseline_score_sum += baseline_eval.score;
        proposal_score_sum += proposal_eval.score;
        applied += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_stable_candidates",
        stable_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_rejected_no_orientation",
        rejected_no_orientation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_rejected_no_score_gain",
        rejected_no_score_gain);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_rejected_vertex",
        rejected_vertex);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_rejected_edge",
        rejected_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_blocker_yield_candidates",
        blocker_yield_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_blocker_yield_applied",
        blocker_yield_applied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_blocker_yield_rejected",
        blocker_yield_rejected);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_changed_slots",
        changed_slots);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_baseline_score",
        baseline_score_sum);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_proposal_score",
        proposal_score_sum);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_short_segment_applied",
        applied);
    if (iron_post_window_final_leg_short_segment_stdout_enabled(env) &&
        (now % 100) == 0)
    {
        std::cout << "[LORR_IRON_SHORT_SEGMENT]"
                  << " timestep=" << now
                  << " horizon=" << horizon
                  << " candidates=" << candidates
                  << " stable_candidates=" << stable_candidates
                  << " no_orientation=" << rejected_no_orientation
                  << " no_score_gain=" << rejected_no_score_gain
                  << " rejected_vertex=" << rejected_vertex
                  << " rejected_edge=" << rejected_edge
                  << " blocker_yield_candidates=" << blocker_yield_candidates
                  << " blocker_yield_applied=" << blocker_yield_applied
                  << " blocker_yield_rejected=" << blocker_yield_rejected
                  << " changed_slots=" << changed_slots
                  << " baseline_score=" << baseline_score_sum
                  << " proposal_score=" << proposal_score_sum
                  << " applied=" << applied
                  << std::endl;
    }
    return applied;
}

bool iron_pre_fallback_final_leg_owner_subset_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_ENABLE",
        env_flag_enabled(
            "LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_ENABLE",
            false));
}

int iron_pre_fallback_final_leg_owner_subset_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_pre_fallback_final_leg_owner_subset_horizon(
    const SharedEnvironment& env,
    int min_plan_steps)
{
    int value = std::max(1, std::min(2, min_plan_steps));
    env_override_int(
        "LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_HORIZON",
        value);
    return std::max(1, std::min(4, value));
}

int iron_pre_fallback_final_leg_owner_subset_budget(
    const SharedEnvironment& env)
{
    int value = 128;
    env_override_int(
        "LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_BUDGET",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_pre_fallback_final_leg_owner_subset_min_distance(
    const SharedEnvironment& env)
{
    int value = 128;
    env_override_int(
        "LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_pre_fallback_final_leg_owner_subset_max_candidates(
    const SharedEnvironment& env)
{
    int value = 4096;
    env_override_int(
        "LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(50000, value));
}

bool iron_pre_fallback_final_leg_owner_subset_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_pre_fallback_final_leg_owner_subset_enabled(env) &&
           env_flag_enabled(
               "LORR_IRON_PRE_FALLBACK_FINAL_LEG_OWNER_SUBSET_STDOUT",
               false);
}

struct IronPreFallbackOwnerSubsetCandidate
{
    int agent_id = -1;
    int target_location = -1;
    int distance = 0;
    Action action = Action::W;
    State next_state;
};

bool try_iron_pre_fallback_final_leg_owner_subset(
    const SharedEnvironment& env,
    int min_plan_steps,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_pre_fallback_final_leg_owner_subset_enabled(env))
        return false;
    const int now = observed_timestep(env);
    if (now < iron_pre_fallback_final_leg_owner_subset_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_pre_fallback_final_leg_owner_subset_start_gate_skipped");
        return false;
    }

    const int horizon =
        iron_pre_fallback_final_leg_owner_subset_horizon(env, min_plan_steps);
    const int budget = iron_pre_fallback_final_leg_owner_subset_budget(env);
    if (budget <= 0 || horizon <= 0)
        return false;

    const int agent_count =
        std::min(
            static_cast<int>(env.curr_states.size()),
            static_cast<int>(env.curr_task_schedule.size()));
    if (agent_count <= 0)
        return false;

    std::unordered_map<int, int> occupied;
    occupied.reserve(agent_count * 2 + 1);
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
        occupied[env.curr_states[agent_id].location] += 1;

    std::vector<IronPreFallbackOwnerSubsetCandidate> candidates;
    candidates.reserve(std::min(
        iron_pre_fallback_final_leg_owner_subset_max_candidates(env),
        agent_count));
    const int min_distance =
        iron_pre_fallback_final_leg_owner_subset_min_distance(env);
    const int max_candidates =
        iron_pre_fallback_final_leg_owner_subset_max_candidates(env);
    int scanned = 0;
    int no_orientation = 0;
    int no_action = 0;
    int rejected_occupied_forward = 0;
    for (int agent_id = 0;
         agent_id < agent_count && scanned < max_candidates;
         ++agent_id)
    {
        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
            continue;

        scanned += 1;
        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (distance < min_distance || distance >= INT_MAX / 8)
            continue;
        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0)
        {
            no_orientation += 1;
            continue;
        }

        Action action = Action::W;
        State next_state = state;
        if (desired_orientation == state.orientation)
        {
            const int next_location =
                state.location +
                iron_post_window_lane_delta_for_orientation(
                    env,
                    desired_orientation);
            const int next_distance =
                large_instance_manhattan_distance(
                    env,
                    next_location,
                    target_location);
            if (next_location >= 0 &&
                next_location < static_cast<int>(env.map.size()) &&
                next_distance < distance &&
                DefaultPlanner::validateMove(
                    state.location,
                    next_location,
                    &env))
            {
                const auto occupied_it = occupied.find(next_location);
                if (occupied_it != occupied.end() && occupied_it->second > 0)
                {
                    rejected_occupied_forward += 1;
                    continue;
                }
                action = Action::FW;
                next_state = rollout_next_state_simple(state, action, env);
            }
        }
        else if ((state.orientation + 1) % 4 == desired_orientation)
        {
            action = Action::CR;
            next_state = rollout_next_state_simple(state, action, env);
        }
        else if ((state.orientation + 3) % 4 == desired_orientation)
        {
            action = Action::CCR;
            next_state = rollout_next_state_simple(state, action, env);
        }
        else
        {
            action = Action::CR;
            next_state = rollout_next_state_simple(state, action, env);
        }
        if (action == Action::W)
        {
            no_action += 1;
            continue;
        }
        candidates.push_back(
            IronPreFallbackOwnerSubsetCandidate{
                agent_id,
                target_location,
                distance,
                action,
                next_state});
    }

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const IronPreFallbackOwnerSubsetCandidate& lhs,
           const IronPreFallbackOwnerSubsetCandidate& rhs) {
            if (lhs.action != rhs.action)
                return lhs.action == Action::FW;
            if (lhs.distance != rhs.distance)
                return lhs.distance > rhs.distance;
            return lhs.agent_id < rhs.agent_id;
        });

    actions.assign(
        env.num_of_agents,
        std::vector<Action>(horizon, Action::W));
    std::unordered_set<int> reserved_next;
    reserved_next.reserve(std::min(budget, static_cast<int>(candidates.size())) * 2 + 1);
    std::unordered_set<std::uint64_t> accepted_edges;
    accepted_edges.reserve(reserved_next.bucket_count() + 1);
    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    int applied = 0;
    int forward = 0;
    int turn = 0;
    int rejected_next_reserved = 0;
    int rejected_reverse_edge = 0;
    for (const IronPreFallbackOwnerSubsetCandidate& candidate : candidates)
    {
        if (applied >= budget)
            break;
        if (candidate.agent_id < 0 || candidate.agent_id >= env.num_of_agents)
            continue;
        const State& state = env.curr_states[candidate.agent_id];
        const int next_location = candidate.next_state.location;
        if (reserved_next.find(next_location) != reserved_next.end())
        {
            rejected_next_reserved += 1;
            continue;
        }
        if (next_location != state.location)
        {
            const std::uint64_t reverse =
                edge_key(next_location, state.location);
            if (accepted_edges.find(reverse) != accepted_edges.end())
            {
                rejected_reverse_edge += 1;
                continue;
            }
            accepted_edges.insert(edge_key(state.location, next_location));
        }
        reserved_next.insert(next_location);
        actions[candidate.agent_id][0] = candidate.action;
        applied += 1;
        if (candidate.action == Action::FW)
            forward += 1;
        else
            turn += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_scanned",
        scanned);
    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_candidates",
        static_cast<int>(candidates.size()));
    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_no_orientation",
        no_orientation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_no_action",
        no_action);
    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_rejected_occupied_forward",
        rejected_occupied_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_rejected_next_reserved",
        rejected_next_reserved);
    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_rejected_reverse_edge",
        rejected_reverse_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_forward",
        forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_turn",
        turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_pre_fallback_final_leg_owner_subset_applied",
        applied);

    if (iron_pre_fallback_final_leg_owner_subset_stdout_enabled(env) &&
        (now % 100) == 0)
    {
        std::cout << "[LORR_IRON_PRE_FALLBACK_OWNER_SUBSET]"
                  << " timestep=" << now
                  << " horizon=" << horizon
                  << " budget=" << budget
                  << " scanned=" << scanned
                  << " candidates=" << static_cast<int>(candidates.size())
                  << " no_orientation=" << no_orientation
                  << " no_action=" << no_action
                  << " occupied_forward=" << rejected_occupied_forward
                  << " next_reserved=" << rejected_next_reserved
                  << " reverse_edge=" << rejected_reverse_edge
                  << " forward=" << forward
                  << " turn=" << turn
                  << " applied=" << applied
                  << std::endl;
    }
    return applied > 0;
}

bool iron_default_fallback_final_leg_owner_arbitration_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_ENABLE",
        env_flag_enabled(
            "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_ENABLE",
            false));
}

int iron_default_fallback_final_leg_owner_arbitration_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_default_fallback_final_leg_owner_arbitration_budget(
    const SharedEnvironment& env)
{
    int value = 128;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_BUDGET",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_default_fallback_final_leg_owner_arbitration_min_distance(
    const SharedEnvironment& env)
{
    int value = 96;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_default_fallback_final_leg_owner_arbitration_max_candidates(
    const SharedEnvironment& env)
{
    int value = 4096;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(50000, value));
}

int iron_default_fallback_final_leg_owner_arbitration_min_score_gain(
    const SharedEnvironment& env)
{
    int value = 4;
    env_override_int(
        "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_MIN_SCORE_GAIN",
        value);
    return std::max(0, std::min(10000, value));
}

bool iron_default_fallback_final_leg_owner_arbitration_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_default_fallback_final_leg_owner_arbitration_enabled(env) &&
           env_flag_enabled(
               "LORR_IRON_DEFAULT_FALLBACK_FINAL_LEG_OWNER_ARBITRATION_STDOUT",
               false);
}

struct IronDefaultFallbackOwnerArbitrationCandidate
{
    int agent_id = -1;
    int target_location = -1;
    int distance = 0;
    Action baseline_action = Action::W;
    Action proposal_action = Action::W;
    State baseline_next;
    State proposal_next;
    int baseline_score = 0;
    int proposal_score = 0;
};

int iron_default_fallback_final_leg_owner_arbitration_action_score(
    const SharedEnvironment& env,
    const State& state,
    int target_location,
    Action action)
{
    const int current_distance =
        large_instance_manhattan_distance(
            env,
            state.location,
            target_location);
    const State next_state = rollout_next_state_simple(state, action, env);
    const int next_distance =
        large_instance_manhattan_distance(
            env,
            next_state.location,
            target_location);
    int score = 0;
    if (current_distance < INT_MAX / 8 && next_distance < INT_MAX / 8)
        score += (current_distance - next_distance) * 16;
    if (action == Action::FW)
        score += 6;
    else if (action != Action::W)
        score += 2;
    else
        score -= 2;

    const int desired_orientation =
        iron_post_window_final_leg_desired_orientation(
            env,
            next_state,
            target_location);
    if (desired_orientation >= 0)
    {
        if (next_state.orientation == desired_orientation)
            score += 3;
        else if (state.orientation == desired_orientation)
            score += 1;
    }
    return score;
}

int apply_iron_default_fallback_final_leg_owner_arbitration(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_default_fallback_final_leg_owner_arbitration_enabled(env))
        return 0;
    const int now = observed_timestep(env);
    if (now <
        iron_default_fallback_final_leg_owner_arbitration_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_default_fallback_final_leg_owner_arbitration_start_gate_skipped");
        return 0;
    }

    const int budget =
        iron_default_fallback_final_leg_owner_arbitration_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return 0;

    std::unordered_map<int, int> planned_next_counts;
    planned_next_counts.reserve(agent_count * 2 + 1);
    std::unordered_set<std::uint64_t> planned_edges;
    planned_edges.reserve(agent_count * 2 + 1);
    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    std::vector<State> baseline_next_states(agent_count);
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        const Action baseline_action =
            actions[agent_id].empty() ? Action::W : actions[agent_id][0];
        const State next_state =
            rollout_next_state_simple(state, baseline_action, env);
        baseline_next_states[agent_id] = next_state;
        planned_next_counts[next_state.location] += 1;
        if (next_state.location != state.location)
            planned_edges.insert(edge_key(state.location, next_state.location));
    }

    std::vector<IronDefaultFallbackOwnerArbitrationCandidate> candidates;
    candidates.reserve(std::min(agent_count, budget * 4 + 1));
    const int min_distance =
        iron_default_fallback_final_leg_owner_arbitration_min_distance(env);
    const int max_candidates =
        iron_default_fallback_final_leg_owner_arbitration_max_candidates(env);
    const int min_score_gain =
        iron_default_fallback_final_leg_owner_arbitration_min_score_gain(env);
    int scanned = 0;
    int no_orientation = 0;
    int no_proposal = 0;
    int no_score_gain = 0;

    for (int agent_id = 0;
         agent_id < agent_count && scanned < max_candidates;
         ++agent_id)
    {
        if (actions[agent_id].empty())
            actions[agent_id].resize(1, Action::W);

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
            continue;

        scanned += 1;
        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (distance < min_distance || distance >= INT_MAX / 8)
            continue;

        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0)
        {
            no_orientation += 1;
            continue;
        }

        Action proposal_action = Action::W;
        if (desired_orientation == state.orientation)
        {
            const int next_location =
                state.location +
                iron_post_window_lane_delta_for_orientation(
                    env,
                    desired_orientation);
            const int next_distance =
                large_instance_manhattan_distance(
                    env,
                    next_location,
                    target_location);
            if (next_location >= 0 &&
                next_location < static_cast<int>(env.map.size()) &&
                next_distance < distance &&
                DefaultPlanner::validateMove(
                    state.location,
                    next_location,
                    &env))
            {
                proposal_action = Action::FW;
            }
        }
        else if ((state.orientation + 1) % 4 == desired_orientation)
        {
            proposal_action = Action::CR;
        }
        else if ((state.orientation + 3) % 4 == desired_orientation)
        {
            proposal_action = Action::CCR;
        }
        else
        {
            proposal_action = Action::CR;
        }
        if (proposal_action == Action::W ||
            proposal_action == actions[agent_id][0])
        {
            no_proposal += 1;
            continue;
        }

        const int baseline_score =
            iron_default_fallback_final_leg_owner_arbitration_action_score(
                env,
                state,
                target_location,
                actions[agent_id][0]);
        const int proposal_score =
            iron_default_fallback_final_leg_owner_arbitration_action_score(
                env,
                state,
                target_location,
                proposal_action);
        if (proposal_score < baseline_score + min_score_gain)
        {
            no_score_gain += 1;
            continue;
        }

        candidates.push_back(
            IronDefaultFallbackOwnerArbitrationCandidate{
                agent_id,
                target_location,
                distance,
                actions[agent_id][0],
                proposal_action,
                baseline_next_states[agent_id],
                rollout_next_state_simple(state, proposal_action, env),
                baseline_score,
                proposal_score});
    }

    std::sort(
        candidates.begin(),
        candidates.end(),
        [](const IronDefaultFallbackOwnerArbitrationCandidate& lhs,
           const IronDefaultFallbackOwnerArbitrationCandidate& rhs) {
            const int lhs_gain = lhs.proposal_score - lhs.baseline_score;
            const int rhs_gain = rhs.proposal_score - rhs.baseline_score;
            if (lhs_gain != rhs_gain)
                return lhs_gain > rhs_gain;
            if (lhs.proposal_action != rhs.proposal_action)
                return lhs.proposal_action == Action::FW;
            if (lhs.distance != rhs.distance)
                return lhs.distance > rhs.distance;
            return lhs.agent_id < rhs.agent_id;
        });

    int applied = 0;
    int forward = 0;
    int turn = 0;
    int rejected_vertex = 0;
    int rejected_reverse_edge = 0;
    int baseline_score_sum = 0;
    int proposal_score_sum = 0;
    for (const auto& candidate : candidates)
    {
        if (applied >= budget)
            break;
        const int agent_id = candidate.agent_id;
        const State& state = env.curr_states[agent_id];
        const int baseline_location = candidate.baseline_next.location;
        const int proposal_location = candidate.proposal_next.location;

        planned_next_counts[baseline_location] -= 1;
        if (baseline_location != state.location)
            planned_edges.erase(edge_key(state.location, baseline_location));

        bool conflict = false;
        const auto next_it = planned_next_counts.find(proposal_location);
        if (next_it != planned_next_counts.end() && next_it->second > 0)
        {
            conflict = true;
            rejected_vertex += 1;
        }
        if (!conflict && proposal_location != state.location)
        {
            const auto reverse_it =
                planned_edges.find(edge_key(proposal_location, state.location));
            if (reverse_it != planned_edges.end())
            {
                conflict = true;
                rejected_reverse_edge += 1;
            }
        }

        if (conflict)
        {
            planned_next_counts[baseline_location] += 1;
            if (baseline_location != state.location)
                planned_edges.insert(edge_key(state.location, baseline_location));
            continue;
        }

        actions[agent_id][0] = candidate.proposal_action;
        planned_next_counts[proposal_location] += 1;
        if (proposal_location != state.location)
            planned_edges.insert(edge_key(state.location, proposal_location));
        baseline_next_states[agent_id] = candidate.proposal_next;
        baseline_score_sum += candidate.baseline_score;
        proposal_score_sum += candidate.proposal_score;
        applied += 1;
        if (candidate.proposal_action == Action::FW)
            forward += 1;
        else
            turn += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_scanned",
        scanned);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_candidates",
        static_cast<int>(candidates.size()));
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_no_orientation",
        no_orientation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_no_proposal",
        no_proposal);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_no_score_gain",
        no_score_gain);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_rejected_vertex",
        rejected_vertex);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_rejected_reverse_edge",
        rejected_reverse_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_forward",
        forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_turn",
        turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_baseline_score",
        baseline_score_sum);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_proposal_score",
        proposal_score_sum);
    LORR_PROFILE_ADD(
        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_applied",
        applied);

    if (iron_default_fallback_final_leg_owner_arbitration_stdout_enabled(env) &&
        (now % 100) == 0)
    {
        std::cout << "[LORR_IRON_OWNER_ARBITRATION]"
                  << " timestep=" << now
                  << " budget=" << budget
                  << " scanned=" << scanned
                  << " candidates=" << static_cast<int>(candidates.size())
                  << " no_orientation=" << no_orientation
                  << " no_proposal=" << no_proposal
                  << " no_score_gain=" << no_score_gain
                  << " rejected_vertex=" << rejected_vertex
                  << " rejected_reverse_edge=" << rejected_reverse_edge
                  << " forward=" << forward
                  << " turn=" << turn
                  << " baseline_score=" << baseline_score_sum
                  << " proposal_score=" << proposal_score_sum
                  << " applied=" << applied
                  << std::endl;
    }
    return applied;
}

int apply_iron_post_window_final_leg_local_rhpp(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_final_leg_local_rhpp_enabled(env))
        return 0;
    if (!CombinedTrackGuidance::available())
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_local_rhpp_guidance_unavailable");
        return 0;
    }
    if (observed_timestep(env) <
        iron_post_window_final_leg_local_rhpp_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_local_rhpp_start_gate_skipped");
        return 0;
    }

    const int budget = iron_post_window_final_leg_local_rhpp_budget(env);
    if (budget <= 0 || actions.empty())
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    std::unordered_map<int, int> occupant_by_location;
    occupant_by_location.reserve(env.curr_states.size() * 2 + 1);
    std::set<int> reserved_locations;
    std::set<std::pair<int, int>> accepted_edges;
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const State& state = env.curr_states[agent_id];
        occupant_by_location[state.location] = agent_id;
        reserved_locations.insert(state.location);
        const Action action =
            actions[agent_id].empty() ? Action::W : actions[agent_id][0];
        const State next_state = rollout_next_state_simple(state, action, env);
        if (next_state.location != state.location)
            accepted_edges.emplace(state.location, next_state.location);
    }

    const int min_distance =
        iron_post_window_final_leg_local_rhpp_min_distance(env);
    const int max_candidates =
        iron_post_window_final_leg_local_rhpp_max_candidates(env);
    const int option_limit =
        iron_post_window_final_leg_local_rhpp_option_limit(env);
    const bool require_forward_request =
        iron_post_window_final_leg_local_rhpp_require_forward_request(env);
    const bool sparse_mode = false;
    std::unordered_map<int, int> next_request_counts;

    int candidates = 0;
    int blocked_candidates = 0;
    int solver_failures = 0;
    int no_gain = 0;
    int applied_clusters = 0;
    int applied_agents = 0;
    for (int agent_id = 0;
         agent_id < agent_count &&
         candidates < max_candidates &&
         applied_clusters < budget;
         ++agent_id)
    {
        if (actions[agent_id].empty() || actions[agent_id][0] != Action::W)
            continue;

        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
            continue;

        const State& state = env.curr_states[agent_id];
        const int target_location = task.locations[task.idx_next_loc];
        const int distance =
            large_instance_manhattan_distance(
                env,
                state.location,
                target_location);
        if (distance < min_distance)
            continue;

        const int desired_orientation =
            iron_post_window_final_leg_desired_orientation(
                env,
                state,
                target_location);
        if (desired_orientation < 0)
            continue;
        const int next_location =
            state.location +
            iron_post_window_lane_delta_for_orientation(
                env,
                desired_orientation);
        Action base_action = Action::W;
        if (!try_resolve_action_for_next_location(
                state,
                next_location,
                env,
                base_action) ||
            base_action == Action::W)
        {
            continue;
        }
        if (require_forward_request && base_action != Action::FW)
            continue;

        candidates += 1;
        const auto occupant_it = occupant_by_location.find(next_location);
        if (occupant_it == occupant_by_location.end())
            continue;
        const int blocker_id = occupant_it->second;
        if (blocker_id == agent_id ||
            blocker_id < 0 ||
            blocker_id >= agent_count ||
            actions[blocker_id].empty() ||
            actions[blocker_id][0] != Action::W)
        {
            continue;
        }
        blocked_candidates += 1;

        std::vector<LocalClusterAgent> cluster;
        LocalClusterAgent requester;
        requester.agent_id = agent_id;
        requester.goal_location = target_location;
        requester.lower_bound = distance;
        requester.next_location = next_location;
        requester.next_conflict = 2;
        requester.base_action = base_action;
        requester.requested_forward = base_action == Action::FW;
        requester.dependency_target = true;
        cluster.push_back(requester);

        LocalClusterAgent blocker;
        blocker.agent_id = blocker_id;
        blocker.goal_location = iron_post_window_agent_goal_location(env, blocker_id);
        if (blocker.goal_location < 0)
            blocker.goal_location = env.curr_states[blocker_id].location;
        blocker.lower_bound =
            large_instance_manhattan_distance(
                env,
                env.curr_states[blocker_id].location,
                blocker.goal_location);
        if (blocker.lower_bound >= INT_MAX / 8)
            blocker.lower_bound = 0;
        blocker.next_location = env.curr_states[blocker_id].location;
        blocker.next_conflict = 1;
        blocker.base_action = Action::W;
        blocker.requested_forward = false;
        blocker.yield_priority = true;
        cluster.push_back(blocker);

        std::set<int> cluster_reserved = reserved_locations;
        std::set<std::pair<int, int>> cluster_edges = accepted_edges;
        for (const LocalClusterAgent& cluster_agent : cluster)
        {
            const State& cluster_state = env.curr_states[cluster_agent.agent_id];
            cluster_reserved.erase(cluster_state.location);
            const Action planned_action =
                actions[cluster_agent.agent_id].empty()
                    ? Action::W
                    : actions[cluster_agent.agent_id][0];
            const State planned_next =
                rollout_next_state_simple(cluster_state, planned_action, env);
            if (planned_next.location != cluster_state.location)
                cluster_edges.erase(
                    std::make_pair(cluster_state.location, planned_next.location));
        }

        const LocalClusterShadowEvaluation baseline =
            evaluate_local_cluster_baseline(
                cluster,
                env.curr_states,
                env,
                cluster_reserved,
                cluster_edges);
        std::unordered_map<int, LocalActionOption> solution;
        if (!solve_local_cluster_joint_step(
                cluster,
                env.curr_states,
                env,
                sparse_mode,
                next_request_counts,
                cluster_reserved,
                cluster_edges,
                solution,
                &baseline,
                2,
                option_limit))
        {
            solver_failures += 1;
            continue;
        }
        const LocalClusterShadowEvaluation repaired =
            evaluate_local_cluster_solution(cluster, solution);
        if (repaired.accepted_forward <= baseline.accepted_forward ||
            repaired.blocked_forward > baseline.blocked_forward ||
            repaired.actionful < baseline.actionful)
        {
            no_gain += 1;
            continue;
        }

        for (const auto& [patched_agent_id, option] : solution)
        {
            actions[patched_agent_id][0] = option.action;
            applied_agents += 1;
        }
        applied_clusters += 1;
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_local_rhpp_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_local_rhpp_blocked_candidates",
        blocked_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_local_rhpp_solver_failures",
        solver_failures);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_local_rhpp_no_gain",
        no_gain);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_local_rhpp_applied_clusters",
        applied_clusters);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_local_rhpp_applied_agents",
        applied_agents);
    if (iron_post_window_final_leg_local_rhpp_stdout_enabled(env) &&
        (observed_timestep(env) % 100) == 0)
    {
        std::cout << "[LORR_IRON_LOCAL_RHPP]"
                  << " timestep=" << observed_timestep(env)
                  << " budget=" << budget
                  << " min_distance=" << min_distance
                  << " max_candidates=" << max_candidates
                  << " option_limit=" << option_limit
                  << " require_forward="
                  << (require_forward_request ? 1 : 0)
                  << " candidates=" << candidates
                  << " blocked_candidates=" << blocked_candidates
                  << " solver_failures=" << solver_failures
                  << " no_gain=" << no_gain
                  << " applied_clusters=" << applied_clusters
                  << " applied_agents=" << applied_agents
                  << std::endl;
    }
    return applied_clusters;
}

bool iron_post_window_final_leg_greedy_rollout_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_ENABLE",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_ENABLE",
            false));
}

int iron_post_window_final_leg_greedy_rollout_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_final_leg_greedy_rollout_horizon_cap(
    const SharedEnvironment& env)
{
    int value = 0;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_HORIZON_CAP",
        value);
    return std::max(0, std::min(64, value));
}

int iron_post_window_final_leg_greedy_rollout_min_distance(
    const SharedEnvironment& env)
{
    int value = 64;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_final_leg_greedy_rollout_max_agents(
    const SharedEnvironment& env)
{
    int value = 4096;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MAX_AGENTS",
        value);
    return std::max(0, std::min(50000, value));
}

int iron_post_window_final_leg_greedy_rollout_max_actions_per_step(
    const SharedEnvironment& env)
{
    int value = 2048;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MAX_ACTIONS_PER_STEP",
        value);
    return std::max(0, std::min(50000, value));
}

int iron_post_window_final_leg_greedy_rollout_max_forwards_per_step(
    const SharedEnvironment& env)
{
    int value = 2048;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MAX_FORWARDS_PER_STEP",
        value);
    return std::max(0, std::min(50000, value));
}

int iron_post_window_final_leg_greedy_rollout_max_turns_per_step(
    const SharedEnvironment& env)
{
    int value = 2048;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MAX_TURNS_PER_STEP",
        value);
    return std::max(0, std::min(50000, value));
}

int iron_post_window_final_leg_greedy_rollout_min_total_nonwait(
    const SharedEnvironment& env)
{
    int value = 128;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MIN_TOTAL_NONWAIT",
        value);
    return std::max(0, std::min(50000, value));
}

int iron_post_window_final_leg_greedy_rollout_min_total_forward(
    const SharedEnvironment& env)
{
    int value = 1;
    env_override_int(
        "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_MIN_TOTAL_FORWARD",
        value);
    return std::max(0, std::min(50000, value));
}

bool iron_post_window_final_leg_greedy_rollout_long_first(
    const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_LONG_FIRST",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_FINAL_LEG_GREEDY_ROLLOUT_LONG_FIRST",
            false));
}

bool try_iron_post_window_final_leg_greedy_rollout(
    const SharedEnvironment& env,
    int min_plan_steps,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_final_leg_greedy_rollout_enabled(env))
        return false;
    const int now = observed_timestep(env);
    if (now < iron_post_window_final_leg_greedy_rollout_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_greedy_rollout_start_gate_skipped");
        return false;
    }

    const int agent_count =
        std::min(
            env.num_of_agents,
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return false;

    const int configured_horizon =
        iron_post_window_final_leg_greedy_rollout_horizon_cap(env);
    const int horizon =
        std::max(
            1,
            configured_horizon > 0
                ? std::min(std::max(1, min_plan_steps), configured_horizon)
                : std::max(1, min_plan_steps));
    const int min_distance =
        iron_post_window_final_leg_greedy_rollout_min_distance(env);
    const int max_agents =
        iron_post_window_final_leg_greedy_rollout_max_agents(env);
    const int max_actions_per_step =
        iron_post_window_final_leg_greedy_rollout_max_actions_per_step(env);
    const int max_forwards_per_step =
        iron_post_window_final_leg_greedy_rollout_max_forwards_per_step(env);
    const int max_turns_per_step =
        iron_post_window_final_leg_greedy_rollout_max_turns_per_step(env);
    if (max_agents <= 0 || max_actions_per_step <= 0 ||
        (max_forwards_per_step <= 0 && max_turns_per_step <= 0))
    {
        return false;
    }

    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };
    const auto final_leg_target = [&](int agent_id) -> int {
        if (agent_id < 0 ||
            agent_id >= static_cast<int>(env.curr_task_schedule.size()))
        {
            return -1;
        }
        const int task_id = env.curr_task_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            return -1;
        const Task& task = task_it->second;
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
            return -1;
        return task.locations[task.idx_next_loc];
    };

    actions.assign(
        env.num_of_agents,
        std::vector<Action>(horizon, Action::W));
    std::vector<State> simulated_states(
        env.curr_states.begin(),
        env.curr_states.begin() + agent_count);

    int selected_candidates = 0;
    int skipped_no_target = 0;
    int skipped_near_target = 0;
    int skipped_no_orientation = 0;
    int rejected_blocked = 0;
    int rejected_no_progress = 0;
    int total_forward = 0;
    int total_turn = 0;

    for (int step = 0; step < horizon; ++step)
    {
        std::unordered_set<int> reserved_locations;
        reserved_locations.reserve(agent_count * 2 + 1);
        for (int agent_id = 0; agent_id < agent_count; ++agent_id)
            reserved_locations.insert(simulated_states[agent_id].location);
        std::unordered_set<std::uint64_t> accepted_edges;
        accepted_edges.reserve(agent_count * 2 + 1);

        std::vector<std::pair<int, int>> candidates;
        candidates.reserve(std::min(agent_count, max_agents));
        for (int agent_id = 0;
             agent_id < agent_count &&
             static_cast<int>(candidates.size()) < max_agents;
             ++agent_id)
        {
            const int target_location = final_leg_target(agent_id);
            if (target_location < 0)
            {
                skipped_no_target += 1;
                continue;
            }
            const State& state = simulated_states[agent_id];
            const int distance =
                large_instance_manhattan_distance(
                    env,
                    state.location,
                    target_location);
            if (distance < min_distance)
            {
                skipped_near_target += 1;
                continue;
            }
            candidates.emplace_back(agent_id, distance);
        }
        if (iron_post_window_final_leg_greedy_rollout_long_first(env))
        {
            std::stable_sort(
                candidates.begin(),
                candidates.end(),
                [](const auto& lhs, const auto& rhs) {
                    return lhs.second > rhs.second;
                });
        }

        std::vector<State> next_states = simulated_states;
        int step_actions = 0;
        int step_forwards = 0;
        int step_turns = 0;
        for (const auto& candidate : candidates)
        {
            if (step_actions >= max_actions_per_step)
                break;
            const int agent_id = candidate.first;
            const int target_location = final_leg_target(agent_id);
            if (target_location < 0)
                continue;

            const State& state = simulated_states[agent_id];
            const int current_distance =
                large_instance_manhattan_distance(
                    env,
                    state.location,
                    target_location);
            const int desired_orientation =
                iron_post_window_final_leg_desired_orientation(
                    env,
                    state,
                    target_location);
            if (desired_orientation < 0)
            {
                skipped_no_orientation += 1;
                continue;
            }

            if (state.orientation == desired_orientation &&
                step_forwards < max_forwards_per_step)
            {
                const int next_location =
                    state.location +
                    iron_post_window_lane_delta_for_orientation(
                        env,
                        desired_orientation);
                if (next_location < 0 ||
                    next_location >= static_cast<int>(env.map.size()) ||
                    !DefaultPlanner::validateMove(
                        state.location,
                        next_location,
                        &env))
                {
                    rejected_no_progress += 1;
                    continue;
                }
                const int next_distance =
                    large_instance_manhattan_distance(
                        env,
                        next_location,
                        target_location);
                if (next_distance >= current_distance)
                {
                    rejected_no_progress += 1;
                    continue;
                }
                reserved_locations.erase(state.location);
                const bool vertex_blocked =
                    reserved_locations.find(next_location) !=
                    reserved_locations.end();
                const bool edge_blocked =
                    accepted_edges.find(
                        edge_key(next_location, state.location)) !=
                    accepted_edges.end();
                if (vertex_blocked || edge_blocked)
                {
                    reserved_locations.insert(state.location);
                    rejected_blocked += 1;
                    continue;
                }
                actions[agent_id][step] = Action::FW;
                next_states[agent_id] =
                    rollout_next_state_simple(state, Action::FW, env);
                reserved_locations.insert(next_location);
                accepted_edges.insert(edge_key(state.location, next_location));
                step_actions += 1;
                step_forwards += 1;
                total_forward += 1;
                selected_candidates += 1;
                continue;
            }

            if (step_turns >= max_turns_per_step)
                continue;
            Action turn_action = Action::W;
            if ((state.orientation + 1) % 4 == desired_orientation)
                turn_action = Action::CR;
            else if ((state.orientation + 3) % 4 == desired_orientation)
                turn_action = Action::CCR;
            else
            {
                skipped_no_orientation += 1;
                continue;
            }

            const int forward_location =
                state.location +
                iron_post_window_lane_delta_for_orientation(
                    env,
                    desired_orientation);
            if (forward_location < 0 ||
                forward_location >= static_cast<int>(env.map.size()) ||
                !DefaultPlanner::validateMove(
                    state.location,
                    forward_location,
                    &env))
            {
                rejected_no_progress += 1;
                continue;
            }
            const int forward_distance =
                large_instance_manhattan_distance(
                    env,
                    forward_location,
                    target_location);
            if (forward_distance >= current_distance)
            {
                rejected_no_progress += 1;
                continue;
            }
            actions[agent_id][step] = turn_action;
            next_states[agent_id] =
                rollout_next_state_simple(state, turn_action, env);
            step_actions += 1;
            step_turns += 1;
            total_turn += 1;
            selected_candidates += 1;
        }

        simulated_states.swap(next_states);
    }

    const int total_nonwait = total_forward + total_turn;
    const int min_total_nonwait =
        iron_post_window_final_leg_greedy_rollout_min_total_nonwait(env);
    const int min_total_forward =
        iron_post_window_final_leg_greedy_rollout_min_total_forward(env);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_horizon",
        horizon);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_selected",
        selected_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_forward",
        total_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_turn",
        total_turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_skipped_no_target",
        skipped_no_target);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_skipped_near_target",
        skipped_near_target);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_skipped_no_orientation",
        skipped_no_orientation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_rejected_blocked",
        rejected_blocked);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_rejected_no_progress",
        rejected_no_progress);

    if (total_nonwait < min_total_nonwait ||
        total_forward < min_total_forward)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_final_leg_greedy_rollout_rejected_low_yield");
        return false;
    }
    LORR_PROFILE_COUNT(
        "combined.planner.iron_post_window_final_leg_greedy_rollout_used");
    return true;
}

bool iron_post_window_multi_traffic_greedy_overlay_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_planner_instance(env))
        return false;
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_ENABLE",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_ENABLE",
            false));
}

int iron_post_window_multi_traffic_greedy_overlay_start_timestep(
    const SharedEnvironment& env)
{
    int value = 500;
    env_override_int(
        "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_START_TIMESTEP",
        value);
    return std::max(0, value);
}

int iron_post_window_multi_traffic_greedy_overlay_horizon_cap(
    const SharedEnvironment& env)
{
    int value = 3;
    env_override_int(
        "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_HORIZON_CAP",
        value);
    return std::max(1, std::min(16, value));
}

int iron_post_window_multi_traffic_greedy_overlay_max_agents(
    const SharedEnvironment& env)
{
    int value = 512;
    env_override_int(
        "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_MAX_AGENTS",
        value);
    return std::max(0, std::min(10000, value));
}

int iron_post_window_multi_traffic_greedy_overlay_max_actions_per_step(
    const SharedEnvironment& env)
{
    int value = 256;
    env_override_int(
        "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_MAX_ACTIONS_PER_STEP",
        value);
    return std::max(0, std::min(10000, value));
}

int iron_post_window_multi_traffic_greedy_overlay_min_distance(
    const SharedEnvironment& env)
{
    int value = 16;
    env_override_int(
        "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_post_window_multi_traffic_greedy_overlay_min_total_nonwait(
    const SharedEnvironment& env)
{
    int value = 1;
    env_override_int(
        "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_MIN_TOTAL_NONWAIT",
        value);
    return std::max(0, std::min(10000, value));
}

bool iron_post_window_multi_traffic_greedy_overlay_wait_only(
    const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_WAIT_ONLY",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_WAIT_ONLY",
            true));
}

bool iron_post_window_multi_traffic_greedy_overlay_long_first(
    const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_LONG_FIRST",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_LONG_FIRST",
            false));
}

bool iron_post_window_multi_traffic_greedy_overlay_allow_turns(
    const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_ALLOW_TURNS",
        env_flag_enabled(
            "LORR_IRON_POST_WINDOW_MULTI_TRAFFIC_GREEDY_OVERLAY_ALLOW_TURNS",
            true));
}

int iron_post_window_any_leg_target(
    const SharedEnvironment& env,
    int agent_id)
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(env.curr_task_schedule.size()))
    {
        return -1;
    }
    const int task_id = env.curr_task_schedule[agent_id];
    const auto task_it = env.task_pool.find(task_id);
    if (task_id < 0 || task_it == env.task_pool.end())
        return -1;
    const Task& task = task_it->second;
    if (task.idx_next_loc < 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return -1;
    }
    return task.locations[task.idx_next_loc];
}

int apply_iron_post_window_multi_traffic_greedy_overlay(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!iron_post_window_multi_traffic_greedy_overlay_enabled(env))
        return 0;
    if (observed_timestep(env) <
        iron_post_window_multi_traffic_greedy_overlay_start_timestep(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_multi_traffic_greedy_overlay_start_gate_skipped");
        return 0;
    }

    const int agent_count =
        std::min(
            static_cast<int>(actions.size()),
            std::min(
                static_cast<int>(env.curr_states.size()),
                static_cast<int>(env.curr_task_schedule.size())));
    if (agent_count <= 0)
        return 0;
    const int horizon =
        std::max(
            1,
            std::min(
                iron_post_window_multi_traffic_greedy_overlay_horizon_cap(env),
                static_cast<int>(actions[0].size())));
    const int max_agents =
        iron_post_window_multi_traffic_greedy_overlay_max_agents(env);
    const int max_actions_per_step =
        iron_post_window_multi_traffic_greedy_overlay_max_actions_per_step(env);
    if (max_agents <= 0 || max_actions_per_step <= 0)
        return 0;

    const int min_distance =
        iron_post_window_multi_traffic_greedy_overlay_min_distance(env);
    const bool wait_only =
        iron_post_window_multi_traffic_greedy_overlay_wait_only(env);
    const bool allow_turns =
        iron_post_window_multi_traffic_greedy_overlay_allow_turns(env);
    std::vector<std::pair<int, int>> selected_agents;
    selected_agents.reserve(std::min(agent_count, max_agents));
    std::vector<char> selected(agent_count, 0);
    int no_target = 0;
    int near_target = 0;
    int baseline_nonwait = 0;
    for (int agent_id = 0;
         agent_id < agent_count &&
         static_cast<int>(selected_agents.size()) < max_agents;
         ++agent_id)
    {
        if (actions[agent_id].empty())
            continue;
        if (wait_only && actions[agent_id][0] != Action::W)
        {
            baseline_nonwait += 1;
            continue;
        }
        const int target = iron_post_window_any_leg_target(env, agent_id);
        if (target < 0)
        {
            no_target += 1;
            continue;
        }
        const int distance =
            large_instance_manhattan_distance(
                env,
                env.curr_states[agent_id].location,
                target);
        if (distance < min_distance)
        {
            near_target += 1;
            continue;
        }
        selected[agent_id] = 1;
        selected_agents.emplace_back(agent_id, distance);
    }
    if (iron_post_window_multi_traffic_greedy_overlay_long_first(env))
    {
        std::stable_sort(
            selected_agents.begin(),
            selected_agents.end(),
            [](const auto& lhs, const auto& rhs) {
                return lhs.second > rhs.second;
            });
    }

    const auto edge_key = [](int from, int to) {
        return (static_cast<std::uint64_t>(
                    static_cast<std::uint32_t>(from))
                << 32) ^
               static_cast<std::uint64_t>(
                   static_cast<std::uint32_t>(to));
    };

    std::vector<State> simulated_states(
        env.curr_states.begin(),
        env.curr_states.begin() + agent_count);
    int applied = 0;
    int applied_forward = 0;
    int applied_turn = 0;
    int rejected_blocked = 0;
    int rejected_no_progress = 0;
    int rejected_not_wait = 0;
    int rejected_no_orientation = 0;

    for (int step = 0; step < horizon; ++step)
    {
        std::unordered_map<int, int> reserved_counts;
        reserved_counts.reserve(agent_count * 2 + 1);
        std::unordered_set<std::uint64_t> accepted_edges;
        accepted_edges.reserve(agent_count * 2 + 1);
        std::vector<State> next_states = simulated_states;

        for (int agent_id = 0; agent_id < agent_count; ++agent_id)
        {
            const Action baseline_action =
                step < static_cast<int>(actions[agent_id].size())
                    ? actions[agent_id][step]
                    : Action::W;
            if (selected[agent_id])
            {
                reserved_counts[simulated_states[agent_id].location] += 1;
                next_states[agent_id] = simulated_states[agent_id];
                continue;
            }
            const State baseline_next =
                rollout_next_state_simple(
                    simulated_states[agent_id],
                    baseline_action,
                    env);
            next_states[agent_id] = baseline_next;
            reserved_counts[baseline_next.location] += 1;
            if (baseline_next.location != simulated_states[agent_id].location)
            {
                accepted_edges.insert(
                    edge_key(
                        simulated_states[agent_id].location,
                        baseline_next.location));
            }
        }

        int step_actions = 0;
        for (const auto& selected_agent : selected_agents)
        {
            if (step_actions >= max_actions_per_step)
                break;
            const int agent_id = selected_agent.first;
            if (agent_id < 0 || agent_id >= agent_count)
                continue;
            if (step >= static_cast<int>(actions[agent_id].size()))
                continue;
            if (wait_only && actions[agent_id][step] != Action::W)
            {
                rejected_not_wait += 1;
                continue;
            }
            const int target = iron_post_window_any_leg_target(env, agent_id);
            if (target < 0)
                continue;
            const State& state = simulated_states[agent_id];
            const int current_distance =
                large_instance_manhattan_distance(
                    env,
                    state.location,
                    target);
            if (current_distance < min_distance)
                continue;
            const int desired =
                iron_post_window_final_leg_desired_orientation(
                    env,
                    state,
                    target);
            if (desired < 0)
            {
                rejected_no_orientation += 1;
                continue;
            }

            Action chosen_action = Action::W;
            int next_location = state.location;
            if (state.orientation == desired)
            {
                next_location =
                    state.location +
                    iron_post_window_lane_delta_for_orientation(env, desired);
                if (next_location < 0 ||
                    next_location >= static_cast<int>(env.map.size()) ||
                    !DefaultPlanner::validateMove(
                        state.location,
                        next_location,
                        &env))
                {
                    rejected_no_progress += 1;
                    continue;
                }
                const int next_distance =
                    large_instance_manhattan_distance(
                        env,
                        next_location,
                        target);
                if (next_distance >= current_distance)
                {
                    rejected_no_progress += 1;
                    continue;
                }
                chosen_action = Action::FW;
            }
            else if ((state.orientation + 1) % 4 == desired)
            {
                if (!allow_turns)
                {
                    rejected_no_orientation += 1;
                    continue;
                }
                chosen_action = Action::CR;
            }
            else if ((state.orientation + 3) % 4 == desired)
            {
                if (!allow_turns)
                {
                    rejected_no_orientation += 1;
                    continue;
                }
                chosen_action = Action::CCR;
            }
            else
            {
                rejected_no_orientation += 1;
                continue;
            }

            if (chosen_action == Action::FW)
            {
                auto current_count = reserved_counts.find(state.location);
                if (current_count != reserved_counts.end() &&
                    current_count->second > 0)
                {
                    current_count->second -= 1;
                }
                const auto target_count = reserved_counts.find(next_location);
                const bool vertex_blocked =
                    target_count != reserved_counts.end() &&
                    target_count->second > 0;
                const bool edge_blocked =
                    accepted_edges.find(edge_key(next_location, state.location)) !=
                    accepted_edges.end();
                if (vertex_blocked || edge_blocked)
                {
                    reserved_counts[state.location] += 1;
                    rejected_blocked += 1;
                    continue;
                }
                actions[agent_id][step] = Action::FW;
                next_states[agent_id] =
                    rollout_next_state_simple(state, Action::FW, env);
                reserved_counts[next_location] += 1;
                accepted_edges.insert(edge_key(state.location, next_location));
                applied_forward += 1;
            }
            else
            {
                actions[agent_id][step] = chosen_action;
                next_states[agent_id] =
                    rollout_next_state_simple(state, chosen_action, env);
                applied_turn += 1;
            }
            step_actions += 1;
            applied += 1;
        }

        simulated_states.swap(next_states);
    }

    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_selected_agents",
        static_cast<int>(selected_agents.size()));
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_applied",
        applied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_forward",
        applied_forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_turn",
        applied_turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_no_target",
        no_target);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_near_target",
        near_target);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_baseline_nonwait",
        baseline_nonwait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_rejected_blocked",
        rejected_blocked);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_rejected_no_progress",
        rejected_no_progress);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_rejected_not_wait",
        rejected_not_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_rejected_no_orientation",
        rejected_no_orientation);

    if (applied <
        iron_post_window_multi_traffic_greedy_overlay_min_total_nonwait(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_post_window_multi_traffic_greedy_overlay_rejected_low_yield");
        return 0;
    }
    return applied;
}


int compute_prewarm_budget(std::size_t active_agents, int time_limit, int min_plan_steps)
{
    if (active_agents == 0 || time_limit <= DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE)
        return 0;

    int budget = std::max(8, std::min(64, std::max(1, min_plan_steps) * 8));
    if (time_limit < 100)
        budget = std::min(budget, 8);
    else if (time_limit < 250)
        budget = std::min(budget, 16);
    else if (time_limit < 500)
        budget = std::min(budget, 32);

    return std::min<int>(static_cast<int>(active_agents), budget);
}

} // namespace

void prewarm_planner_heuristics(SharedEnvironment& env, int time_limit, int min_plan_steps)
{
    LORR_PROFILE_SCOPE("combined.planner.prewarm_heuristics");
    std::vector<PlannerFrontierCandidate> frontier = collect_active_frontier(env);
    LORR_PROFILE_ADD("combined.planner.active_frontier_agents", frontier.size());
    if (frontier.empty())
        return;

    std::vector<int> unique_goals;
    std::vector<int> agent_locations;
    std::vector<int> agent_goal_indices;
    std::unordered_map<int, int> goal_to_index;
    unique_goals.reserve(frontier.size());
    agent_locations.reserve(frontier.size());
    agent_goal_indices.reserve(frontier.size());
    for (PlannerFrontierCandidate& candidate : frontier)
    {
        auto [it, inserted] =
            goal_to_index.emplace(candidate.goal_location, static_cast<int>(unique_goals.size()));
        if (inserted)
        {
            unique_goals.push_back(candidate.goal_location);
        }
        candidate.goal_index = it->second;
        agent_locations.push_back(candidate.agent_location);
        agent_goal_indices.push_back(candidate.goal_index);
    }

    if (planner_frontier_score_enabled())
    {
        CombinedTrackCuda::PlannerPathBatch batched_paths;
        if (CombinedTrackCuda::get_cached_guided_path_batch(
                agent_locations, unique_goals, agent_goal_indices, batched_paths))
        {
            LORR_PROFILE_COUNT("combined.planner.guided_path_cache_hits");
        }
        else
        {
            batched_paths = CombinedTrackCuda::batch_plan_guided_paths(
                env, agent_locations, unique_goals, agent_goal_indices);
            LORR_PROFILE_COUNT("combined.planner.guided_path_cache_misses");
        }
        std::unordered_map<int, int> next_location_counts;
        for (std::size_t i = 0; i < frontier.size(); ++i)
        {
            frontier[i].lower_bound = batched_paths.exact_distances[i];
            frontier[i].next_location = batched_paths.next_locations[i];
            next_location_counts[frontier[i].next_location] += 1;
        }
        for (PlannerFrontierCandidate& candidate : frontier)
        {
            candidate.next_conflict = next_location_counts[candidate.next_location];
        }
    }
    else
    {
        LORR_PROFILE_COUNT("combined.planner.heuristic_prewarm_lightweight");
        for (PlannerFrontierCandidate& candidate : frontier)
        {
            candidate.lower_bound = manhattan_distance_cells(
                candidate.agent_location, candidate.goal_location, env.cols);
            candidate.next_location = candidate.agent_location;
            candidate.next_conflict = 0;
        }
    }

    int prewarm_budget = compute_prewarm_budget(frontier.size(), time_limit, min_plan_steps);
    LORR_PROFILE_ADD("combined.planner.heuristic_prewarm_budget", prewarm_budget);
    if (prewarm_budget <= 0)
        return;

    auto cmp = [](const PlannerFrontierCandidate& lhs, const PlannerFrontierCandidate& rhs) {
        if (lhs.lower_bound != rhs.lower_bound)
            return lhs.lower_bound > rhs.lower_bound;
        if (lhs.next_conflict != rhs.next_conflict)
            return lhs.next_conflict > rhs.next_conflict;
        if (lhs.goal_location != rhs.goal_location)
            return lhs.goal_location < rhs.goal_location;
        return lhs.agent_id < rhs.agent_id;
    };

    if (static_cast<std::size_t>(prewarm_budget) < frontier.size())
    {
        std::partial_sort(
            frontier.begin(), frontier.begin() + prewarm_budget, frontier.end(), cmp);
    }
    else
    {
        std::sort(frontier.begin(), frontier.end(), cmp);
    }

    std::unordered_map<int, int> warmed_per_goal;
    int warmed = 0;
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        if (warmed >= prewarm_budget)
            break;
        if (candidate.lower_bound >= INT_MAX / 8)
            continue;

        int& goal_warm_count = warmed_per_goal[candidate.goal_location];
        if (goal_warm_count >= 1)
            continue;

        int exact_distance =
            DefaultPlanner::get_h(&env, candidate.agent_location, candidate.goal_location);
        LORR_PROFILE_COUNT("combined.planner.heuristic_prewarm_queries");
        if (candidate.lower_bound > exact_distance)
        {
            LORR_PROFILE_ADD(
                "combined.planner.guidance_minus_heuristic",
                candidate.lower_bound - exact_distance);
        }
        goal_warm_count += 1;
        warmed += 1;
    }
    LORR_PROFILE_ADD("combined.planner.heuristic_prewarm_done", warmed);
}

} // namespace CombinedTrackPlanner

namespace CombinedTrackPlanner {

#include "combined_track_planner_local_cluster.cpp"

#include "combined_track_planner_windowed_subset.cpp"

} // namespace CombinedTrackPlanner

namespace CombinedTrackPlanner {
namespace FacadeSupport {

int count_initial_active_agents(const SharedEnvironment& env)
{
    return CombinedTrackPlanner::count_initial_active_agents(env);
}

std::vector<PlannerFrontierCandidate> collect_active_frontier(const SharedEnvironment& env)
{
    return CombinedTrackPlanner::collect_active_frontier(env);
}

std::vector<PlannerFrontierCandidate> collect_active_frontier(
    const SharedEnvironment& env,
    const std::vector<State>& states)
{
    return CombinedTrackPlanner::collect_active_frontier(env, states);
}

bool is_generic_open_family_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env)
{
    return CombinedTrackPlanner::is_generic_open_family_policy(policy, env);
}

bool is_sparse_open_map(const SharedEnvironment& env)
{
    return CombinedTrackPlanner::is_sparse_open_map(env);
}

bool arena_guided_batch_cache_enabled()
{
    return CombinedTrackPlanner::arena_guided_batch_cache_enabled();
}

bool try_plan_windowed_primary_subset_repair(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& rejected_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal,
    bool* attempted)
{
    return CombinedTrackPlanner::try_plan_windowed_primary_subset_repair(
        env,
        policy,
        rejected_proposal,
        min_plan_steps,
        proposal,
        attempted);
}

bool epibt_macro_diagnostics_enabled()
{
    return CombinedTrackPlanner::epibt_macro_diagnostics_enabled();
}

int epibt_macro_diagnostics_max_depth()
{
    return CombinedTrackPlanner::epibt_macro_diagnostics_max_depth();
}

PrimaryPlannerFrame make_primary_planner_frame(
    const SharedEnvironment& env,
    int min_plan_steps)
{
    return CombinedTrackPlanner::make_primary_planner_frame(env, min_plan_steps);
}

void record_primary_pipeline_build_result(
    PrimaryPlannerFrame& frame,
    bool build_succeeded)
{
    CombinedTrackPlanner::record_primary_pipeline_build_result(frame, build_succeeded);
}

void record_epibt_macro_diagnostic(
    const SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result)
{
    CombinedTrackPlanner::record_epibt_macro_diagnostic(env, build_result);
}

bool is_epibt_macro_diagnostic_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env)
{
    return CombinedTrackPlanner::is_epibt_macro_diagnostic_policy(policy, env);
}

bool is_epibt_macro_primary_policy(
    const ExternalPlannerPolicy& policy,
    const SharedEnvironment& env)
{
    return CombinedTrackPlanner::is_epibt_macro_primary_policy(policy, env);
}

bool should_admit_city_strict_short_horizon_local_cluster(
    int frontier_size,
    const LocalFocusClusterSummary& summary)
{
    return CombinedTrackPlanner::should_admit_city_strict_short_horizon_local_cluster(
        frontier_size,
        summary);
}

bool is_step0_contested_only_selector_candidate(
    const ShortHorizonSubsetContext& context,
    std::size_t candidate_index)
{
    return CombinedTrackPlanner::is_step0_contested_only_selector_candidate(
        context,
        candidate_index);
}

bool should_admit_city_strict_contested_pair_selector(
    const ShortHorizonSubsetContext& context)
{
    return CombinedTrackPlanner::should_admit_city_strict_contested_pair_selector(context);
}

Step0FrontierStats analyze_step0_frontier(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts)
{
    return CombinedTrackPlanner::analyze_step0_frontier(
        frontier, simulated_states, env, next_request_counts);
}

State rollout_next_state_simple(
    const State& state,
    Action action,
    const SharedEnvironment& env)
{
    return CombinedTrackPlanner::rollout_next_state_simple(state, action, env);
}

bool try_resolve_action_for_next_location(
    const State& prev_state,
    int next_location,
    const SharedEnvironment& env,
    Action& action)
{
    return CombinedTrackPlanner::try_resolve_action_for_next_location(
        prev_state,
        next_location,
        env,
        action);
}

Action base_window_action_for_step(
    const ExternalPlannerProposal& base_proposal,
    int agent_id,
    int step)
{
    return CombinedTrackPlanner::base_window_action_for_step(base_proposal, agent_id, step);
}

double blocked_forward_penalty_weight(int step, int horizon)
{
    return CombinedTrackPlanner::blocked_forward_penalty_weight(step, horizon);
}

bool uses_weighted_blocked_forward_penalty(const ExternalPlannerPolicy& policy)
{
    return CombinedTrackPlanner::uses_weighted_blocked_forward_penalty(policy);
}

double raw_blocked_cluster_tier_multiplier(int cluster_size)
{
    return CombinedTrackPlanner::raw_blocked_cluster_tier_multiplier(cluster_size);
}

double raw_blocked_forward_ratio_cap(
    const ExternalPlannerPolicy& policy,
    double mean_blocked_cluster_size)
{
    return CombinedTrackPlanner::raw_blocked_forward_ratio_cap(
        policy,
        mean_blocked_cluster_size);
}

DetourChoice try_find_generic_open_detour(
    const State& prev_state,
    int goal_location,
    int requested_next_location,
    const SharedEnvironment& env,
    bool sparse_mode,
    int frontier_conflict_size,
    const std::unordered_map<int, int>& next_request_counts,
    const std::set<int>& reserved_locations,
    const std::set<std::pair<int, int>>& accepted_edges)
{
    return CombinedTrackPlanner::try_find_generic_open_detour(
        prev_state,
        goal_location,
        requested_next_location,
        env,
        sparse_mode,
        frontier_conflict_size,
        next_request_counts,
        reserved_locations,
        accepted_edges);
}

double sparse_actionful_ratio_floor(const ExternalPlannerPolicy& policy)
{
    return CombinedTrackPlanner::sparse_actionful_ratio_floor(policy);
}

double sparse_step0_early_actionful_floor()
{
    return CombinedTrackPlanner::sparse_step0_early_actionful_floor();
}

double sparse_step0_early_acceptance_floor()
{
    return CombinedTrackPlanner::sparse_step0_early_acceptance_floor();
}

std::string low_actionful_reason_for_step0(const Step0FrontierStats& stats)
{
    return CombinedTrackPlanner::low_actionful_reason_for_step0(stats);
}

void set_primary_planner_lane(
    ExternalPlannerProposal& proposal,
    PrimaryPlannerLane lane)
{
    CombinedTrackPlanner::set_primary_planner_lane(proposal, lane);
}

void snapshot_short_horizon_subset_context(
    ShortHorizonSubsetContext& context,
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_map<int, int>& next_request_counts,
    const ExternalPlannerProposal& base_proposal,
    int step)
{
    CombinedTrackPlanner::snapshot_short_horizon_subset_context(
        context,
        frontier,
        simulated_states,
        env,
        next_request_counts,
        base_proposal,
        step);
}

void finalize_short_horizon_subset_context(
    ShortHorizonSubsetContext& context,
    const ExternalPlannerProposal& base_proposal)
{
    CombinedTrackPlanner::finalize_short_horizon_subset_context(context, base_proposal);
}

void record_short_horizon_subset_primary_selector_diagnostics(
    const ShortHorizonSubsetContext& context,
    int selector_pair_plus_one_selected_count,
    int selector_contested_pair_selected_count)
{
    CombinedTrackPlanner::record_short_horizon_subset_primary_selector_diagnostics(
        context,
        selector_pair_plus_one_selected_count,
        selector_contested_pair_selected_count);
}

void record_sparse_step0_shadow_probe(
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env)
{
    CombinedTrackPlanner::record_sparse_step0_shadow_probe(simulated_states, env);
}

bool should_choose_repair_candidate_over_local_cluster(
    const ExternalPlannerProposal& repair_candidate,
    const ExternalPlannerProposal& local_cluster)
{
    return CombinedTrackPlanner::should_choose_repair_candidate_over_local_cluster(
        repair_candidate,
        local_cluster);
}

bool should_choose_city_subset_primary_over_local_cluster(
    const ExternalPlannerProposal& subset_primary,
    const ExternalPlannerProposal& local_cluster)
{
    return CombinedTrackPlanner::should_choose_city_subset_primary_over_local_cluster(
        subset_primary,
        local_cluster);
}

void mark_city_subset_primary_lost_to_local_cluster_arbitration()
{
    CombinedTrackPlanner::mark_city_subset_primary_lost_to_local_cluster_arbitration();
}

void emit_city_strict_subset_primary_arbitration_trace(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& subset_primary,
    const ExternalPlannerProposal& local_cluster,
    const char* winner)
{
    CombinedTrackPlanner::emit_city_strict_subset_primary_arbitration_trace(
        env,
        subset_primary,
        local_cluster,
        winner);
}

void copy_city_strict_builder_bridge_to_proposal(
    ExternalPlannerProposal& proposal,
    const ExternalFacadeBuildResult& build_result,
    bool build_succeeded,
    const CitySubsetPrimarySelection& selector_preview,
    const std::string& selector_skip_reason)
{
    CombinedTrackPlanner::copy_city_strict_builder_bridge_to_proposal(
        proposal,
        build_result,
        build_succeeded,
        selector_preview,
        selector_skip_reason);
}

void emit_city_strict_builder_bridge_trace(
    const SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result,
    bool build_succeeded,
    const CitySubsetPrimarySelection& selector_preview,
    const std::string& selector_skip_reason)
{
    CombinedTrackPlanner::emit_city_strict_builder_bridge_trace(
        env,
        build_result,
        build_succeeded,
        selector_preview,
        selector_skip_reason);
}

void record_destroy_repair_shadow_probe(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal)
{
    CombinedTrackPlanner::record_destroy_repair_shadow_probe(env, base_proposal);
}

bool should_commit_goal_close_bypass(const ExternalPlannerProposal& proposal)
{
    return CombinedTrackPlanner::should_commit_goal_close_bypass(proposal);
}

GoalCloseTerminalDecision choose_goal_close_terminal_decision(
    const ExternalPlannerProposal& proposal)
{
    return CombinedTrackPlanner::choose_goal_close_terminal_decision(proposal);
}

bool should_probe_blocked_forward_shadow(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& proposal)
{
    return CombinedTrackPlanner::should_probe_blocked_forward_shadow(env, proposal);
}

void record_blocked_forward_shadow_probe(
    const SharedEnvironment& env,
    const ExternalPlannerProposal& base_proposal)
{
    CombinedTrackPlanner::record_blocked_forward_shadow_probe(env, base_proposal);
}

bool should_commit_open_blocked_bypass(
    const ExternalPlannerProposal& proposal,
    const SharedEnvironment& env)
{
    return CombinedTrackPlanner::should_commit_open_blocked_bypass(proposal, env);
}

bool should_commit_sparse_step0_bypass(
    const ExternalPlannerProposal& proposal,
    const SharedEnvironment& env)
{
    return CombinedTrackPlanner::should_commit_sparse_step0_bypass(proposal, env);
}

bool should_commit_dense_structured_shadow_window(
    const ExternalPlannerPolicy& policy,
    const ExternalPlannerProposal& proposal)
{
    return CombinedTrackPlanner::should_commit_dense_structured_shadow_window(policy, proposal);
}

int sanitize_invalid_forward_actions(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    return CombinedTrackPlanner::sanitize_invalid_forward_actions(env, actions);
}

int proposal_arbitration_windowed_primary_min_remaining_ms()
{
    return CombinedTrackPlanner::proposal_arbitration_windowed_primary_min_remaining_ms();
}

int proposal_arbitration_windowed_subset_min_remaining_ms()
{
    return CombinedTrackPlanner::proposal_arbitration_windowed_subset_min_remaining_ms();
}

int proposal_arbitration_local_cluster_min_remaining_ms()
{
    return CombinedTrackPlanner::proposal_arbitration_local_cluster_min_remaining_ms();
}

bool try_plan_epibt_macro_primary(
    SharedEnvironment& env,
    const ExternalFacadeBuildResult& build_result,
    const ExternalPlannerProposal& evaluated_base_proposal,
    int min_plan_steps,
    ExternalPlannerProposal& proposal)
{
    return CombinedTrackPlanner::try_plan_epibt_macro_primary(
        env,
        build_result,
        evaluated_base_proposal,
        min_plan_steps,
        proposal);
}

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
    const LocalFocusClusterSummary& summary)
{
    CombinedTrackPlanner::record_short_horizon_subset_primary_attempt(
        profile,
        committed,
        reason,
        frontier_size,
        subset_size,
        horizon,
        base_accepted_forward,
        final_accepted_forward,
        base_blocked_forward,
        final_blocked_forward,
        base_actionful_slots,
        final_actionful_slots,
        changed_agents,
        changed_slots,
        solved_clusters,
        summary);
}

std::pair<int, int> count_short_horizon_subset_primary_deltas(
    const ExternalPlannerProposal& base_proposal,
    const ExternalPlannerProposal& proposal,
    const std::unordered_set<int>& selected_agent_ids,
    int horizon)
{
    return CombinedTrackPlanner::count_short_horizon_subset_primary_deltas(
        base_proposal,
        proposal,
        selected_agent_ids,
        horizon);
}

std::vector<std::vector<LocalClusterAgent>> build_selected_local_clusters(
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    const std::unordered_set<int>& selected_agent_ids,
    const std::unordered_set<int>& dependency_target_agent_ids,
    int step,
    const ExternalPlannerProposal& base_proposal,
    std::unordered_set<int>* expanded_agent_ids)
{
    return CombinedTrackPlanner::build_selected_local_clusters(
        frontier,
        simulated_states,
        env,
        selected_agent_ids,
        dependency_target_agent_ids,
        step,
        base_proposal,
        expanded_agent_ids);
}

bool solve_local_cluster_joint_step(
    const std::vector<LocalClusterAgent>& cluster,
    const std::vector<State>& simulated_states,
    const SharedEnvironment& env,
    bool sparse_mode,
    const std::unordered_map<int, int>& next_request_counts,
    const std::set<int>& external_reserved_locations,
    const std::set<std::pair<int, int>>& external_accepted_edges,
    std::unordered_map<int, LocalActionOption>& chosen_options,
    const LocalClusterShadowEvaluation* global_base_objective_baseline,
    int max_cluster_size,
    int option_limit)
{
    return CombinedTrackPlanner::solve_local_cluster_joint_step(
        cluster,
        simulated_states,
        env,
        sparse_mode,
        next_request_counts,
        external_reserved_locations,
        external_accepted_edges,
        chosen_options,
        global_base_objective_baseline,
        max_cluster_size,
        option_limit);
}

std::vector<std::vector<int>> collect_short_horizon_subset_primary_executor_pair_plus_one_clusters(
    const std::vector<std::vector<LocalClusterAgent>>& clusters,
    const std::unordered_set<int>& dependency_target_agent_ids)
{
    return CombinedTrackPlanner::
        collect_short_horizon_subset_primary_executor_pair_plus_one_clusters(
            clusters,
            dependency_target_agent_ids);
}

void record_short_horizon_subset_primary_executor_diagnostics(
    int executor_pair_plus_one_expanded_count)
{
    CombinedTrackPlanner::record_short_horizon_subset_primary_executor_diagnostics(
        executor_pair_plus_one_expanded_count);
}

void emit_short_horizon_subset_primary_trace(
    const SharedEnvironment& env,
    const ShortHorizonSubsetContext& context,
    const CitySubsetPrimarySelection& selection,
    const std::vector<std::vector<int>>& executor_pair_plus_one_clusters,
    bool force_trace,
    const std::string& trigger)
{
    CombinedTrackPlanner::emit_short_horizon_subset_primary_trace(
        env,
        context,
        selection,
        executor_pair_plus_one_clusters,
        force_trace,
        trigger);
}

}  // namespace FacadeSupport
}  // namespace CombinedTrackPlanner

namespace CombinedTrackPlanner {

void initialize(MAPFPlanner& planner, int preprocess_time_limit)
{
    LORR_PROFILE_SCOPE("combined.planner.initialize");
    current_planner_cycle_value = 0;
    next_planner_cycle_value = 0;
    arena_external_facade_cooldown_remaining = 0;
    int limit =
        preprocess_time_limit -
        std::chrono::duration_cast<milliseconds>(
            std::chrono::steady_clock::now() - planner.env->plan_start_time)
            .count() -
        DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    if (orz_flowcap_wrapper_enabled(*planner.env))
    {
        LORR_PROFILE_COUNT("combined.planner.orz_flowcap_wrapper_initialize");
        reset_orz_flowcap_adaptive_state(orz_flow_budget_cap_ms(*planner.env));
        DefaultPlanner::initialize(limit, planner.env);
        return;
    }
    if (!combined_planner_enabled(*planner.env))
    {
        DefaultPlanner::initialize(limit, planner.env);
        return;
    }
    if (!large_warehouse_experimental_planner_enabled(*planner.env))
    {
        LORR_PROFILE_COUNT("combined.planner.large_warehouse_official_guard");
        DefaultPlanner::initialize(limit, planner.env);
        return;
    }
    if (!iron_harvest_experimental_planner_enabled(*planner.env))
    {
        LORR_PROFILE_COUNT("combined.planner.iron_harvest_official_guard");
        DefaultPlanner::initialize(limit, planner.env);
        return;
    }
    if (!game_experimental_planner_enabled(*planner.env))
    {
        LORR_PROFILE_COUNT("combined.planner.game_official_guard");
        DefaultPlanner::initialize(limit, planner.env);
        return;
    }

    planner_debug_marker("initialize.begin");
    CombinedTrackIronArchitecture::record_planner_entry(*planner.env);
    CombinedTrackCuda::initialize_runtime(*planner.env);
    planner_debug_marker("initialize.after_cuda_runtime");
    CombinedTrackGuidance::initialize(*planner.env);
    planner_debug_marker("initialize.after_guidance");
    if (planner_frontier_score_enabled())
    {
        planner_debug_marker("initialize.before_score_frontier");
        CombinedTrackCuda::score_planner_frontier(*planner.env, limit, 1);
        planner_debug_marker("initialize.after_score_frontier");
    }
    else
    {
        LORR_PROFILE_COUNT("combined.planner.score_frontier_skipped_no_consumer");
    }
    DefaultPlanner::initialize(limit, planner.env);
    planner_debug_marker("initialize.after_default_initialize");
}

void plan(MAPFPlanner& planner, int time_limit, Plan& plan)
{
    LORR_PROFILE_SCOPE("combined.planner.plan");
    current_planner_cycle_value = next_planner_cycle_value++;
    planner_debug_marker("plan.begin");
    int limit =
        time_limit -
        std::chrono::duration_cast<milliseconds>(
            std::chrono::steady_clock::now() - planner.env->plan_start_time)
            .count() -
        DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps =
        static_cast<int>(planner.env->min_planner_communication_time /
                         (planner.env->action_time * planner.env->max_counter)) +
        1;

    if (orz_flowcap_wrapper_enabled(*planner.env))
    {
        const int configured_flow_budget_cap_ms =
            orz_flow_budget_cap_ms(*planner.env);
        const int base_flow_budget_cap_ms =
            orz_staged_flow_budget_cap_ms(
                *planner.env,
                configured_flow_budget_cap_ms);
        const int flow_budget_cap_ms =
            orz_effective_flow_budget_cap_ms(
                *planner.env,
                base_flow_budget_cap_ms);
        const int capped_limit =
            default_planner_limit_for_flow_budget_cap(
                *planner.env, limit, min_plan_steps, flow_budget_cap_ms);
        const auto flowcap_plan_start = std::chrono::steady_clock::now();
        LORR_PROFILE_COUNT("combined.planner.orz_flowcap_wrapper_plan");
        LORR_PROFILE_ADD(
            "combined.planner.orz_flow_budget_configured_cap_ms",
            configured_flow_budget_cap_ms);
        LORR_PROFILE_ADD(
            "combined.planner.orz_flow_budget_base_cap_ms",
            base_flow_budget_cap_ms);
        LORR_PROFILE_ADD(
            "combined.planner.orz_flow_budget_cap_ms",
            flow_budget_cap_ms);
        LORR_PROFILE_ADD(
            "combined.planner.orz_flowcap_limit_delta_ms",
            limit - capped_limit);
        LORR_PROFILE_ADD(
            "combined.planner.orz_flowcap_adaptive_enabled",
            orz_flowcap_adaptive_enabled(*planner.env) ? 1 : 0);
        LORR_PROFILE_ADD(
            "combined.planner.orz_flowcap_preserve_plan_deadline",
            0);
        DefaultPlanner::plan(
            capped_limit,
            plan.actions,
            planner.env,
            min_plan_steps);
        const int elapsed_ms =
            static_cast<int>(
                std::chrono::duration_cast<milliseconds>(
                    std::chrono::steady_clock::now() - flowcap_plan_start)
                    .count());
        update_orz_flowcap_adaptive_state(
            *planner.env,
            base_flow_budget_cap_ms,
            flow_budget_cap_ms,
            limit,
            capped_limit,
            elapsed_ms);
        LORR_PROFILE_ADD(
            "combined.planner.orz_flowcap_plan_elapsed_ms",
            elapsed_ms);
        LORR_PROFILE_ADD(
            "combined.planner.orz_flowcap_uncapped_headroom_ms",
            limit - elapsed_ms);
        LORR_PROFILE_ADD(
            "combined.planner.orz_flowcap_capped_headroom_ms",
            capped_limit - elapsed_ms);
        LORR_PROFILE_ADD(
            "combined.planner.orz_flowcap_next_cap_ms",
            orz_flowcap_adaptive_state.cap_ms);
        return;
    }

    if (!combined_planner_enabled(*planner.env))
    {
        DefaultPlanner::plan(limit, plan.actions, planner.env, min_plan_steps);
        return;
    }
    if (!large_warehouse_experimental_planner_enabled(*planner.env))
    {
        LORR_PROFILE_COUNT("combined.planner.large_warehouse_official_guard");
        run_epibt_macro_shadow_diagnostic(*planner.env, min_plan_steps);
        DefaultPlanner::plan(limit, plan.actions, planner.env, min_plan_steps);
        return;
    }
    if (!iron_harvest_experimental_planner_enabled(*planner.env))
    {
        LORR_PROFILE_COUNT("combined.planner.iron_harvest_official_guard");
        run_epibt_macro_shadow_diagnostic(*planner.env, min_plan_steps);
        DefaultPlanner::plan(limit, plan.actions, planner.env, min_plan_steps);
        return;
    }
    if (!game_experimental_planner_enabled(*planner.env))
    {
        LORR_PROFILE_COUNT("combined.planner.game_official_guard");
        run_epibt_macro_shadow_diagnostic(*planner.env, min_plan_steps);
        DefaultPlanner::plan(limit, plan.actions, planner.env, min_plan_steps);
        return;
    }

    const int initial_active_agents = count_initial_active_agents(*planner.env);
    CombinedTrackIronArchitecture::record_planner_entry(*planner.env);
    if (initial_active_agents == 0)
    {
        LORR_PROFILE_COUNT("combined.planner.safe_wait_plan");
        plan.actions.assign(
            planner.env->num_of_agents,
            std::vector<Action>(std::max(1, min_plan_steps), Action::W));
        return;
    }

    if (huge_instance_safe_wait_mode(*planner.env))
    {
        const bool bounded_window_expired =
            huge_instance_bounded_planner_window_expired(*planner.env);
        if (bounded_window_expired)
        {
            external_planner_diagnostics_accumulator.huge_bounded_window_expired += 1;
            LORR_PROFILE_COUNT(
                "combined.planner.huge_instance_bounded_window_expired");
            LORR_PROFILE_ADD(
                "combined.planner.huge_instance_bounded_window_observed_timestep",
                observed_timestep(*planner.env));
            LORR_PROFILE_ADD(
                "combined.planner.huge_instance_bounded_window_max_timestep",
                huge_instance_bounded_planner_max_timestep(*planner.env));
            int conditional_final_close_agents = 0;
            int conditional_opened_wait_agents = 0;
            int conditional_best_distance = 0;
            if (huge_instance_iron_bounded_conditional_extension_ready(
                    *planner.env,
                    conditional_final_close_agents,
                    conditional_opened_wait_agents,
                    conditional_best_distance))
            {
                LORR_PROFILE_COUNT(
                    "combined.planner.iron_bounded_conditional_extension_attempt");
                LORR_PROFILE_ADD(
                    "combined.planner.iron_bounded_conditional_extension_final_close_agents",
                    conditional_final_close_agents);
                LORR_PROFILE_ADD(
                    "combined.planner.iron_bounded_conditional_extension_opened_wait_agents",
                    conditional_opened_wait_agents);
                LORR_PROFILE_ADD(
                    "combined.planner.iron_bounded_conditional_extension_best_distance",
                    conditional_best_distance);
                const int conditional_active_cap =
                    huge_instance_iron_bounded_conditional_extension_active_cap(
                        *planner.env);
                const int conditional_horizon_cap =
                    huge_instance_iron_bounded_conditional_extension_horizon_cap(
                        *planner.env);
                const int conditional_final_close_filter_distance =
                    huge_instance_iron_bounded_conditional_extension_final_close_filter_distance(
                        *planner.env);
                const int conditional_final_close_neighbor_radius =
                    huge_instance_iron_bounded_conditional_extension_final_close_neighbor_radius(
                        *planner.env);
                const int conditional_final_close_filter_max_kept =
                    huge_instance_iron_bounded_conditional_extension_final_close_filter_max_kept(
                        *planner.env);
                const int conditional_final_close_dependency_depth =
                    huge_instance_iron_bounded_conditional_extension_final_close_dependency_depth(
                        *planner.env);
                const bool conditional_final_close_priority_first =
                    huge_instance_iron_bounded_conditional_extension_final_close_priority_first(
                        *planner.env);
                const bool conditional_final_close_require_blocked =
                    huge_instance_iron_bounded_conditional_extension_final_close_require_blocked(
                        *planner.env);
                const int previous_active_cap_override =
                    huge_instance_planner_active_cap_override;
                const int previous_horizon_cap_override =
                    huge_instance_planner_horizon_cap_override;
                const int previous_final_close_filter_distance_override =
                    huge_instance_planner_final_close_filter_distance_override;
                const int previous_final_close_filter_neighbor_radius_override =
                    huge_instance_planner_final_close_filter_neighbor_radius_override;
                const int previous_final_close_filter_max_kept_override =
                    huge_instance_planner_final_close_filter_max_kept_override;
                const int previous_final_close_filter_dependency_depth_override =
                    huge_instance_planner_final_close_filter_dependency_depth_override;
                const int previous_final_close_priority_first_override =
                    huge_instance_planner_final_close_priority_first_override;
                const int previous_final_close_require_blocked_override =
                    huge_instance_planner_final_close_require_blocked_override;
                if (conditional_active_cap > 0)
                {
                    huge_instance_planner_active_cap_override =
                        conditional_active_cap;
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_bounded_conditional_extension_active_cap",
                        conditional_active_cap);
                }
                if (conditional_horizon_cap > 0)
                {
                    huge_instance_planner_horizon_cap_override =
                        conditional_horizon_cap;
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_bounded_conditional_extension_horizon_cap",
                        conditional_horizon_cap);
                }
                if (conditional_final_close_filter_distance > 0)
                {
                    huge_instance_planner_final_close_filter_distance_override =
                        conditional_final_close_filter_distance;
                    huge_instance_planner_final_close_filter_neighbor_radius_override =
                        conditional_final_close_neighbor_radius;
                    huge_instance_planner_final_close_filter_max_kept_override =
                        conditional_final_close_filter_max_kept;
                    huge_instance_planner_final_close_filter_dependency_depth_override =
                        conditional_final_close_dependency_depth;
                    huge_instance_planner_final_close_priority_first_override =
                        conditional_final_close_priority_first ? 1 : 0;
                    huge_instance_planner_final_close_require_blocked_override =
                        conditional_final_close_require_blocked ? 1 : 0;
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_bounded_conditional_extension_final_close_filter_distance",
                        conditional_final_close_filter_distance);
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_bounded_conditional_extension_final_close_neighbor_radius",
                        conditional_final_close_neighbor_radius);
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_bounded_conditional_extension_final_close_filter_max_kept",
                        conditional_final_close_filter_max_kept);
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_bounded_conditional_extension_final_close_dependency_depth",
                        conditional_final_close_dependency_depth);
                    if (conditional_final_close_priority_first)
                    {
                        LORR_PROFILE_COUNT(
                            "combined.planner.iron_bounded_conditional_extension_final_close_priority_first");
                    }
                    if (conditional_final_close_require_blocked)
                    {
                        LORR_PROFILE_COUNT(
                            "combined.planner.iron_bounded_conditional_extension_final_close_require_blocked");
                    }
                }
                const auto conditional_bounded_start =
                    std::chrono::steady_clock::now();
                const bool conditional_bounded_used =
                    try_plan_huge_instance_bounded(
                        *planner.env, min_plan_steps, plan);
                const int conditional_elapsed_ms =
                    static_cast<int>(
                        std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() -
                            conditional_bounded_start)
                            .count());
                huge_instance_planner_active_cap_override =
                    previous_active_cap_override;
                huge_instance_planner_horizon_cap_override =
                    previous_horizon_cap_override;
                huge_instance_planner_final_close_filter_distance_override =
                    previous_final_close_filter_distance_override;
                huge_instance_planner_final_close_filter_neighbor_radius_override =
                    previous_final_close_filter_neighbor_radius_override;
                huge_instance_planner_final_close_filter_max_kept_override =
                    previous_final_close_filter_max_kept_override;
                huge_instance_planner_final_close_filter_dependency_depth_override =
                    previous_final_close_filter_dependency_depth_override;
                huge_instance_planner_final_close_priority_first_override =
                    previous_final_close_priority_first_override;
                huge_instance_planner_final_close_require_blocked_override =
                    previous_final_close_require_blocked_override;
                LORR_PROFILE_ADD(
                    "combined.planner.iron_bounded_conditional_extension_elapsed_ms",
                    conditional_elapsed_ms);
                const int slow_call_threshold_ms =
                    huge_instance_iron_bounded_conditional_extension_slow_call_threshold_ms(
                        *planner.env);
                const int slow_call_cooldown_calls =
                    huge_instance_iron_bounded_conditional_extension_slow_call_cooldown_calls(
                        *planner.env);
                if (slow_call_threshold_ms > 0 &&
                    slow_call_cooldown_calls > 0 &&
                    conditional_elapsed_ms > slow_call_threshold_ms)
                {
                    auto& cooldown_state =
                        iron_bounded_conditional_extension_cooldowns[
                            planner.env];
                    cooldown_state.cooldown_remaining =
                        slow_call_cooldown_calls;
                    cooldown_state.last_checked_timestep =
                        observed_timestep(*planner.env);
                    LORR_PROFILE_COUNT(
                        "combined.planner.iron_bounded_conditional_extension_slow_call");
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_bounded_conditional_extension_slow_call_threshold_ms",
                        slow_call_threshold_ms);
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_bounded_conditional_extension_cooldown_set",
                        slow_call_cooldown_calls);
                }
                if (conditional_bounded_used)
                {
                    auto& conditional_state =
                        iron_bounded_conditional_extension_cooldowns[
                            planner.env];
                    conditional_state.used_calls += 1;
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_bounded_conditional_extension_used_calls",
                        conditional_state.used_calls);
                    LORR_PROFILE_COUNT(
                        "combined.planner.iron_bounded_conditional_extension_used");
                    emit_iron_long_run_planner_rhythm_if_due(
                        *planner.env,
                        plan.actions,
                        initial_active_agents,
                        true,
                        "conditional_bounded");
                    return;
                }
                LORR_PROFILE_COUNT(
                    "combined.planner.iron_bounded_conditional_extension_rejected");
            }
            if (huge_instance_bounded_window_fallback_to_default_enabled(
                    *planner.env))
            {
                const int fallback_cap =
                    huge_instance_bounded_window_default_fallback_limit_ms(
                        *planner.env);
                const int fallback_limit =
                    fallback_cap >= 0 ? std::min(limit, fallback_cap) : limit;
                const int fallback_num_steps =
                    iron_default_fallback_num_steps(
                        *planner.env,
                        min_plan_steps);
                external_planner_diagnostics_accumulator
                    .huge_bounded_window_default_fallbacks += 1;
                LORR_PROFILE_COUNT(
                    "combined.planner.huge_instance_bounded_window_default_fallback");
                LORR_PROFILE_ADD(
                    "combined.planner.huge_instance_bounded_window_default_fallback_limit_ms",
                    fallback_limit);
                LORR_PROFILE_ADD(
                    "combined.planner.iron_default_fallback_num_steps",
                    fallback_num_steps);
                if (try_iron_post_window_final_leg_greedy_rollout(
                        *planner.env,
                        min_plan_steps,
                        plan.actions))
                {
                    LORR_PROFILE_COUNT(
                        "combined.planner.iron_post_window_final_leg_greedy_rollout_window_fallback_used");
                    const int sanitized =
                        sanitize_invalid_forward_actions(*planner.env, plan.actions);
                    if (sanitized > 0)
                    {
                        LORR_PROFILE_ADD(
                            "combined.planner.sanitized_invalid_forward",
                            sanitized);
                    }
                    emit_iron_long_run_planner_rhythm_if_due(
                        *planner.env,
                        plan.actions,
                        initial_active_agents,
                        true,
                        "greedy_rollout_default_fallback");
                    return;
                }
                if (try_iron_pre_fallback_final_leg_owner_subset(
                        *planner.env,
                        min_plan_steps,
                        plan.actions))
                {
                    LORR_PROFILE_COUNT(
                        "combined.planner.iron_pre_fallback_final_leg_owner_subset_window_fallback_used");
                    const int sanitized =
                        sanitize_invalid_forward_actions(*planner.env, plan.actions);
                    if (sanitized > 0)
                    {
                        LORR_PROFILE_ADD(
                            "combined.planner.sanitized_invalid_forward",
                            sanitized);
                    }
                    emit_iron_long_run_planner_rhythm_if_due(
                        *planner.env,
                        plan.actions,
                        initial_active_agents,
                        true,
                        "pre_fallback_owner_subset");
                    return;
                }
                DefaultPlanner::plan(
                    fallback_limit,
                    plan.actions,
                    planner.env,
                    fallback_num_steps);
                record_iron_default_fallback_wait_classification(
                    *planner.env,
                    plan.actions);
                record_iron_fallback_repair_shape_diagnostics(
                    *planner.env,
                    plan.actions,
                    "window_default_fallback");
                const int owner_arbitration_applied =
                    apply_iron_default_fallback_final_leg_owner_arbitration(
                        *planner.env,
                        plan.actions);
                if (owner_arbitration_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_window_fallback_applied",
                        owner_arbitration_applied);
                }
                const int short_segment_applied =
                    apply_iron_post_window_final_leg_short_segment_arbitration(
                        *planner.env,
                        plan.actions);
                if (short_segment_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_short_segment_window_fallback_applied",
                        short_segment_applied);
                }
                const int multi_traffic_overlay_applied =
                    apply_iron_post_window_multi_traffic_greedy_overlay(
                        *planner.env,
                        plan.actions);
                if (multi_traffic_overlay_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_window_fallback_applied",
                        multi_traffic_overlay_applied);
                }
                const int turn_forward_memory_applied =
                    apply_iron_post_window_final_leg_turn_forward_memory(
                        *planner.env,
                        plan.actions);
                if (turn_forward_memory_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_turn_forward_memory_window_fallback_applied",
                        turn_forward_memory_applied);
                }
                const int turn_forward_committed =
                    apply_iron_post_window_final_leg_turn_forward_commit(
                        *planner.env,
                        plan.actions);
                if (turn_forward_committed > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_turn_forward_commit_window_fallback_applied",
                        turn_forward_committed);
                }
                const int reverse_turn_committed =
                    apply_iron_post_window_final_leg_reverse_turn_commit(
                        *planner.env,
                        plan.actions);
                if (reverse_turn_committed > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_window_fallback_applied",
                        reverse_turn_committed);
                }
                const int local_rhpp_applied =
                    apply_iron_post_window_final_leg_local_rhpp(
                        *planner.env,
                        plan.actions);
                if (local_rhpp_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_local_rhpp_window_fallback_applied",
                        local_rhpp_applied);
                }
                const int stable_route_slot_applied =
                    apply_iron_post_window_final_leg_stable_route_slot(
                        *planner.env,
                        plan.actions);
                if (stable_route_slot_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_stable_route_slot_window_fallback_applied",
                        stable_route_slot_applied);
                }
                const int lane_owner_queue_applied =
                    apply_iron_post_window_final_leg_lane_owner_queue(
                        *planner.env,
                        plan.actions);
                if (lane_owner_queue_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_lane_owner_queue_window_fallback_applied",
                        lane_owner_queue_applied);
                }
                const int lane_intent_applied =
                    apply_iron_post_window_final_leg_lane_intent(
                        *planner.env,
                        plan.actions);
                if (lane_intent_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_lane_intent_window_fallback_applied",
                        lane_intent_applied);
                }
                const int guided_repaired =
                    apply_iron_default_fallback_guided_final_leg_progress(
                        *planner.env,
                        plan.actions);
                if (guided_repaired > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_default_fallback_guided_final_leg_progress_window_fallback_applied",
                        guided_repaired);
                }
                const int safe_forward_repaired =
                    apply_iron_default_fallback_final_leg_safe_forward_repair(
                        *planner.env,
                        plan.actions);
                if (safe_forward_repaired > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_default_fallback_final_leg_safe_forward_repair_window_fallback_applied",
                        safe_forward_repaired);
                }
                const int turn_repaired =
                    apply_iron_default_fallback_final_leg_turn_repair(
                        *planner.env,
                        plan.actions);
                if (turn_repaired > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_default_fallback_final_leg_turn_repair_window_fallback_applied",
                        turn_repaired);
                }
                const int sanitized =
                    sanitize_invalid_forward_actions(*planner.env, plan.actions);
                if (sanitized > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.sanitized_invalid_forward",
                        sanitized);
                }
                emit_iron_long_run_planner_rhythm_if_due(
                    *planner.env,
                    plan.actions,
                    initial_active_agents,
                    true,
                    "default_fallback");
                return;
            }
        }
        if (!bounded_window_expired &&
            try_plan_huge_instance_bounded(*planner.env, min_plan_steps, plan))
        {
            LORR_PROFILE_COUNT("combined.planner.huge_instance_bounded_plan_used");
            emit_iron_long_run_planner_rhythm_if_due(
                *planner.env,
                plan.actions,
                initial_active_agents,
                false,
                "bounded");
            return;
        }
        if (last_huge_instance_bounded_quality_rejected &&
            huge_instance_bounded_quality_fallback_to_default_enabled())
        {
            const int fallback_limit =
                CombinedTrackPlanner::FacadeSupport::planner_remaining_budget_ms(
                    *planner.env,
                    time_limit);
            const int fallback_num_steps =
                iron_default_fallback_num_steps(
                    *planner.env,
                    min_plan_steps);
            if (fallback_limit > 0)
            {
                LORR_PROFILE_COUNT(
                    "combined.planner.huge_instance_bounded_quality_default_fallback");
                external_planner_diagnostics_accumulator
                    .huge_bounded_quality_default_fallbacks += 1;
                LORR_PROFILE_ADD(
                    "combined.planner.iron_default_fallback_num_steps",
                    fallback_num_steps);
                if (try_iron_post_window_final_leg_greedy_rollout(
                        *planner.env,
                        min_plan_steps,
                        plan.actions))
                {
                    LORR_PROFILE_COUNT(
                        "combined.planner.iron_post_window_final_leg_greedy_rollout_quality_fallback_used");
                    const int sanitized =
                        sanitize_invalid_forward_actions(*planner.env, plan.actions);
                    if (sanitized > 0)
                    {
                        LORR_PROFILE_ADD(
                            "combined.planner.sanitized_invalid_forward",
                            sanitized);
                    }
                    emit_iron_long_run_planner_rhythm_if_due(
                        *planner.env,
                        plan.actions,
                        initial_active_agents,
                        bounded_window_expired,
                        "greedy_rollout_quality_fallback");
                    return;
                }
                if (try_iron_pre_fallback_final_leg_owner_subset(
                        *planner.env,
                        min_plan_steps,
                        plan.actions))
                {
                    LORR_PROFILE_COUNT(
                        "combined.planner.iron_pre_fallback_final_leg_owner_subset_quality_fallback_used");
                    const int sanitized =
                        sanitize_invalid_forward_actions(*planner.env, plan.actions);
                    if (sanitized > 0)
                    {
                        LORR_PROFILE_ADD(
                            "combined.planner.sanitized_invalid_forward",
                            sanitized);
                    }
                    emit_iron_long_run_planner_rhythm_if_due(
                        *planner.env,
                        plan.actions,
                        initial_active_agents,
                        bounded_window_expired,
                        "pre_fallback_owner_subset_quality");
                    return;
                }
                DefaultPlanner::plan(
                    fallback_limit,
                    plan.actions,
                    planner.env,
                    fallback_num_steps);
                record_iron_default_fallback_wait_classification(
                    *planner.env,
                    plan.actions);
                record_iron_fallback_repair_shape_diagnostics(
                    *planner.env,
                    plan.actions,
                    "quality_default_fallback");
                const int owner_arbitration_applied =
                    apply_iron_default_fallback_final_leg_owner_arbitration(
                        *planner.env,
                        plan.actions);
                if (owner_arbitration_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_default_fallback_final_leg_owner_arbitration_quality_fallback_applied",
                        owner_arbitration_applied);
                }
                const int short_segment_applied =
                    apply_iron_post_window_final_leg_short_segment_arbitration(
                        *planner.env,
                        plan.actions);
                if (short_segment_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_short_segment_quality_fallback_applied",
                        short_segment_applied);
                }
                const int multi_traffic_overlay_applied =
                    apply_iron_post_window_multi_traffic_greedy_overlay(
                        *planner.env,
                        plan.actions);
                if (multi_traffic_overlay_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_multi_traffic_greedy_overlay_quality_fallback_applied",
                        multi_traffic_overlay_applied);
                }
                const int turn_forward_memory_applied =
                    apply_iron_post_window_final_leg_turn_forward_memory(
                        *planner.env,
                        plan.actions);
                if (turn_forward_memory_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_turn_forward_memory_quality_fallback_applied",
                        turn_forward_memory_applied);
                }
                const int turn_forward_committed =
                    apply_iron_post_window_final_leg_turn_forward_commit(
                        *planner.env,
                        plan.actions);
                if (turn_forward_committed > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_turn_forward_commit_quality_fallback_applied",
                        turn_forward_committed);
                }
                const int reverse_turn_committed =
                    apply_iron_post_window_final_leg_reverse_turn_commit(
                        *planner.env,
                        plan.actions);
                if (reverse_turn_committed > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_reverse_turn_commit_quality_fallback_applied",
                        reverse_turn_committed);
                }
                const int local_rhpp_applied =
                    apply_iron_post_window_final_leg_local_rhpp(
                        *planner.env,
                        plan.actions);
                if (local_rhpp_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_local_rhpp_quality_fallback_applied",
                        local_rhpp_applied);
                }
                const int stable_route_slot_applied =
                    apply_iron_post_window_final_leg_stable_route_slot(
                        *planner.env,
                        plan.actions);
                if (stable_route_slot_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_stable_route_slot_quality_fallback_applied",
                        stable_route_slot_applied);
                }
                const int lane_owner_queue_applied =
                    apply_iron_post_window_final_leg_lane_owner_queue(
                        *planner.env,
                        plan.actions);
                if (lane_owner_queue_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_lane_owner_queue_quality_fallback_applied",
                        lane_owner_queue_applied);
                }
                const int lane_intent_applied =
                    apply_iron_post_window_final_leg_lane_intent(
                        *planner.env,
                        plan.actions);
                if (lane_intent_applied > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_post_window_final_leg_lane_intent_quality_fallback_applied",
                        lane_intent_applied);
                }
                const int guided_repaired =
                    apply_iron_default_fallback_guided_final_leg_progress(
                        *planner.env,
                        plan.actions);
                if (guided_repaired > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_default_fallback_guided_final_leg_progress_quality_fallback_applied",
                        guided_repaired);
                }
                const int safe_forward_repaired =
                    apply_iron_default_fallback_final_leg_safe_forward_repair(
                        *planner.env,
                        plan.actions);
                if (safe_forward_repaired > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_default_fallback_final_leg_safe_forward_repair_quality_fallback_applied",
                        safe_forward_repaired);
                }
                const int turn_repaired =
                    apply_iron_default_fallback_final_leg_turn_repair(
                        *planner.env,
                        plan.actions);
                if (turn_repaired > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.iron_default_fallback_final_leg_turn_repair_quality_fallback_applied",
                        turn_repaired);
                }
                const int sanitized =
                    sanitize_invalid_forward_actions(*planner.env, plan.actions);
                if (sanitized > 0)
                {
                    LORR_PROFILE_ADD(
                        "combined.planner.sanitized_invalid_forward",
                        sanitized);
                }
                emit_iron_long_run_planner_rhythm_if_due(
                    *planner.env,
                    plan.actions,
                    initial_active_agents,
                    bounded_window_expired,
                    "quality_default_fallback");
                return;
            }
            LORR_PROFILE_COUNT(
                "combined.planner.huge_instance_bounded_quality_default_fallback_no_budget");
        }
        LORR_PROFILE_COUNT("combined.planner.safe_wait_plan");
        plan.actions.assign(
            planner.env->num_of_agents,
            std::vector<Action>(std::max(1, min_plan_steps), Action::W));
        emit_iron_long_run_planner_rhythm_if_due(
            *planner.env,
            plan.actions,
            initial_active_agents,
            bounded_window_expired,
            "safe_wait");
        return;
    }

    run_primary_pipeline_entry(
        planner,
        time_limit,
        limit,
        min_plan_steps,
        plan);
}

void flush_iron_long_run_rhythm_diagnostics(
    const SharedEnvironment& env,
    const std::vector<std::vector<Action>>& actions)
{
    int active_agents = 0;
    for (int task_id : env.curr_task_schedule)
    {
        if (task_id >= 0)
            active_agents += 1;
    }
    const bool bounded_window_expired =
        observed_timestep(env) > huge_instance_bounded_planner_max_timestep(env);
    emit_iron_long_run_planner_rhythm_if_due(
        env,
        actions,
        active_agents,
        bounded_window_expired,
        "final_flush");
}

ExternalPlannerDiagnostics take_external_planner_diagnostics_delta()
{
    ExternalPlannerDiagnostics diagnostics = external_planner_diagnostics_accumulator;
    external_planner_diagnostics_accumulator = {};
    return diagnostics;
}

int current_planner_cycle()
{
    return current_planner_cycle_value;
}

} // namespace CombinedTrackPlanner
