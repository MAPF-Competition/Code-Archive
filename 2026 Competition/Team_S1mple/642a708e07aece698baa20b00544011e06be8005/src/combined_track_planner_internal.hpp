#pragma once

#include <climits>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "combined_track_planner.h"

namespace CombinedTrackPlanner {

inline constexpr int kFreshHandoffOriginUnknown = 0;
inline constexpr int kFreshHandoffOriginCarryover = 1;
inline constexpr int kFreshHandoffOriginRelaxed = 2;
inline constexpr int kFreshHandoffOriginDirectBypass = 3;
inline constexpr int kFreshHandoffOriginOpenedTask = 4;
inline constexpr int kFreshHandoffOriginUnopenedMiddle = 5;
inline constexpr int kFreshHandoffOriginLegacyDirect = 6;

struct PlannerFrontierCandidate
{
    int agent_id = -1;
    int agent_location = -1;
    int goal_location = -1;
    int goal_index = -1;
    int lower_bound = 0;
    int next_location = -1;
    int next_conflict = 0;
    bool task_frontier_handoff = false;
    bool task_frontier_simulated_continuation = false;
    bool task_frontier_two_leg_first_at_next = false;
    int task_frontier_origin_bucket = 0;
    int task_frontier_carryover_age = -1;
    int task_frontier_refresh_count = 0;
    int task_frontier_same_source_goal_refresh_streak = 0;
    int task_frontier_origin_breakpoint_count = 0;
    int task_frontier_previous_origin_bucket = 0;
};

struct ExternalPlannerProposal
{
    bool success = false;
    int horizon = 0;
    int active_slots = 0;
    int step0_active_slots = 0;
    int step0_goal_close_agents = 0;
    int actionful_slots = 0;
    int requested_forward = 0;
    int accepted_forward = 0;
    int blocked_forward = 0;
    double blocked_forward_penalty = 0.0;
    double raw_blocked_forward_penalty = 0.0;
    std::string rejection_reason;
    std::string shadow_diagnostic_reason;
    std::string policy_name;
    std::string structural_lane = "unassigned";
    bool proposal_arbitration_handled_repair_fallbacks = false;
    std::vector<std::vector<Action>> actions;
    bool city_strict_builder_build_succeeded = false;
    bool city_strict_builder_subset_context_ready = false;
    int city_strict_builder_frontier_size = 0;
    int city_strict_builder_focus_agents = 0;
    int city_strict_builder_near_goal_agents = 0;
    int city_strict_builder_contested_agents = 0;
    int city_strict_builder_cluster_count = 0;
    int city_strict_builder_max_cluster_size = 0;
    int city_strict_builder_size2_near_goal_cluster_count = 0;
    int city_strict_builder_size2_contested_cluster_count = 0;
    int city_strict_builder_step0_focus_agents = 0;
    int city_strict_builder_step0_unresolved_forward_agents = 0;
    int city_strict_builder_step0_contested_forward_agents = 0;
    int city_strict_builder_step0_terminal_wait_agents = 0;
    int city_strict_builder_pair_bucket_count = 0;
    int city_strict_builder_pair_plus_one_candidate_count = 0;
    std::vector<int> city_strict_builder_cluster_size_histogram;
    std::vector<std::vector<int>> city_strict_builder_pair_bucket_agent_ids;
    std::vector<std::vector<int>> city_strict_builder_pair_plus_one_candidate_agent_ids;
    std::vector<std::vector<int>> city_strict_selector_candidate_cluster_agent_ids;
    std::vector<int> city_strict_selector_candidate_near_goal_counts;
    std::vector<int> city_strict_selector_candidate_contested_counts;
    std::vector<int> city_strict_selector_candidate_match_types;
    std::string city_strict_builder_rejection_reason = "n/a";
    std::string city_strict_selector_skip_reason = "n/a";
    int city_strict_selector_dependency_target_count = 0;
    int city_strict_selector_repair_agent_count = 0;
    int city_strict_selector_pair_plus_one_selected_count = 0;
    int city_strict_selector_contested_pair_selected_count = 0;
    std::vector<std::vector<int>> city_strict_selector_contested_pair_cluster_agent_ids;
};

enum class GoalCloseTerminalDecision
{
    abstain,
    commit,
    fallback,
};

enum class HugeInstanceProfile
{
    generic,
    iron_harvest,
};

enum class HugeInstancePhasePolicyKind
{
    generic,
    iron_harvest,
    warehouse_early_bounded,
};

struct HugeInstancePhasePolicy
{
    HugeInstancePhasePolicyKind kind = HugeInstancePhasePolicyKind::generic;
    int bounded_planner_max_timestep_default = -1;
    bool bounded_window_fallback_to_default_default = false;
    bool task_frontier_handoff_enabled_default = false;
    int task_frontier_handoff_relaxed_until_timestep = 0;
    int task_frontier_handoff_relaxed_max_staged_nonwait = 5;
    int task_frontier_handoff_steady_max_staged_nonwait = 5;
};

struct LargeInstanceYieldConversionProbe
{
    int requester_id = -1;
    int task_id = -1;
    int start_task_index = 0;
    int start_timestep = 0;
    int start_min_eta_ticks = 0;
    bool requester_task_event_10 = false;
    bool requester_task_event_50 = false;
    bool requester_task_event_200 = false;
    bool requester_task_event_300 = false;
    bool requester_eta_slack50_task_event = false;
    bool requester_delay_adjusted_eta_slack50_task_event = false;
    bool requester_eta_due_probe_started = false;
    bool requester_eta_due_task_event_10 = false;
    bool requester_eta_due_task_event_50 = false;
    bool requester_eta_due_delay_adjusted_task_event_50 = false;
    bool requester_eta_due_expired = false;
    bool requester_eta_due_delay_adjusted_expired = false;
    bool requester_eta_due_delay_seen = false;
    int requester_eta_due_start_timestep = 0;
    int requester_observed_delay_ticks = 0;
    int requester_delay_sample_timestep = -1;
    bool requester_delay_sample_in_delay = false;
    bool requester_reachable50_probe_started = false;
    bool requester_reachable50_task_event_50 = false;
    bool requester_reachable50_task_event_50_with_margin = false;
    bool requester_reachable50_eta_slack_task_event = false;
    bool requester_reachable50_delay_adjusted_eta_slack_task_event = false;
    bool requester_reachable50_expired = false;
    bool requester_reachable50_delay_seen = false;
    int requester_reachable50_start_timestep = 0;
    int requester_reachable50_start_min_eta_ticks = 0;
    int requester_reachable50_start_observed_delay_ticks = 0;
    bool any_task_event_10 = false;
    bool any_task_event_50 = false;
    bool any_task_event_200 = false;
    bool any_task_event_300 = false;
};

struct LargeInstanceRequesterCorridor
{
    int agent_id = -1;
    int task_id = -1;
    int task_index = 0;
    int target_location = -1;
    int eta_due_timestep = 0;
    int expire_timestep = 0;
};

struct LargeInstanceOptimisticTaskFrontier
{
    int task_id = -1;
    int official_index = -1;
    int target_index = -1;
    int source_goal_location = -1;
    int created_timestep = 0;
    int expire_timestep = 0;
    int blocked_source_system_eta_cycles = 0;
    int last_seen_timestep = 0;
    int origin_bucket = 0;
    int refresh_count = 0;
    int same_source_goal_refresh_streak = 0;
    int origin_breakpoint_count = 0;
    int previous_origin_bucket = 0;
    int last_origin_switch_timestep = -1;
    int last_origin_switch_from_bucket = 0;
    int last_origin_switch_same_source_goal = 0;
};

struct LargeInstanceOpenedFrontierWait
{
    int task_id = -1;
    int task_index = -1;
    int target_location = -1;
    int first_empty_timestep = 0;
    int last_seen_timestep = 0;
};

struct LargeInstanceOpenedWaitGuidedFollow
{
    int task_id = -1;
    int task_index = -1;
    int target_location = -1;
    int expire_timestep = 0;
};

struct ExternalPlannerPolicy
{
    std::string name = "balanced_default";
    bool enabled = true;
    bool commit_facade = true;
    int max_horizon = 6;
    double max_blocked_forward_ratio = 0.20;
    double min_actionful_ratio = 0.55;
    int min_active_agents = 16;
};

struct DetourChoice
{
    bool found = false;
    bool moved = false;
    int next_location = -1;
    Action action = Action::W;
    State next_state;
};

struct Step0FrontierStats
{
    int active_slots = 0;
    int projected_actionful_upper = 0;
    int projected_forward_requests = 0;
    int projected_distinct_forward_targets = 0;
    int goal_close_agents = 0;
    int conflict_forward_requests = 0;
    int stationary_candidates = 0;
};

struct LocalClusterAgent
{
    int agent_id = -1;
    int goal_location = -1;
    int lower_bound = 0;
    int next_location = -1;
    int next_conflict = 0;
    Action base_action = Action::W;
    bool dependency_target = false;
    bool requested_forward = false;
    bool yield_priority = false;
};

struct LocalActionOption
{
    Action action = Action::W;
    State next_state;
    int future_cost = INT_MAX / 8;
    int guidance_total = INT_MAX / 8;
    bool moved = false;
    bool goal_progress = false;
    bool goal_reached = false;
    bool base_action = false;
};

struct LocalClusterShadowEvaluation
{
    int actionful = 0;
    int accepted_forward = 0;
    int blocked_forward = 0;
};

struct LocalClusterJointObjective
{
    int accepted_forward_delta = 0;
    int blocked_forward_reduction = 0;
    int actionful_delta = 0;
    int dependency_accepted_forward = 0;
    int dependency_blocked_forward = 0;
    int accepted_forward = 0;
    int blocked_forward = 0;
    int yield_moved = 0;
    int actionful = 0;
    int option_score = 0;
};

struct LocalFocusClusterSummary
{
    int focus_agents = 0;
    int near_goal_agents = 0;
    int contested_agents = 0;
    int cluster_count = 0;
    int max_cluster_size = 0;
    int size2_near_goal_cluster_count = 0;
    int size2_contested_cluster_count = 0;
    std::vector<int> cluster_size_histogram;
};

struct WindowedSubsetFocusStats
{
    int focus_agents = 0;
    int unresolved_forward_agents = 0;
    int contested_forward_agents = 0;
    int terminal_wait_agents = 0;
};

struct OpenStructuredRepairShapeSummary
{
    bool eligible = false;
    std::string reason_bucket = "other";
    std::string shape = "unclassified";
    WindowedSubsetFocusStats step0_focus_stats;
    int step0_cluster_count = 0;
    int step0_max_cluster_size = 0;
    int step0_singleton_cluster_count = 0;
    int step0_large_cluster_count = 0;
};

struct OpenStructuredRolloutShadowMetrics
{
    int active_slots = 0;
    int actionful_slots = 0;
    int requested_forward = 0;
    int accepted_forward = 0;
    int blocked_forward = 0;
};

struct OpenStructuredRolloutShadowSummary
{
    bool checked = false;
    int apply_steps = 0;
    int rollout_steps = 0;
    std::string gate_reason = "rollout_not_checked";
    OpenStructuredRolloutShadowMetrics base;
    OpenStructuredRolloutShadowMetrics repair;
    int immediate_accepted_gain = 0;
    int immediate_actionful_gain = 0;
    int immediate_blocked_reduction = 0;
    int rollout_accepted_gain = 0;
    int rollout_actionful_gain = 0;
    int rollout_blocked_reduction = 0;
    int combined_accepted_gain = 0;
    int combined_actionful_gain = 0;
    int combined_blocked_reduction = 0;
};

struct EpibtMacroSecondaryAdmissionSummary
{
    bool checked = false;
    bool admitted = false;
    bool fallback_imminent = false;
    bool low_actionful_high_blocked = false;
    bool severe_blocked = false;
    bool high_rollout_gain = false;
    bool low_quality_combined_supported = false;
    std::string reason = "secondary_not_checked";
    int base_actionful_ratio_milli = 0;
    int base_blocked_ratio_milli = 0;
};

struct EpibtMacroPreRolloutAdmissionSummary
{
    bool checked = false;
    bool admitted = false;
    bool fallback_imminent = false;
    bool low_actionful_high_blocked = false;
    bool severe_blocked = false;
    bool immediate_strong_gain = false;
    bool low_quality_immediate_supported = false;
    std::string reason = "pre_rollout_not_checked";
    int base_actionful_ratio_milli = 0;
    int base_blocked_ratio_milli = 0;
    int immediate_accepted_gain = 0;
    int immediate_blocked_reduction = 0;
};

struct EpibtMacroBaseAdmissionSummary
{
    bool checked = false;
    bool admitted = false;
    bool high_blocked_count = false;
    bool low_actionful_ratio = false;
    bool high_blocked_ratio = false;
    bool fallback_imminent = false;
    std::string reason = "base_gate_not_checked";
    int base_actionful_ratio_milli = 0;
    int base_blocked_ratio_milli = 0;
};

struct ProposalArbitrationCandidate
{
    std::string source;
    ExternalPlannerProposal proposal;
    OpenStructuredRolloutShadowSummary rollout_summary;
    bool is_base_window = false;
    bool eligible = false;
    bool rollout_pre_gate_skipped = false;
    bool rollout_base_cache_hit = false;
    bool budget_skipped = false;
    int budget_remaining_ms = 0;
    int budget_required_ms = 0;
    std::string budget_skip_reason = "not_budget_skipped";
    int combined_accepted_gain = 0;
    int combined_blocked_reduction = 0;
    int combined_actionful_gain = 0;
};

struct ProposalArbitrationRolloutBaseCache
{
    bool ready = false;
    int apply_steps = 0;
    int rollout_steps = 0;
    OpenStructuredRolloutShadowMetrics metrics;
};

struct ShortHorizonSubsetContext
{
    bool step0_ready = false;
    bool step1_ready = false;
    int frontier_size = 0;
    int horizon = 0;
    WindowedSubsetFocusStats step0_focus_stats;
    WindowedSubsetFocusStats step1_focus_stats;
    LocalFocusClusterSummary step0_local_focus_summary;
    LocalFocusClusterSummary step1_local_focus_summary;
    std::vector<int> step0_unresolved_forward_agent_ids;
    std::vector<int> step0_contested_next_hop_agent_ids;
    std::vector<int> step0_near_goal_agent_ids;
    std::vector<std::vector<int>> step0_local_cluster_agent_ids;
    std::vector<std::vector<int>> step0_selector_candidate_cluster_agent_ids;
    std::vector<int> step0_selector_candidate_near_goal_counts;
    std::vector<int> step0_selector_candidate_contested_counts;
    std::vector<int> step0_selector_candidate_match_types;
    std::vector<std::vector<int>> step0_city_pair_bucket_agent_ids;
    std::vector<std::vector<int>> step0_city_pair_plus_one_candidate_agent_ids;
    int step0_city_pair_bucket_count = 0;
    int step0_city_pair_plus_one_candidate_count = 0;
    int base_actionful_slots = 0;
    int base_requested_forward = 0;
    int base_accepted_forward = 0;
    int base_blocked_forward = 0;
    std::string base_rejection_reason;
};

struct ExternalFacadeBuildResult
{
    ExternalPlannerPolicy policy;
    ExternalPlannerProposal proposal;
    ShortHorizonSubsetContext subset_context;
    Step0FrontierStats step0_stats;
    bool sparse_mode = false;
    bool allow_generic_open_detour = false;
    bool require_sparse_detour_streak = false;
    double blocked_cluster_mass = 0.0;
};

enum class PrimaryPlannerLane
{
    unassigned,
    arena_cooldown,
    policy_disabled,
    city_strict_disabled_bridge,
    city_strict_subset_primary,
    city_strict_local_cluster_arbitration,
    base_window_build_reject,
    base_window_commit,
    dense_structured_shadow_commit,
    base_window_reject,
    goal_close_bypass,
    goal_close_terminal_selector,
    open_blocked_bypass,
    sparse_step0_bypass,
    open_structured_shadow_repair,
    epibt_macro_primary,
    windowed_primary_subset_repair,
    windowed_subset_repair,
    local_cluster_terminal,
    default_planner_fallback,
};

struct PrimaryPlannerFrame
{
    int min_plan_steps = 0;
    int initial_active_agents = 0;
    ExternalPlannerPolicy policy;
    ExternalFacadeBuildResult build_result;
    bool build_attempted = false;
    bool build_succeeded = false;
};

struct CitySubsetPrimarySelection
{
    std::unordered_set<int> repair_agent_ids;
    std::unordered_set<int> dependency_target_agent_ids;
    std::vector<std::vector<int>> selector_pair_plus_one_cluster_agent_ids;
    std::vector<std::vector<int>> selector_contested_pair_cluster_agent_ids;
};

struct CityStep0PairCandidateSummary
{
    int pair_bucket_count = 0;
    int pair_plus_one_candidate_count = 0;
    std::vector<std::vector<int>> pair_bucket_agent_ids;
    std::vector<std::vector<int>> pair_plus_one_candidate_agent_ids;
};

struct EpibtMacroOperation
{
    int depth = 0;
    std::vector<Action> actions;
};

struct EpibtBaseReservationLayer
{
    std::unordered_map<int, int> location_counts;
    std::unordered_map<std::uint64_t, int> edge_counts;
    std::vector<int> agent_locations;
    std::vector<std::uint64_t> agent_edges;
};

struct EpibtMacroDiagnosticSummary
{
    int catalog_depth3_ops = 0;
    int catalog_depth4_ops = 0;
    int frontier_size = 0;
    int candidate_agents = 0;
    int agents_with_valid_ops = 0;
    int valid_ops = 0;
    int footprint_conflicts = 0;
    int endpoint_conflicts = 0;
    int best_score = INT_MIN;
    int best_agent = -1;
    int best_depth = 0;
    int best_forward_steps = 0;
};

enum class WindowedSubsetDispatchDecision
{
    proceed,
    skip_cluster_count_gate,
    skip_too_wide,
};

struct LargeInstanceTaskFrontierInfo
{
    bool assigned = false;
    bool close_to_next = false;
    bool final_leg = false;
    bool critical = false;
    bool opened_wait_priority = false;
    bool opened_wait_guided_follow = false;
    int task_id = -1;
    int next_index = 0;
    int task_size = 0;
    int next_location = -1;
    int distance_to_next = std::numeric_limits<int>::max() / 4;
    int priority_score = 0;
};

struct LargeInstanceFreshHandoffProposal
{
    int frontier_index = -1;
    int agent_id = -1;
    int task_id = -1;
    int official_index = -1;
    int target_index = -1;
    int goal_location = -1;
    int source_goal_location = -1;
    int target_conflict = 0;
    int source_conflict = 0;
    int score = 0;
    int priority_score = 0;
    int staged_nonwait = 0;
    int heading_bucket = 3;
    int source_distance = std::numeric_limits<int>::max() / 4;
    int carryover_age = 0;
    int carryover_span = 0;
    int blocked_source_system_eta_cycles = 0;
    int origin_bucket = 0;
    bool critical = false;
    bool opened_wait_priority = false;
    bool opened_wait_guided_follow = false;
    bool close_to_next = false;
    bool promoted_from_carryover_system_eta = false;
    bool two_leg_first_at_next = false;
    bool unopened_nonfinal = false;
};

extern ExternalPlannerDiagnostics external_planner_diagnostics_accumulator;
extern int current_planner_cycle_value;
extern int next_planner_cycle_value;
extern int arena_external_facade_cooldown_remaining;
extern HugeInstanceProfile active_huge_instance_profile;
extern bool last_huge_instance_bounded_quality_rejected;
extern std::vector<LargeInstanceYieldConversionProbe> large_instance_yield_conversion_probes;
extern std::unordered_map<int, LargeInstanceRequesterCorridor> large_instance_requester_corridors;
extern std::unordered_map<int, LargeInstanceOptimisticTaskFrontier>
    large_instance_optimistic_task_frontiers;
extern std::unordered_map<int, LargeInstanceOpenedFrontierWait>
    large_instance_opened_frontier_waits;
extern std::unordered_map<int, LargeInstanceOpenedWaitGuidedFollow>
    large_instance_opened_wait_guided_follows;
extern std::unordered_map<std::uint64_t, int>
    large_instance_opened_wait_guided_next_location_cache;
extern std::unordered_map<std::uint64_t, int> large_instance_exact_eta_cache;
extern int large_instance_exact_eta_cache_map_size;
extern std::unordered_map<int, int> large_instance_last_task_indices;
extern int large_instance_last_any_task_event_timestep;
extern bool large_instance_task_progress_observer_initialized;
extern int huge_instance_planner_final_close_filter_distance_override;
extern int huge_instance_planner_final_close_filter_neighbor_radius_override;
extern int huge_instance_planner_final_close_filter_max_kept_override;
extern int huge_instance_planner_final_close_filter_dependency_depth_override;
extern int huge_instance_planner_final_close_priority_first_override;
extern int huge_instance_planner_final_close_require_blocked_override;

}  // namespace CombinedTrackPlanner
