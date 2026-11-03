#pragma once

#include "combined_track_planner_internal.hpp"

State rollout_next_state_simple(
    const State& state,
    Action action,
    const SharedEnvironment& env);
bool try_forward_next_location(
    const SharedEnvironment& env,
    const State& state,
    int& next_location);
int sanitize_invalid_forward_actions(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions);
bool try_resolve_action_for_next_location(
    const State& prev_state,
    int next_location,
    const SharedEnvironment& env,
    Action& action);
int large_instance_manhattan_distance(
    const SharedEnvironment& env,
    int from_location,
    int target_location);
bool huge_instance_warehouse_early_bounded_relaxed_phase(
    const SharedEnvironment& env);
bool huge_instance_dynamic_fresh_handoff_budget_enabled(
    const SharedEnvironment& env);
int huge_instance_dynamic_fresh_handoff_budget(
    int active_cap,
    int critical_requesters,
    int opened_wait_requesters);
LargeInstanceTaskFrontierInfo large_instance_task_frontier_info(
    const SharedEnvironment& env,
    int agent_id,
    const State& state);
int large_instance_fresh_handoff_proposal_score(
    const LargeInstanceTaskFrontierInfo& info,
    int staged_nonwait);
int huge_instance_planner_active_cap(const SharedEnvironment& env);
int large_instance_agent_staged_nonwait_count(
    const SharedEnvironment& env,
    int agent_id,
    int early_exit_limit);
void update_large_instance_task_progress_observer(const SharedEnvironment& env);
void refresh_large_instance_yield_conversion_probes(const SharedEnvironment& env);
void refresh_large_instance_requester_corridors(const SharedEnvironment& env);
void refresh_large_instance_opened_wait_guided_follows(const SharedEnvironment& env);
