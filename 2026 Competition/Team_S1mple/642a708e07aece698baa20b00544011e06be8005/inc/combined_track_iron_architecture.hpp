#pragma once

#include "SharedEnv.h"

namespace CombinedTrackIronArchitecture {

bool enabled(const SharedEnvironment& env);
bool planner_enabled_by_default(const SharedEnvironment& env);
bool scheduler_enabled_by_default(const SharedEnvironment& env);

int rolling_horizon_window(const SharedEnvironment& env);
int rolling_horizon_replan_interval(const SharedEnvironment& env);
int assignment_congestion_weight(const SharedEnvironment& env);
int completion_congestion_start_timestep(const SharedEnvironment& env);
bool default_fallback_safe_forward_repair_enabled(const SharedEnvironment& env);
int default_fallback_safe_forward_repair_budget(const SharedEnvironment& env);
int default_fallback_safe_forward_repair_min_distance(
    const SharedEnvironment& env);
bool long_admission_owner_route_slot_enabled(const SharedEnvironment& env);
bool near_completion_owner_route_slot_enabled(const SharedEnvironment& env);
bool bucket4_raw_owner_route_slot_enabled(const SharedEnvironment& env);
bool bucket4_raw_owner_progress_diagnostics_enabled(
    const SharedEnvironment& env);
int long_admission_owner_route_slot_start_timestep(
    const SharedEnvironment& env);
int near_completion_owner_route_slot_start_timestep(
    const SharedEnvironment& env);
int bucket4_raw_owner_route_slot_start_timestep(
    const SharedEnvironment& env);
bool long_admission_owner_frontier_priority_enabled(
    const SharedEnvironment& env);
int long_admission_owner_frontier_priority_start_timestep(
    const SharedEnvironment& env);
int long_admission_owner_frontier_priority_bonus(
    const SharedEnvironment& env);
int long_admission_owner_route_slot_ttl(const SharedEnvironment& env);
int near_completion_owner_route_slot_ttl(const SharedEnvironment& env);
int bucket4_raw_owner_route_slot_ttl(const SharedEnvironment& env);
int long_admission_owner_min_total_bucket(const SharedEnvironment& env);
int long_admission_owner_min_remaining_bucket(const SharedEnvironment& env);
int bucket4_raw_owner_max_total_cost(const SharedEnvironment& env);
int bucket4_raw_owner_max_remaining_cost(const SharedEnvironment& env);
void record_long_admission_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id,
    int pickup_cost,
    int remaining_cost,
    int total_cost);
bool is_long_admission_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id);
void prune_long_admission_owners(
    const SharedEnvironment& env,
    int timestep);
void record_near_completion_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id,
    int pickup_cost,
    int remaining_cost,
    int total_cost);
bool is_near_completion_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id);
void prune_near_completion_owners(
    const SharedEnvironment& env,
    int timestep);
void record_bucket4_raw_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id,
    int pickup_cost,
    int remaining_cost,
    int total_cost);
bool is_bucket4_raw_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id);
void prune_bucket4_raw_owners(
    const SharedEnvironment& env,
    int timestep);
void emit_bucket4_raw_owner_progress_diagnostics_if_due(
    const SharedEnvironment& env,
    int timestep);

const char* lane_name();
void record_planner_entry(const SharedEnvironment& env);
void record_scheduler_entry(const SharedEnvironment& env);

} // namespace CombinedTrackIronArchitecture
