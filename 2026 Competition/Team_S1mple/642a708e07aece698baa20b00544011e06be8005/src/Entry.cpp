#include "Entry.h"
#include "Tasks.h"
#include "combined_track_cuda.h"
#include "combined_track_planner.h"
#include "utils.h"
#include "heuristics.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>

namespace {

constexpr double kArenaAcceptedCostShadowDefaultThresholdMs = 8000.0;

bool benchmark_timing_enabled()
{
    const char* value = std::getenv("LORR_ENTRY_TIMING_STDOUT");
    return value != nullptr && value[0] != '\0' && std::string(value) != "0";
}

bool entry_trace_env_int(const char* name, int& value)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return false;
    char* parse_end = nullptr;
    const long parsed = std::strtol(raw, &parse_end, 10);
    if (parse_end == raw)
        return false;
    value = static_cast<int>(std::max<long>(
        std::numeric_limits<int>::min(),
        std::min<long>(parsed, std::numeric_limits<int>::max())));
    return true;
}

bool entry_trace_env_enabled(const char* name, bool default_value)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return default_value;
    return std::string(raw) != "0";
}

bool entry_boundary_trace_matches(const SharedEnvironment& env)
{
    const int timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    int exact_timestep = -1;
    int begin_timestep = -1;
    int end_timestep = -1;
    entry_trace_env_int("LORR_ENTRY_BOUNDARY_TRACE_TIMESTEP", exact_timestep);
    entry_trace_env_int("LORR_ENTRY_BOUNDARY_TRACE_TIMESTEP_BEGIN", begin_timestep);
    entry_trace_env_int("LORR_ENTRY_BOUNDARY_TRACE_TIMESTEP_END", end_timestep);

    const bool exact_enabled = exact_timestep >= 0;
    const bool range_enabled = begin_timestep >= 0 && end_timestep >= 0;
    if (!exact_enabled && !range_enabled &&
        !entry_trace_env_enabled("LORR_ENTRY_BOUNDARY_TRACE_ENABLE", false))
    {
        return false;
    }
    if (exact_enabled)
        return timestep == exact_timestep;
    if (range_enabled)
    {
        const int lo = std::min(begin_timestep, end_timestep);
        const int hi = std::max(begin_timestep, end_timestep);
        return timestep >= lo && timestep <= hi;
    }
    return true;
}

void mix_entry_trace_value(std::uint64_t& hash, int value)
{
    const std::uint64_t mixed =
        static_cast<std::uint64_t>(static_cast<std::uint32_t>(value));
    hash ^= mixed + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2);
}

int entry_action_trace_value(Action action)
{
    switch (action)
    {
    case Action::FW:
        return 1;
    case Action::CR:
        return 2;
    case Action::CCR:
        return 3;
    case Action::W:
        return 4;
    case Action::NA:
    default:
        return 0;
    }
}

std::uint64_t hash_entry_int_vector(const std::vector<int>& values)
{
    std::uint64_t hash = 1469598103934665603ULL;
    mix_entry_trace_value(hash, static_cast<int>(values.size()));
    for (std::size_t index = 0; index < values.size(); ++index)
    {
        mix_entry_trace_value(hash, static_cast<int>(index));
        mix_entry_trace_value(hash, values[index]);
    }
    return hash;
}

std::uint64_t hash_entry_goal_locations(
    const std::vector<std::vector<std::pair<int, int>>>& goal_locations)
{
    std::uint64_t hash = 1469598103934665603ULL;
    mix_entry_trace_value(hash, static_cast<int>(goal_locations.size()));
    for (std::size_t agent = 0; agent < goal_locations.size(); ++agent)
    {
        mix_entry_trace_value(hash, static_cast<int>(agent));
        mix_entry_trace_value(hash, static_cast<int>(goal_locations[agent].size()));
        for (const auto& goal : goal_locations[agent])
        {
            mix_entry_trace_value(hash, goal.first);
            mix_entry_trace_value(hash, goal.second);
        }
    }
    return hash;
}

std::uint64_t hash_entry_scheduled_tasks(
    const SharedEnvironment& env,
    const std::vector<int>& schedule)
{
    std::uint64_t hash = 1469598103934665603ULL;
    mix_entry_trace_value(hash, static_cast<int>(schedule.size()));
    for (std::size_t agent = 0; agent < schedule.size(); ++agent)
    {
        const int task_id = schedule[agent];
        mix_entry_trace_value(hash, static_cast<int>(agent));
        mix_entry_trace_value(hash, task_id);
        const auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        mix_entry_trace_value(hash, task.t_revealed);
        mix_entry_trace_value(hash, task.t_completed);
        mix_entry_trace_value(hash, task.agent_assigned);
        mix_entry_trace_value(hash, task.idx_next_loc);
        mix_entry_trace_value(hash, static_cast<int>(task.locations.size()));
        for (int location : task.locations)
        {
            mix_entry_trace_value(hash, location);
        }
    }
    return hash;
}

std::uint64_t hash_entry_actions(const std::vector<std::vector<Action>>& actions)
{
    std::uint64_t hash = 1469598103934665603ULL;
    mix_entry_trace_value(hash, static_cast<int>(actions.size()));
    for (std::size_t agent = 0; agent < actions.size(); ++agent)
    {
        mix_entry_trace_value(hash, static_cast<int>(agent));
        mix_entry_trace_value(hash, static_cast<int>(actions[agent].size()));
        for (Action action : actions[agent])
        {
            mix_entry_trace_value(hash, entry_action_trace_value(action));
        }
    }
    return hash;
}

int count_entry_assigned(const std::vector<int>& schedule)
{
    int assigned = 0;
    for (int task_id : schedule)
    {
        if (task_id >= 0)
            assigned += 1;
    }
    return assigned;
}

int count_entry_nonwait_actions(const std::vector<std::vector<Action>>& actions)
{
    int count = 0;
    for (const auto& agent_actions : actions)
    {
        for (Action action : agent_actions)
        {
            if (action != Action::W && action != Action::NA)
                count += 1;
        }
    }
    return count;
}

void emit_entry_boundary_trace(
    const SharedEnvironment& env,
    const char* phase,
    const std::vector<int>& proposed_schedule,
    const Plan* plan)
{
    if (!entry_boundary_trace_matches(env))
        return;
    const int timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    const std::uint64_t plan_hash =
        plan != nullptr ? hash_entry_actions(plan->actions) : 0;
    const int plan_nonwait =
        plan != nullptr ? count_entry_nonwait_actions(plan->actions) : 0;
    std::cout << "[LORR_ENTRY_BOUNDARY_TRACE]"
              << " timestep=" << timestep
              << " phase=" << phase
              << " schedule_hash=" << hash_entry_int_vector(proposed_schedule)
              << " assigned=" << count_entry_assigned(proposed_schedule)
              << " current_schedule_hash=" << hash_entry_int_vector(env.curr_task_schedule)
              << " goal_hash=" << hash_entry_goal_locations(env.goal_locations)
              << " scheduled_task_hash="
              << hash_entry_scheduled_tasks(env, proposed_schedule)
              << " current_task_hash="
              << hash_entry_scheduled_tasks(env, env.curr_task_schedule)
              << " new_tasks_hash=" << hash_entry_int_vector(env.new_tasks)
              << " new_freeagents_hash=" << hash_entry_int_vector(env.new_freeagents)
              << " plan_hash=" << plan_hash
              << " plan_nonwait=" << plan_nonwait
              << std::endl;
}

double arena_accepted_cost_shadow_threshold_ms()
{
    const char* value = std::getenv("LORR_ARENA_ACCEPTED_COST_SHADOW_THRESHOLD_MS");
    if (value == nullptr || value[0] == '\0')
        return kArenaAcceptedCostShadowDefaultThresholdMs;

    char* parse_end = nullptr;
    const double parsed = std::strtod(value, &parse_end);
    if (parse_end == value || parsed <= 0.0)
        return kArenaAcceptedCostShadowDefaultThresholdMs;

    return parsed;
}

bool should_probe_arena_accepted_cost_shadow(
    const CombinedTrackPlanner::ExternalPlannerDiagnostics& planner_diagnostics)
{
    return planner_diagnostics.last_used_facade == 1 &&
           planner_diagnostics.last_profile == "arena_balanced" &&
           planner_diagnostics.last_reason == "accepted";
}

} // namespace

// The initialize function will be called by competition system at the preprocessing stage.
// Implement the initialize functions of the planner and scheduler to load or compute auxiliary data.
// Note that, this function runs untill preprocess_time_limit (in milliseconds) is reached.
// This is an offline step, after it completes then evaluation begins.
void Entry::initialize(int preprocess_time_limit)
{
    scheduler->initialize(preprocess_time_limit);
    planner->initialize(preprocess_time_limit);
}

//The compute function will be called by competition system on each timestep.
//It computes:
//  1. a schedule that specifies which agent complete which task.
//  2. a next action that specifies how each agent should move in the next timestep.
//NB: the parameter time_limit is specified in milliseconds.
void Entry::compute(int time_limit, Plan & plan, std::vector<int> & proposed_schedule)
{
    const auto compute_start = std::chrono::steady_clock::now();

    //call the task scheduler to assign tasks to agents
    const auto scheduler_start = std::chrono::steady_clock::now();
    scheduler->plan(time_limit,proposed_schedule);
    const auto scheduler_end = std::chrono::steady_clock::now();
    emit_entry_boundary_trace(*env, "after_scheduler", proposed_schedule, nullptr);

    //then update the first unfinished errand/location of tasks for planner reference
    update_goal_locations(proposed_schedule);
    emit_entry_boundary_trace(*env, "after_goal_update", proposed_schedule, nullptr);
    
    //call the planner to compute the actions
    const auto planner_start = std::chrono::steady_clock::now();
    planner->plan(time_limit,plan);
    const auto planner_end = std::chrono::steady_clock::now();
    emit_entry_boundary_trace(*env, "after_planner", proposed_schedule, &plan);

    if (benchmark_timing_enabled())
    {
        const double compute_ms =
            std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                planner_end - compute_start)
                .count();
        const double scheduler_ms =
            std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                scheduler_end - scheduler_start)
                .count();
        const double planner_ms =
            std::chrono::duration_cast<std::chrono::duration<double, std::milli>>(
                planner_end - planner_start)
                .count();
        std::cout << "[LORR_ENTRY_TIMING] compute_ms=" << compute_ms
                  << " scheduler_ms=" << scheduler_ms
                  << " planner_ms=" << planner_ms
                  << " time_limit_ms=" << time_limit
                  << std::endl;

        const CombinedTrackCuda::RelaxDiagnostics relax_diagnostics =
            CombinedTrackCuda::take_relax_diagnostics_delta();
        std::cout << "[LORR_CUDA_RELAX]"
                  << " fused_chunks=" << relax_diagnostics.fused_chunks
                  << " fallback_chunks=" << relax_diagnostics.fallback_chunks
                  << " fused_kernel_launches=" << relax_diagnostics.fused_kernel_launches
                  << " fallback_kernel_launches="
                  << relax_diagnostics.fallback_kernel_launches
                  << " fused_target_batch_hits="
                  << relax_diagnostics.fused_target_batch_hits
                  << " fused_target_batch_sum="
                  << relax_diagnostics.fused_target_batch_sum
                  << " fused_target_batch_max="
                  << relax_diagnostics.fused_target_batch_max
                  << std::endl;

        const CombinedTrackPlanner::ExternalPlannerDiagnostics planner_diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();
        const double accepted_cost_shadow_threshold_ms =
            arena_accepted_cost_shadow_threshold_ms();
        const bool accepted_cost_shadow_probe =
            should_probe_arena_accepted_cost_shadow(planner_diagnostics);
        const bool accepted_cost_shadow_reject =
            accepted_cost_shadow_probe && planner_ms >= accepted_cost_shadow_threshold_ms;
        const char* accepted_cost_shadow_reason =
            !accepted_cost_shadow_probe ? "n/a"
                                        : (accepted_cost_shadow_reject
                                               ? "planner_cost_ge_threshold"
                                               : "pass");
        std::cout << "[LORR_EXTERNAL_PLANNER]"
                  << " facade_successes=" << planner_diagnostics.facade_successes
                  << " facade_fallbacks=" << planner_diagnostics.facade_fallbacks
                  << " active_slots=" << planner_diagnostics.active_slots
                  << " actionful_slots=" << planner_diagnostics.actionful_slots
                  << " requested_fw=" << planner_diagnostics.requested_forward
                  << " accepted_fw=" << planner_diagnostics.accepted_forward
                  << " blocked_fw=" << planner_diagnostics.blocked_forward
                  << " sparse_step0_shadow_probes="
                  << planner_diagnostics.sparse_step0_shadow_probes
                  << " sparse_step0_shadow_solved_clusters="
                  << planner_diagnostics.sparse_step0_shadow_solved_clusters
                  << " sparse_step0_shadow_improved_clusters="
                  << planner_diagnostics.sparse_step0_shadow_improved_clusters
                  << " sparse_step0_shadow_cluster_agents="
                  << planner_diagnostics.sparse_step0_shadow_cluster_agents
                  << " sparse_step0_shadow_max_cluster_size="
                  << planner_diagnostics.sparse_step0_shadow_max_cluster_size
                  << " sparse_step0_shadow_baseline_actionful="
                  << planner_diagnostics.sparse_step0_shadow_baseline_actionful
                  << " sparse_step0_shadow_baseline_accepted_fw="
                  << planner_diagnostics.sparse_step0_shadow_baseline_accepted_forward
                  << " sparse_step0_shadow_step2_actionful="
                  << planner_diagnostics.sparse_step0_shadow_step2_actionful
                  << " sparse_step0_shadow_step2_accepted_fw="
                  << planner_diagnostics.sparse_step0_shadow_step2_accepted_forward
                  << " destroy_repair_shadow_probes="
                  << planner_diagnostics.destroy_repair_shadow_probes
                  << " destroy_repair_shadow_solved_clusters="
                  << planner_diagnostics.destroy_repair_shadow_solved_clusters
                  << " destroy_repair_shadow_improved_clusters="
                  << planner_diagnostics.destroy_repair_shadow_improved_clusters
                  << " destroy_repair_shadow_cluster_agents="
                  << planner_diagnostics.destroy_repair_shadow_cluster_agents
                  << " destroy_repair_shadow_max_cluster_size="
                  << planner_diagnostics.destroy_repair_shadow_max_cluster_size
                  << " destroy_repair_shadow_baseline_actionful="
                  << planner_diagnostics.destroy_repair_shadow_baseline_actionful
                  << " destroy_repair_shadow_baseline_accepted_fw="
                  << planner_diagnostics.destroy_repair_shadow_baseline_accepted_forward
                  << " destroy_repair_shadow_repair_actionful="
                  << planner_diagnostics.destroy_repair_shadow_repair_actionful
                  << " destroy_repair_shadow_repair_accepted_fw="
                  << planner_diagnostics.destroy_repair_shadow_repair_accepted_forward
                  << " blocked_forward_shadow_probes="
                  << planner_diagnostics.blocked_forward_shadow_probes
                  << " blocked_forward_shadow_solved_clusters="
                  << planner_diagnostics.blocked_forward_shadow_solved_clusters
                  << " blocked_forward_shadow_improved_clusters="
                  << planner_diagnostics.blocked_forward_shadow_improved_clusters
                  << " blocked_forward_shadow_cluster_agents="
                  << planner_diagnostics.blocked_forward_shadow_cluster_agents
                  << " blocked_forward_shadow_max_cluster_size="
                  << planner_diagnostics.blocked_forward_shadow_max_cluster_size
                  << " blocked_forward_shadow_baseline_actionful="
                  << planner_diagnostics.blocked_forward_shadow_baseline_actionful
                  << " blocked_forward_shadow_baseline_accepted_fw="
                  << planner_diagnostics.blocked_forward_shadow_baseline_accepted_forward
                  << " blocked_forward_shadow_repair_actionful="
                  << planner_diagnostics.blocked_forward_shadow_repair_actionful
                  << " blocked_forward_shadow_repair_accepted_fw="
                  << planner_diagnostics.blocked_forward_shadow_repair_accepted_forward
                  << " windowed_subset_profile_episodes="
                  << planner_diagnostics.windowed_subset_profile_episodes
                  << " windowed_subset_profile_focus_agents="
                  << planner_diagnostics.windowed_subset_profile_focus_agents
                  << " windowed_subset_profile_unresolved_forward_agents="
                  << planner_diagnostics.windowed_subset_profile_unresolved_forward_agents
                  << " windowed_subset_profile_contested_forward_agents="
                  << planner_diagnostics.windowed_subset_profile_contested_forward_agents
                  << " windowed_subset_profile_terminal_wait_agents="
                  << planner_diagnostics.windowed_subset_profile_terminal_wait_agents
                  << " windowed_subset_profile_cluster_count="
                  << planner_diagnostics.windowed_subset_profile_cluster_count
                  << " windowed_subset_profile_max_cluster_size="
                  << planner_diagnostics.windowed_subset_profile_max_cluster_size
                  << " windowed_subset_profile_repaired_clusters="
                  << planner_diagnostics.windowed_subset_profile_repaired_clusters
                  << " windowed_subset_profile_improved_clusters="
                  << planner_diagnostics.windowed_subset_profile_improved_clusters
                  << " windowed_subset_profile_repaired_agents="
                  << planner_diagnostics.windowed_subset_profile_repaired_agents
                  << " windowed_subset_attempts="
                  << planner_diagnostics.windowed_subset_attempts
                  << " windowed_subset_commits="
                  << planner_diagnostics.windowed_subset_commits
                  << " windowed_subset_fallbacks="
                  << planner_diagnostics.windowed_subset_fallbacks
                  << " last_used_facade=" << planner_diagnostics.last_used_facade
                  << " last_horizon=" << planner_diagnostics.last_horizon
                  << " last_profile=" << planner_diagnostics.last_profile
                  << " last_reason=" << planner_diagnostics.last_reason
                  << " windowed_subset_preattempt_shadow_hits="
                  << planner_diagnostics.windowed_subset_preattempt_shadow_hits
                  << " windowed_subset_preattempt_shadow_commits="
                  << planner_diagnostics.windowed_subset_preattempt_shadow_commits
                  << " windowed_subset_preattempt_shadow_no_gain="
                  << planner_diagnostics.windowed_subset_preattempt_shadow_no_gain
                  << " windowed_subset_low_forward_mass_shadow_hits="
                  << planner_diagnostics.windowed_subset_low_forward_mass_shadow_hits
                  << " windowed_subset_low_forward_mass_shadow_commits="
                  << planner_diagnostics.windowed_subset_low_forward_mass_shadow_commits
                  << " windowed_subset_low_forward_mass_shadow_no_gain="
                  << planner_diagnostics.windowed_subset_low_forward_mass_shadow_no_gain
                  << " windowed_subset_singleton_fragmented_shadow_hits="
                  << planner_diagnostics.windowed_subset_singleton_fragmented_shadow_hits
                  << " windowed_subset_singleton_fragmented_shadow_commits="
                  << planner_diagnostics.windowed_subset_singleton_fragmented_shadow_commits
                  << " windowed_subset_singleton_fragmented_shadow_no_gain="
                  << planner_diagnostics.windowed_subset_singleton_fragmented_shadow_no_gain
                  << " two_cluster_shadow_probes="
                  << planner_diagnostics.two_cluster_shadow_probes
                  << " two_cluster_shadow_improved_probes="
                  << planner_diagnostics.two_cluster_shadow_improved_probes
                  << " two_cluster_shadow_cluster_agents="
                  << planner_diagnostics.two_cluster_shadow_cluster_agents
                  << " two_cluster_shadow_cluster_count="
                  << planner_diagnostics.two_cluster_shadow_cluster_count
                  << " two_cluster_shadow_max_cluster_size="
                  << planner_diagnostics.two_cluster_shadow_max_cluster_size
                  << " two_cluster_shadow_baseline_actionful="
                  << planner_diagnostics.two_cluster_shadow_baseline_actionful
                  << " two_cluster_shadow_baseline_accepted_fw="
                  << planner_diagnostics.two_cluster_shadow_baseline_accepted_forward
                  << " two_cluster_shadow_baseline_blocked_fw="
                  << planner_diagnostics.two_cluster_shadow_baseline_blocked_forward
                  << " two_cluster_shadow_repair_actionful="
                  << planner_diagnostics.two_cluster_shadow_repair_actionful
                  << " two_cluster_shadow_repair_accepted_fw="
                  << planner_diagnostics.two_cluster_shadow_repair_accepted_forward
                  << " two_cluster_shadow_repair_blocked_fw="
                  << planner_diagnostics.two_cluster_shadow_repair_blocked_forward
                  << " carry_over_shadow_probes="
                  << planner_diagnostics.carry_over_shadow_probes
                  << " carry_over_shadow_improved_probes="
                  << planner_diagnostics.carry_over_shadow_improved_probes
                  << " carry_over_shadow_cluster_agents="
                  << planner_diagnostics.carry_over_shadow_cluster_agents
                  << " carry_over_shadow_overlap_agents="
                  << planner_diagnostics.carry_over_shadow_overlap_agents
                  << " carry_over_shadow_step0_max_cluster_size="
                  << planner_diagnostics.carry_over_shadow_step0_max_cluster_size
                  << " carry_over_shadow_step1_max_cluster_size="
                  << planner_diagnostics.carry_over_shadow_step1_max_cluster_size
                  << " carry_over_shadow_baseline_actionful="
                  << planner_diagnostics.carry_over_shadow_baseline_actionful
                  << " carry_over_shadow_baseline_accepted_fw="
                  << planner_diagnostics.carry_over_shadow_baseline_accepted_forward
                  << " carry_over_shadow_baseline_blocked_fw="
                  << planner_diagnostics.carry_over_shadow_baseline_blocked_forward
                  << " carry_over_shadow_repair_actionful="
                  << planner_diagnostics.carry_over_shadow_repair_actionful
                  << " carry_over_shadow_repair_accepted_fw="
                  << planner_diagnostics.carry_over_shadow_repair_accepted_forward
                  << " carry_over_shadow_repair_blocked_fw="
                  << planner_diagnostics.carry_over_shadow_repair_blocked_forward
                  << std::endl;
        std::cout << "[LORR_HUGE_BOUNDED_PLANNER]"
                  << " invocations=" << planner_diagnostics.huge_bounded_invocations
                  << " profile_generic_invocations="
                  << planner_diagnostics
                         .huge_bounded_profile_generic_invocations
                  << " profile_iron_harvest_invocations="
                  << planner_diagnostics
                         .huge_bounded_profile_iron_harvest_invocations
                  << " selected=" << planner_diagnostics.huge_bounded_selected
                  << " actionful=" << planner_diagnostics.huge_bounded_actionful
                  << " forward=" << planner_diagnostics.huge_bounded_forward
                  << " blocked_forward="
                  << planner_diagnostics.huge_bounded_blocked_forward
                  << " idle_pushes="
                  << planner_diagnostics.huge_bounded_idle_pushes
                  << " idle_rotations="
                  << planner_diagnostics.huge_bounded_idle_rotations
                  << " forced_local_moves="
                  << planner_diagnostics.huge_bounded_forced_local_moves
                  << " active_yields="
                  << planner_diagnostics.huge_bounded_active_yields
                  << " local_reservations="
                  << planner_diagnostics.huge_bounded_local_reservations
                  << " yield_chain_successes="
                  << planner_diagnostics.huge_bounded_yield_chain_successes
                  << " yield_chain_failures="
                  << planner_diagnostics.huge_bounded_yield_chain_failures
                  << " pre_yield_attempts="
                  << planner_diagnostics.huge_bounded_pre_yield_attempts
                  << " pre_yield_successes="
                  << planner_diagnostics.huge_bounded_pre_yield_successes
                  << " pre_yield_failures="
                  << planner_diagnostics.huge_bounded_pre_yield_failures
                  << " critical_requester_attempts="
                  << planner_diagnostics.huge_bounded_critical_requester_attempts
                  << " critical_requester_successes="
                  << planner_diagnostics.huge_bounded_critical_requester_successes
                  << " noncritical_yield_skips="
                  << planner_diagnostics.huge_bounded_noncritical_yield_skips
                  << " noncritical_progress_gate_rejects="
                  << planner_diagnostics
                         .huge_bounded_noncritical_progress_gate_rejects
                  << " noncritical_progress_fallback_uses="
                  << planner_diagnostics
                         .huge_bounded_noncritical_progress_fallback_uses
                  << " window_expired="
                  << planner_diagnostics.huge_bounded_window_expired
                  << " window_default_fallbacks="
                  << planner_diagnostics.huge_bounded_window_default_fallbacks
                  << " quality_rejected="
                  << planner_diagnostics.huge_bounded_quality_rejected
                  << " quality_default_fallbacks="
                  << planner_diagnostics.huge_bounded_quality_default_fallbacks
                  << " requester_corridor_agents="
                  << planner_diagnostics.huge_bounded_requester_corridor_agents
                  << " requester_corridor_reservations="
                  << planner_diagnostics
                         .huge_bounded_requester_corridor_reservations
                  << " requester_corridor_contract_agents="
                  << planner_diagnostics
                         .huge_bounded_requester_corridor_contract_agents
                  << " requester_corridor_contract_reservations="
                  << planner_diagnostics
                         .huge_bounded_requester_corridor_contract_reservations
                  << " requester_corridor_contract_eta_ready_agents="
                  << planner_diagnostics
                         .huge_bounded_requester_corridor_contract_eta_ready_agents
                  << " requester_corridor_contract_deadend_agents="
                  << planner_diagnostics
                         .huge_bounded_requester_corridor_contract_deadend_agents
                  << " requester_corridor_contract_deferred="
                  << planner_diagnostics
                         .huge_bounded_requester_corridor_contract_deferred
                  << " proactive_requester_candidates="
                  << planner_diagnostics
                         .huge_bounded_proactive_requester_candidates
                  << " proactive_requester_corridors="
                  << planner_diagnostics
                         .huge_bounded_proactive_requester_corridors
                  << " proactive_requester_active_limit_skips="
                  << planner_diagnostics
                         .huge_bounded_proactive_requester_active_limit_skips
                  << " task_frontier_simulated_advances="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_simulated_advances
                  << " task_frontier_continuation_actions="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_continuation_actions
                  << " task_frontier_continuation_guard_checks="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_continuation_guard_checks
                  << " task_frontier_continuation_guard_disabled="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_continuation_guard_disabled
                  << " task_frontier_continuation_guard_active_assignment_sum="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_continuation_guard_active_assignment_sum
                  << " task_frontier_continuation_guard_final_leg_assignment_sum="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_continuation_guard_final_leg_assignment_sum
                  << " task_frontier_continuation_guard_final_leg_pct_sum="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_continuation_guard_final_leg_pct_sum
                  << " task_frontier_continuation_guard_min_active_required_max="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_continuation_guard_min_active_required_max
                  << " task_frontier_two_leg_first_at_next_selected="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_selected
                  << " task_frontier_two_leg_first_at_next_actionful="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_actionful
                  << " task_frontier_two_leg_first_at_next_forward="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_forward
                  << " task_frontier_two_leg_first_at_next_origin_carryover_selected="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_selected
                  << " task_frontier_two_leg_first_at_next_origin_carryover_actionful="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_actionful
                  << " task_frontier_two_leg_first_at_next_origin_carryover_forward="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_forward
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_selected="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_selected
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_actionful="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_actionful
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_forward="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_forward
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_selected="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_selected
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_actionful="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_actionful
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_forward="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_forward
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_selected="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_selected
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_actionful="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_actionful
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_forward="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_forward
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_selected="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_selected
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_actionful="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_actionful
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_forward="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_forward
                  << " task_frontier_two_leg_first_at_next_wait="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_wait
                  << " task_frontier_two_leg_first_at_next_turn_cr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_turn_cr
                  << " task_frontier_two_leg_first_at_next_turn_ccr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_turn_ccr
                  << " task_frontier_two_leg_first_at_next_origin_carryover_wait="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_wait
                  << " task_frontier_two_leg_first_at_next_origin_carryover_turn_cr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_turn_cr
                  << " task_frontier_two_leg_first_at_next_origin_carryover_turn_ccr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_turn_ccr
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_wait="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_wait
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_cr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_cr
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_ccr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_ccr
                  << " task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_attempts="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_attempts
                  << " task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_applied="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_applied
                  << " task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected
                  << " task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance
                  << " task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_blocked="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_blocked
                  << " task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_guided="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_guided
                  << " task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_attempts="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_attempts
                  << " task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_applied="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_applied
                  << " task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_rejected_side="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_rejected_side
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_wait="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_wait
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_cr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_cr
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_ccr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_ccr
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_wait="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_wait
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_cr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_cr
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_ccr="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_ccr
                  << " task_frontier_two_leg_first_at_next_yield_assisted="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_yield_assisted
                  << " task_frontier_two_leg_first_at_next_pre_yield_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_pre_yield_successes
                  << " task_frontier_two_leg_first_at_next_chain_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_chain_successes
                  << " task_frontier_two_leg_first_at_next_local_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_local_reservations
                  << " task_frontier_two_leg_first_at_next_requester_corridor_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_requester_corridor_reservations
                  << " task_frontier_two_leg_first_at_next_origin_carryover_yield_assisted="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_yield_assisted
                  << " task_frontier_two_leg_first_at_next_origin_carryover_pre_yield_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_pre_yield_successes
                  << " task_frontier_two_leg_first_at_next_origin_carryover_chain_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_chain_successes
                  << " task_frontier_two_leg_first_at_next_origin_carryover_local_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_local_reservations
                  << " task_frontier_two_leg_first_at_next_origin_carryover_requester_corridor_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_requester_corridor_reservations
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_yield_assisted="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_yield_assisted
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_pre_yield_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_pre_yield_successes
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_chain_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_chain_successes
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_local_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_local_reservations
                  << " task_frontier_two_leg_first_at_next_origin_direct_bypass_requester_corridor_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_requester_corridor_reservations
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_yield_assisted="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_yield_assisted
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_pre_yield_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_pre_yield_successes
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_chain_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_chain_successes
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_local_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_local_reservations
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_requester_corridor_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_requester_corridor_reservations
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_yield_assisted="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_yield_assisted
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_pre_yield_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_pre_yield_successes
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_chain_successes="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_chain_successes
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_local_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_local_reservations
                  << " task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_requester_corridor_reservations="
                  << planner_diagnostics
                         .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_requester_corridor_reservations
                  << " dynamic_fresh_handoff_critical_requesters="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_critical_requesters
                  << " dynamic_fresh_handoff_opened_wait_requesters="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_opened_wait_requesters
                  << " dynamic_fresh_handoff_optimistic_reused="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_optimistic_reused
                  << " dynamic_fresh_handoff_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_direct_bypass
                  << " dynamic_fresh_handoff_direct_opened_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_direct_opened_bypass
                  << " dynamic_fresh_handoff_direct_final_leg_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_direct_final_leg_bypass
                  << " dynamic_fresh_handoff_frontier_ready="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_frontier_ready
                  << " dynamic_fresh_handoff_goal_mismatch="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_goal_mismatch
                  << " dynamic_fresh_handoff_no_next_leg="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_no_next_leg
                  << " dynamic_fresh_handoff_blocked_staged_slack="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_blocked_staged_slack
                  << " dynamic_fresh_handoff_blocked_system_eta="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_blocked_system_eta
                  << " dynamic_fresh_handoff_proposals="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_proposals
                  << " dynamic_fresh_handoff_admitted="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_admitted
                  << " dynamic_fresh_handoff_rejected="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_rejected
                  << " dynamic_fresh_handoff_unopened_nonfinal_requesters="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_requesters
                  << " dynamic_fresh_handoff_unopened_nonfinal_close_to_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_close_to_next
                  << " dynamic_fresh_handoff_unopened_nonfinal_requesters_goal_present="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_requesters_goal_present
                  << " dynamic_fresh_handoff_unopened_nonfinal_requesters_goal_missing="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_requesters_goal_missing
                  << " dynamic_fresh_handoff_unopened_nonfinal_seen="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_seen
                  << " dynamic_fresh_handoff_unopened_nonfinal_seen_at_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_seen_at_next
                  << " dynamic_fresh_handoff_unopened_nonfinal_seen_not_at_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_seen_not_at_next
                  << " dynamic_fresh_handoff_unopened_nonfinal_carryover_queued="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_carryover_queued
                  << " dynamic_fresh_handoff_unopened_nonfinal_preexisting_frontier_handoff="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_preexisting_frontier_handoff
                  << " dynamic_fresh_handoff_unopened_nonfinal_not_at_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_not_at_next
                  << " dynamic_fresh_handoff_unopened_nonfinal_frontier_ready="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_frontier_ready
                  << " dynamic_fresh_handoff_unopened_nonfinal_blocked_staged_slack="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_blocked_staged_slack
                  << " dynamic_fresh_handoff_unopened_nonfinal_blocked_system_eta="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_blocked_system_eta
                  << " dynamic_fresh_handoff_unopened_nonfinal_proposals="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_proposals
                  << " dynamic_fresh_handoff_unopened_nonfinal_admitted="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_nonfinal_admitted
                  << " dynamic_fresh_handoff_two_leg_first_requesters="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_requesters
                  << " dynamic_fresh_handoff_two_leg_first_close_to_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_close_to_next
                  << " dynamic_fresh_handoff_two_leg_first_at_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next
                  << " dynamic_fresh_handoff_two_leg_first_goal_pickup="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_pickup
                  << " dynamic_fresh_handoff_two_leg_first_goal_delivery="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_delivery
                  << " dynamic_fresh_handoff_two_leg_first_goal_other="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_other
                  << " dynamic_fresh_handoff_two_leg_first_goal_delivery_close_to_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_delivery_close_to_next
                  << " dynamic_fresh_handoff_two_leg_first_goal_delivery_at_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_goal_delivery_at_next
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_queued="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_queued
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_direct_bypass
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_legacy_direct="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_legacy_direct
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_other="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_other
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_le2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_le2
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_3_5="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_3_5
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_6_12="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_6_12
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_ge13="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_age_ge13
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq1="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq1
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_eq2
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_ge3="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_refresh_ge3
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_same_source_goal_refresh_ge2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_same_source_goal_refresh_ge2
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_origin_breakpoint="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_origin_breakpoint
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_carryover="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_carryover
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_direct_bypass
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_other="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_origin_carryover_age_le2_prev_origin_other
                  << " dynamic_fresh_handoff_two_leg_first_at_next_blocked_carryover_origin_carryover_age_le2_prev_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_blocked_carryover_origin_carryover_age_le2_prev_direct_bypass
                  << " dynamic_fresh_handoff_two_leg_first_at_next_rebuilt_carryover="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_rebuilt_carryover
                  << " dynamic_fresh_handoff_two_leg_first_at_next_rebuilt_prev_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_rebuilt_prev_direct_bypass
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_score_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_score_sum
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_priority_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_priority_sum
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_staged_nonwait_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_staged_nonwait_sum
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_source_distance_le1="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_source_distance_le1
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_source_distance_2_3="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_source_distance_2_3
                  << " dynamic_fresh_handoff_two_leg_first_at_next_carryover_source_distance_ge4="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_carryover_source_distance_ge4
                  << " dynamic_fresh_handoff_two_leg_first_at_next_preexisting_frontier_handoff="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_preexisting_frontier_handoff
                  << " dynamic_fresh_handoff_two_leg_first_at_next_blocked_system_eta="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_blocked_system_eta
                  << " dynamic_fresh_handoff_two_leg_first_at_next_blocked_staged_slack="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_blocked_staged_slack
                  << " dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_candidates="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_candidates
                  << " dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_score_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_score_sum
                  << " dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_priority_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_priority_sum
                  << " dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_staged_nonwait_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_staged_nonwait_sum
                  << " dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_source_distance_le1="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_source_distance_le1
                  << " dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_source_distance_2_3="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_source_distance_2_3
                  << " dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_source_distance_ge4="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_two_leg_first_at_next_direct_bypass_source_distance_ge4
                  << " dynamic_fresh_handoff_carryover_pool_candidates="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_candidates
                  << " dynamic_fresh_handoff_carryover_pool_admitted="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_admitted
                  << " dynamic_fresh_handoff_carryover_pool_blocked_staged_slack="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_staged_slack
                  << " dynamic_fresh_handoff_carryover_pool_blocked_system_eta="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta
                  << " dynamic_fresh_handoff_carryover_pool_blocked_system_eta_at_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_at_next
                  << " dynamic_fresh_handoff_carryover_pool_blocked_system_eta_target_ready="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_target_ready
                  << " dynamic_fresh_handoff_carryover_pool_blocked_system_eta_direct_bypass_shape="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_direct_bypass_shape
                  << " dynamic_fresh_handoff_carryover_pool_blocked_system_eta_target_distance_not_worse="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_target_distance_not_worse
                  << " dynamic_fresh_handoff_carryover_pool_blocked_system_eta_target_distance_worse="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_blocked_system_eta_target_distance_worse
                  << " dynamic_fresh_handoff_carryover_pool_goal_mismatch="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_goal_mismatch
                  << " dynamic_fresh_handoff_carryover_pool_stale_age="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_stale_age
                  << " dynamic_fresh_handoff_carryover_pool_stale_target_span="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_stale_target_span
                  << " dynamic_fresh_handoff_carryover_pool_stale_source_distance="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_stale_source_distance
                  << " dynamic_fresh_handoff_carryover_pool_refresh_blocked_stale_round_trip="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_refresh_blocked_stale_round_trip
                  << " dynamic_fresh_handoff_carryover_switch_blocked_prev_direct_bypass_same_source_goal="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_blocked_prev_direct_bypass_same_source_goal
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_prev_age_le2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_prev_age_le2
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_prev_age_3_5="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_prev_age_3_5
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_prev_age_ge6="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_prev_age_ge6
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_forward_aligned="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_forward_aligned
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_single_turn="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_single_turn
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_source_distance_le1="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_source_distance_le1
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_critical="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_critical
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_close_to_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_close_to_next
                  << " dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_unopened_nonfinal="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_switch_from_direct_bypass_same_source_goal_unopened_nonfinal
                  << " dynamic_fresh_handoff_carryover_pool_system_eta_promoted_to_fresh="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_system_eta_promoted_to_fresh
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidates="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidates
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_score_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_score_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_score_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_score_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_priority_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_priority_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_priority_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_priority_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_staged_nonwait_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_forward_aligned_staged_nonwait_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_staged_nonwait_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_staged_nonwait_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_forward_progress="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_forward_progress
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_only="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_only
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_backward_progress="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_backward_progress
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_eq1="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_eq1
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_ge2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_lateral_ge2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_relaxed="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_relaxed
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_direct_bypass
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_opened_task="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_opened_task
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_unopened_middle="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_unopened_middle
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_other="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_other
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_refresh_count_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_refresh_count_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_same_source_goal_refresh_ge2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_same_source_goal_refresh_ge2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_origin_breakpoint="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_origin_breakpoint
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_carryover="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_carryover
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_other="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_other
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_age_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_blocked_cycles="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_blocked_cycles
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_carryover="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_carryover
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_direct_bypass
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_other="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_origin_gate_other
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_carryover="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_carryover
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_direct_bypass
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_other="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_prev_origin_gate_other
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_stale_round_trip="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_stale_round_trip
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_expired_stale_round_trip="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_expired_stale_round_trip
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_expired_retention_decay="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_expired_retention_decay
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_score="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_score
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_noncritical="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_noncritical
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_not_close="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_rejected_not_close
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_critical="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_critical
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_priority="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_priority
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_guided_follow="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_opened_wait_guided_follow
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_close_to_next="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_close_to_next
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_le1="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_le1
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_2_3="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_2_3
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_ge4="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_ge4
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq0="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq0
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq1="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_distance_eq1
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_span1="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_span1
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_span2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_span2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_span_ge3="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_span_ge3
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_le2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_le2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_3_5="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_3_5
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_ge6="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_distance_ge6
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_on_target_corridor="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_on_target_corridor
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_off_target_corridor="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_source_goal_off_target_corridor
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_forward_aligned="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_forward_aligned
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_relaxed="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_relaxed
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_direct_bypass
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_opened_task="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_opened_task
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_unopened_middle="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_unopened_middle
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_other="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_other
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_refresh_count_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_refresh_count_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_same_source_goal_refresh_ge2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_same_source_goal_refresh_ge2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_origin_breakpoint="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_origin_breakpoint
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_carryover="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_carryover
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_other="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_other
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_le2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_3_5
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_age_ge6
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_same_source_goal
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_single_turn_origin_carryover_prev_origin_direct_bypass_switch_changed_source_goal
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_le4="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_le4
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_5_8="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_5_8
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_9_12="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_9_12
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_ge13="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_age_ge13
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_forward="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_forward
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_single_turn="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_single_turn
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_reverse="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_reverse
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_unknown="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_heading_unknown
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_le2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_le2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_3_5="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_3_5
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_ge6="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_refresh_ge6
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_eq0="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_eq0
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_1_2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_1_2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_ge3="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_origin_carryover_prev_direct_bypass_switch_same_source_goal_blocked_cycles_ge3
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_reverse_turn="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_reverse_turn
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_unknown="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_target_heading_unknown
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_forward_progress="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_forward_progress
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_only="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_only
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_backward_progress="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_backward_progress
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_eq1="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_eq1
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_ge2="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_single_turn_lateral_ge2
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_any="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_any
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_agent="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_agent
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_target="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_carryover_same_target
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_any="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_any
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_agent="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_agent
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_target="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_overlap_direct_bypass_same_target
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_score_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_priority_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_priority_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_staged_nonwait_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_staged_nonwait_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_critical_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_critical_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_opened_wait_priority_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_opened_wait_priority_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_opened_wait_guided_follow_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_opened_wait_guided_follow_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_close_to_next_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_close_to_next_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_score_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_priority_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_priority_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_staged_nonwait_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_staged_nonwait_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_critical_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_critical_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_opened_wait_priority_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_opened_wait_priority_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_opened_wait_guided_follow_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_opened_wait_guided_follow_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_close_to_next_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_forward_aligned_close_to_next_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_score_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_priority_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_priority_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_staged_nonwait_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_staged_nonwait_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_critical_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_critical_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_opened_wait_priority_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_opened_wait_priority_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_opened_wait_guided_follow_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_opened_wait_guided_follow_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_close_to_next_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_single_turn_close_to_next_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_blocked_cycles_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_candidate_blocked_cycles_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_score_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_priority_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_priority_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_staged_nonwait_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_staged_nonwait_sum
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_critical_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_critical_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_opened_wait_priority_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_opened_wait_priority_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_opened_wait_guided_follow_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_opened_wait_guided_follow_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_close_to_next_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_close_to_next_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_forward_aligned_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_forward_aligned_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_single_turn_count="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_single_turn_count
                  << " dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_blocked_cycles_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_carryover_pool_relaxed_system_eta_final_leg_at_next_admitted_blocked_cycles_sum
                  << " dynamic_fresh_handoff_direct_bypass_pool_candidates="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_direct_bypass_pool_candidates
                  << " dynamic_fresh_handoff_direct_bypass_pool_admitted="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_direct_bypass_pool_admitted
                  << " dynamic_fresh_handoff_opened_task_pool_candidates="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_opened_task_pool_candidates
                  << " dynamic_fresh_handoff_opened_task_pool_admitted="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_opened_task_pool_admitted
                  << " dynamic_fresh_handoff_unopened_middle_pool_candidates="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_candidates
                  << " dynamic_fresh_handoff_unopened_middle_pool_admitted="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_admitted
                  << " dynamic_fresh_handoff_unopened_middle_pool_shared_target_candidates="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_shared_target_candidates
                  << " dynamic_fresh_handoff_unopened_middle_pool_shared_source_candidates="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_shared_source_candidates
                  << " dynamic_fresh_handoff_unopened_middle_pool_target_conflict_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_target_conflict_sum
                  << " dynamic_fresh_handoff_unopened_middle_pool_source_conflict_sum="
                  << planner_diagnostics
                         .huge_bounded_dynamic_fresh_handoff_unopened_middle_pool_source_conflict_sum
                  << " opened_frontier_wait_agents="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_agents
                  << " opened_frontier_wait_ready_agents="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_ready_agents
                  << " opened_frontier_wait_selected="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_selected
                  << " opened_frontier_wait_actions="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_actions
                  << " opened_frontier_wait_guided_actions="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_actions
                  << " opened_frontier_wait_guided_deadend_actions="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_deadend_actions
                  << " opened_frontier_wait_guided_follow_selected="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_follow_selected
                  << " opened_frontier_wait_guided_follow_actions="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_follow_actions
                  << " opened_frontier_wait_guided_blocked_retry_attempts="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_blocked_retry_attempts
                  << " opened_frontier_wait_guided_blocked_retry_actions="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_blocked_retry_actions
                  << " opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts
                  << " opened_frontier_wait_guided_blocked_retry_requester_corridor_actions="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_actions
                  << " opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts
                  << " opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions="
                  << planner_diagnostics
                         .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions
                  << " yield_success_probes="
                  << planner_diagnostics.huge_bounded_yield_success_probes
                  << " yield_success_requester_task_event_10="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_task_event_10
                  << " yield_success_requester_task_event_50="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_task_event_50
                  << " yield_success_requester_task_event_200="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_task_event_200
                  << " yield_success_requester_task_event_300="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_task_event_300
                  << " yield_success_requester_eta_slack50_task_event="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_eta_slack50_task_event
                  << " yield_success_requester_delay_adjusted_eta_slack50_task_event="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_delay_adjusted_eta_slack50_task_event
                  << " yield_success_requester_eta_due_probes="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_eta_due_probes
                  << " yield_success_requester_eta_due_task_event_10="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_eta_due_task_event_10
                  << " yield_success_requester_eta_due_task_event_50="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_eta_due_task_event_50
                  << " yield_success_requester_eta_due_expired="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_eta_due_expired
                  << " yield_success_requester_eta_due_delayed="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_eta_due_delayed
                  << " yield_success_requester_eta_due_delay_adjusted_task_event_50="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_eta_due_delay_adjusted_task_event_50
                  << " yield_success_requester_eta_due_delay_adjusted_expired="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_eta_due_delay_adjusted_expired
                  << " yield_success_requester_eta_due_pending="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_eta_due_pending
                  << " yield_success_requester_reachable50_probes="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_reachable50_probes
                  << " yield_success_requester_reachable50_task_event_50="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_reachable50_task_event_50
                  << " yield_success_requester_reachable50_task_event_50_with_margin="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_reachable50_task_event_50_with_margin
                  << " yield_success_requester_reachable50_eta_slack_task_event="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_reachable50_eta_slack_task_event
                  << " yield_success_requester_reachable50_delay_adjusted_eta_slack_task_event="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_reachable50_delay_adjusted_eta_slack_task_event
                  << " yield_success_requester_reachable50_expired="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_reachable50_expired
                  << " yield_success_requester_reachable50_delayed="
                  << planner_diagnostics
                         .huge_bounded_yield_success_requester_reachable50_delayed
                  << " yield_success_any_task_event_10="
                  << planner_diagnostics.huge_bounded_yield_success_any_task_event_10
                  << " yield_success_any_task_event_50="
                  << planner_diagnostics.huge_bounded_yield_success_any_task_event_50
                  << " yield_success_any_task_event_200="
                  << planner_diagnostics.huge_bounded_yield_success_any_task_event_200
                  << " yield_success_any_task_event_300="
                  << planner_diagnostics.huge_bounded_yield_success_any_task_event_300
                  << " yield_success_pending="
                  << planner_diagnostics.huge_bounded_yield_success_pending
                  << " yield_success_duplicate_skips="
                  << planner_diagnostics
                         .huge_bounded_yield_success_duplicate_skips
                  << std::endl;
        std::cout << "[LORR_PRIMARY_PIPELINE]"
                  << " invocations=" << planner_diagnostics.primary_pipeline_invocations
                  << " base_window_builds="
                  << planner_diagnostics.primary_pipeline_base_window_builds
                  << " base_window_build_successes="
                  << planner_diagnostics.primary_pipeline_base_window_build_successes
                  << " base_window_build_failures="
                  << planner_diagnostics.primary_pipeline_base_window_build_failures
                  << " structural_commits="
                  << planner_diagnostics.primary_pipeline_structural_commits
                  << " default_fallbacks="
                  << planner_diagnostics.primary_pipeline_default_fallbacks
                  << " last_lane="
                  << (planner_diagnostics.last_primary_pipeline_lane.empty()
                          ? "n/a"
                          : planner_diagnostics.last_primary_pipeline_lane)
                  << " last_policy_enabled="
                  << planner_diagnostics.last_primary_pipeline_policy_enabled
                  << " last_build_attempted="
                  << planner_diagnostics.last_primary_pipeline_build_attempted
                  << " last_build_succeeded="
                  << planner_diagnostics.last_primary_pipeline_build_succeeded
                  << " last_initial_active_agents="
                  << planner_diagnostics.last_primary_pipeline_initial_active_agents
                  << " last_min_plan_steps="
                  << planner_diagnostics.last_primary_pipeline_min_plan_steps
                  << std::endl;
        std::cout << "[LORR_EPIBT_MACRO_DIAGNOSTIC]"
                  << " invocations="
                  << planner_diagnostics.epibt_macro_diagnostic_invocations
                  << " candidate_agents="
                  << planner_diagnostics.epibt_macro_diagnostic_candidate_agents
                  << " agents_with_valid_ops="
                  << planner_diagnostics.epibt_macro_diagnostic_agents_with_valid_ops
                  << " valid_ops="
                  << planner_diagnostics.epibt_macro_diagnostic_valid_ops
                  << " footprint_conflicts="
                  << planner_diagnostics.epibt_macro_diagnostic_footprint_conflicts
                  << " endpoint_conflicts="
                  << planner_diagnostics.epibt_macro_diagnostic_endpoint_conflicts
                  << " last_invocation="
                  << planner_diagnostics.last_epibt_macro_diagnostic_invocation
                  << " last_catalog_depth3_ops="
                  << planner_diagnostics.last_epibt_macro_catalog_depth3_ops
                  << " last_catalog_depth4_ops="
                  << planner_diagnostics.last_epibt_macro_catalog_depth4_ops
                  << " last_frontier_size="
                  << planner_diagnostics.last_epibt_macro_frontier_size
                  << " last_candidate_agents="
                  << planner_diagnostics.last_epibt_macro_candidate_agents
                  << " last_agents_with_valid_ops="
                  << planner_diagnostics.last_epibt_macro_agents_with_valid_ops
                  << " last_valid_ops="
                  << planner_diagnostics.last_epibt_macro_valid_ops
                  << " last_footprint_conflicts="
                  << planner_diagnostics.last_epibt_macro_footprint_conflicts
                  << " last_endpoint_conflicts="
                  << planner_diagnostics.last_epibt_macro_endpoint_conflicts
                  << " last_best_score="
                  << planner_diagnostics.last_epibt_macro_best_score
                  << " last_best_agent="
                  << planner_diagnostics.last_epibt_macro_best_agent
                  << " last_best_depth="
                  << planner_diagnostics.last_epibt_macro_best_depth
                  << " last_best_forward_steps="
                  << planner_diagnostics.last_epibt_macro_best_forward_steps
                  << std::endl;
        std::cout << "[LORR_STRICT_SHORT_HORIZON_GATE]"
                  << " checks=" << planner_diagnostics.strict_short_horizon_gate_checks
                  << " admits=" << planner_diagnostics.strict_short_horizon_gate_admits
                  << " rejects=" << planner_diagnostics.strict_short_horizon_gate_rejects
                  << " admit_focus_agents_sum="
                  << planner_diagnostics.strict_short_horizon_gate_admit_focus_agents
                  << " admit_near_goal_agents_sum="
                  << planner_diagnostics.strict_short_horizon_gate_admit_near_goal_agents
                  << " admit_contested_agents_sum="
                  << planner_diagnostics.strict_short_horizon_gate_admit_contested_agents
                  << " admit_cluster_count_sum="
                  << planner_diagnostics.strict_short_horizon_gate_admit_cluster_count
                  << " admit_max_cluster_size_sum="
                  << planner_diagnostics.strict_short_horizon_gate_admit_max_cluster_size
                  << " reject_focus_agents_sum="
                  << planner_diagnostics.strict_short_horizon_gate_reject_focus_agents
                  << " reject_near_goal_agents_sum="
                  << planner_diagnostics.strict_short_horizon_gate_reject_near_goal_agents
                  << " reject_contested_agents_sum="
                  << planner_diagnostics.strict_short_horizon_gate_reject_contested_agents
                  << " reject_cluster_count_sum="
                  << planner_diagnostics.strict_short_horizon_gate_reject_cluster_count
                  << " reject_max_cluster_size_sum="
                  << planner_diagnostics.strict_short_horizon_gate_reject_max_cluster_size
                  << " last_checked="
                  << planner_diagnostics.last_strict_short_horizon_gate_checked
                  << " last_admitted="
                  << planner_diagnostics.last_strict_short_horizon_gate_admitted
                  << " last_profile="
                  << (planner_diagnostics.last_strict_short_horizon_gate_profile.empty()
                          ? "n/a"
                          : planner_diagnostics.last_strict_short_horizon_gate_profile)
                  << " last_focus_agents="
                  << planner_diagnostics.last_strict_short_horizon_gate_focus_agents
                  << " last_near_goal_agents="
                  << planner_diagnostics.last_strict_short_horizon_gate_near_goal_agents
                  << " last_contested_agents="
                  << planner_diagnostics.last_strict_short_horizon_gate_contested_agents
                  << " last_cluster_count="
                  << planner_diagnostics.last_strict_short_horizon_gate_cluster_count
                  << " last_max_cluster_size="
                  << planner_diagnostics.last_strict_short_horizon_gate_max_cluster_size
                  << std::endl;
        std::cout << "[LORR_SHORT_HORIZON_SUBSET_PRIMARY]"
                  << " planner_cycle=" << CombinedTrackPlanner::current_planner_cycle()
                  << " attempts="
                  << planner_diagnostics.short_horizon_subset_primary_attempts
                  << " commits="
                  << planner_diagnostics.short_horizon_subset_primary_commits
                  << " fallbacks="
                  << planner_diagnostics.short_horizon_subset_primary_fallbacks
                  << " frontier_size_sum="
                  << planner_diagnostics.short_horizon_subset_primary_frontier_size
                  << " subset_size_sum="
                  << planner_diagnostics.short_horizon_subset_primary_subset_size
                  << " horizon_sum="
                  << planner_diagnostics.short_horizon_subset_primary_horizon
                  << " base_accepted_fw_sum="
                  << planner_diagnostics.short_horizon_subset_primary_base_accepted_forward
                  << " final_accepted_fw_sum="
                  << planner_diagnostics.short_horizon_subset_primary_final_accepted_forward
                  << " base_blocked_fw_sum="
                  << planner_diagnostics.short_horizon_subset_primary_base_blocked_forward
                  << " final_blocked_fw_sum="
                  << planner_diagnostics.short_horizon_subset_primary_final_blocked_forward
                  << " base_actionful_slots_sum="
                  << planner_diagnostics.short_horizon_subset_primary_base_actionful_slots
                  << " final_actionful_slots_sum="
                  << planner_diagnostics.short_horizon_subset_primary_final_actionful_slots
                  << " changed_agents_sum="
                  << planner_diagnostics.short_horizon_subset_primary_changed_agents
                  << " changed_slots_sum="
                  << planner_diagnostics.short_horizon_subset_primary_changed_slots
                  << " solved_clusters_sum="
                  << planner_diagnostics.short_horizon_subset_primary_solved_clusters
                  << " cluster_count_sum="
                  << planner_diagnostics.short_horizon_subset_primary_cluster_count
                  << " max_cluster_size_sum="
                  << planner_diagnostics.short_horizon_subset_primary_max_cluster_size
                  << " near_goal_agents_sum="
                  << planner_diagnostics.short_horizon_subset_primary_near_goal_agents
                  << " contested_agents_sum="
                  << planner_diagnostics.short_horizon_subset_primary_contested_agents
                  << " step0_pair_bucket_sum="
                  << planner_diagnostics.short_horizon_subset_primary_step0_pair_bucket_count
                  << " step0_pair_plus_one_candidate_sum="
                  << planner_diagnostics
                         .short_horizon_subset_primary_step0_pair_plus_one_candidate_count
                  << " step0_selector_pair_plus_one_selected_sum="
                  << planner_diagnostics
                         .short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count
                  << " step0_selector_contested_pair_selected_sum="
                  << planner_diagnostics
                         .short_horizon_subset_primary_step0_selector_contested_pair_selected_count
                  << " executor_pair_plus_one_expanded_sum="
                  << planner_diagnostics
                         .short_horizon_subset_primary_executor_pair_plus_one_expanded_count
                  << " step0_pair_plus_one_unselected_sum="
                  << planner_diagnostics
                         .short_horizon_subset_primary_step0_pair_plus_one_unselected_count
                  << " last_attempt="
                  << planner_diagnostics.last_short_horizon_subset_primary_attempt
                  << " last_commit="
                  << planner_diagnostics.last_short_horizon_subset_primary_commit
                  << " last_profile="
                  << (planner_diagnostics.last_short_horizon_subset_primary_profile.empty()
                          ? "n/a"
                          : planner_diagnostics.last_short_horizon_subset_primary_profile)
                  << " last_reason="
                  << (planner_diagnostics.last_short_horizon_subset_primary_reason.empty()
                          ? "n/a"
                          : planner_diagnostics.last_short_horizon_subset_primary_reason)
                  << " last_frontier_size="
                  << planner_diagnostics.last_short_horizon_subset_primary_frontier_size
                  << " last_subset_size="
                  << planner_diagnostics.last_short_horizon_subset_primary_subset_size
                  << " last_horizon="
                  << planner_diagnostics.last_short_horizon_subset_primary_horizon
                  << " last_base_accepted_fw="
                  << planner_diagnostics.last_short_horizon_subset_primary_base_accepted_forward
                  << " last_final_accepted_fw="
                  << planner_diagnostics.last_short_horizon_subset_primary_final_accepted_forward
                  << " last_base_blocked_fw="
                  << planner_diagnostics.last_short_horizon_subset_primary_base_blocked_forward
                  << " last_final_blocked_fw="
                  << planner_diagnostics.last_short_horizon_subset_primary_final_blocked_forward
                  << " last_base_actionful_slots="
                  << planner_diagnostics.last_short_horizon_subset_primary_base_actionful_slots
                  << " last_final_actionful_slots="
                  << planner_diagnostics.last_short_horizon_subset_primary_final_actionful_slots
                  << " last_changed_agents="
                  << planner_diagnostics.last_short_horizon_subset_primary_changed_agents
                  << " last_changed_slots="
                  << planner_diagnostics.last_short_horizon_subset_primary_changed_slots
                  << " last_solved_clusters="
                  << planner_diagnostics.last_short_horizon_subset_primary_solved_clusters
                  << " last_cluster_count="
                  << planner_diagnostics.last_short_horizon_subset_primary_cluster_count
                  << " last_max_cluster_size="
                  << planner_diagnostics.last_short_horizon_subset_primary_max_cluster_size
                  << " last_near_goal_agents="
                  << planner_diagnostics.last_short_horizon_subset_primary_near_goal_agents
                  << " last_contested_agents="
                  << planner_diagnostics.last_short_horizon_subset_primary_contested_agents
                  << " last_step0_pair_bucket_count="
                  << planner_diagnostics.last_short_horizon_subset_primary_step0_pair_bucket_count
                  << " last_step0_pair_plus_one_candidate_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_step0_pair_plus_one_candidate_count
                  << " last_step0_selector_pair_plus_one_selected_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count
                  << " last_step0_selector_contested_pair_selected_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_step0_selector_contested_pair_selected_count
                  << " last_executor_pair_plus_one_expanded_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_executor_pair_plus_one_expanded_count
                  << " last_step0_pair_plus_one_unselected_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_step0_pair_plus_one_unselected_count
                  << std::endl;
        std::cout << "[LORR_STRICT_SHORT_HORIZON_GATE_EPISODE]"
                  << " checked=" << planner_diagnostics.last_strict_short_horizon_gate_checked
                  << " admitted=" << planner_diagnostics.last_strict_short_horizon_gate_admitted
                  << " profile="
                  << (planner_diagnostics.last_strict_short_horizon_gate_profile.empty()
                          ? "n/a"
                          : planner_diagnostics.last_strict_short_horizon_gate_profile)
                  << " focus_agents="
                  << planner_diagnostics.last_strict_short_horizon_gate_focus_agents
                  << " near_goal_agents="
                  << planner_diagnostics.last_strict_short_horizon_gate_near_goal_agents
                  << " contested_agents="
                  << planner_diagnostics.last_strict_short_horizon_gate_contested_agents
                  << " cluster_count="
                  << planner_diagnostics.last_strict_short_horizon_gate_cluster_count
                  << " max_cluster_size="
                  << planner_diagnostics.last_strict_short_horizon_gate_max_cluster_size
                  << std::endl;
        std::cout << "[LORR_EXTERNAL_PLANNER_EPISODE]"
                  << " planner_cycle=" << CombinedTrackPlanner::current_planner_cycle()
                  << " planner_ms=" << planner_ms
                  << " used_facade=" << planner_diagnostics.last_used_facade
                  << " horizon=" << planner_diagnostics.last_horizon
                  << " profile=" << planner_diagnostics.last_profile
                  << " reason=" << planner_diagnostics.last_reason
                  << " shadow_reason=" << planner_diagnostics.last_shadow_diagnostic_reason
                  << " active_slots=" << planner_diagnostics.active_slots
                  << " actionful_slots=" << planner_diagnostics.actionful_slots
                  << " requested_fw=" << planner_diagnostics.requested_forward
                  << " accepted_fw=" << planner_diagnostics.accepted_forward
                  << " blocked_fw=" << planner_diagnostics.blocked_forward
                  << " shadow_probe="
                  << planner_diagnostics.last_sparse_step0_shadow_probe
                  << " shadow_solved_clusters="
                  << planner_diagnostics.last_sparse_step0_shadow_solved_clusters
                  << " shadow_improved_clusters="
                  << planner_diagnostics.last_sparse_step0_shadow_improved_clusters
                  << " shadow_cluster_agents="
                  << planner_diagnostics.last_sparse_step0_shadow_cluster_agents
                  << " shadow_max_cluster_size="
                  << planner_diagnostics.last_sparse_step0_shadow_max_cluster_size
                  << " shadow_baseline_actionful="
                  << planner_diagnostics.last_sparse_step0_shadow_baseline_actionful
                  << " shadow_baseline_accepted_fw="
                  << planner_diagnostics.last_sparse_step0_shadow_baseline_accepted_forward
                  << " shadow_step2_actionful="
                  << planner_diagnostics.last_sparse_step0_shadow_step2_actionful
                  << " shadow_step2_accepted_fw="
                  << planner_diagnostics.last_sparse_step0_shadow_step2_accepted_forward
                  << " destroy_repair_shadow_probe="
                  << planner_diagnostics.last_destroy_repair_shadow_probe
                  << " destroy_repair_shadow_solved_clusters="
                  << planner_diagnostics.last_destroy_repair_shadow_solved_clusters
                  << " destroy_repair_shadow_improved_clusters="
                  << planner_diagnostics.last_destroy_repair_shadow_improved_clusters
                  << " destroy_repair_shadow_cluster_agents="
                  << planner_diagnostics.last_destroy_repair_shadow_cluster_agents
                  << " destroy_repair_shadow_max_cluster_size="
                  << planner_diagnostics.last_destroy_repair_shadow_max_cluster_size
                  << " destroy_repair_shadow_baseline_actionful="
                  << planner_diagnostics.last_destroy_repair_shadow_baseline_actionful
                  << " destroy_repair_shadow_baseline_accepted_fw="
                  << planner_diagnostics.last_destroy_repair_shadow_baseline_accepted_forward
                  << " destroy_repair_shadow_repair_actionful="
                  << planner_diagnostics.last_destroy_repair_shadow_repair_actionful
                  << " destroy_repair_shadow_repair_accepted_fw="
                  << planner_diagnostics.last_destroy_repair_shadow_repair_accepted_forward
                  << " blocked_forward_shadow_probe="
                  << planner_diagnostics.last_blocked_forward_shadow_probe
                  << " blocked_forward_shadow_solved_clusters="
                  << planner_diagnostics.last_blocked_forward_shadow_solved_clusters
                  << " blocked_forward_shadow_improved_clusters="
                  << planner_diagnostics.last_blocked_forward_shadow_improved_clusters
                  << " blocked_forward_shadow_cluster_agents="
                  << planner_diagnostics.last_blocked_forward_shadow_cluster_agents
                  << " blocked_forward_shadow_max_cluster_size="
                  << planner_diagnostics.last_blocked_forward_shadow_max_cluster_size
                  << " blocked_forward_shadow_baseline_actionful="
                  << planner_diagnostics.last_blocked_forward_shadow_baseline_actionful
                  << " blocked_forward_shadow_baseline_accepted_fw="
                  << planner_diagnostics.last_blocked_forward_shadow_baseline_accepted_forward
                  << " blocked_forward_shadow_repair_actionful="
                  << planner_diagnostics.last_blocked_forward_shadow_repair_actionful
                  << " blocked_forward_shadow_repair_accepted_fw="
                  << planner_diagnostics.last_blocked_forward_shadow_repair_accepted_forward
                  << " windowed_subset_profile_episode="
                  << planner_diagnostics.last_windowed_subset_profile_episode
                  << " windowed_subset_profile_focus_agents="
                  << planner_diagnostics.last_windowed_subset_profile_focus_agents
                  << " windowed_subset_profile_unresolved_forward_agents="
                  << planner_diagnostics.last_windowed_subset_profile_unresolved_forward_agents
                  << " windowed_subset_profile_contested_forward_agents="
                  << planner_diagnostics.last_windowed_subset_profile_contested_forward_agents
                  << " windowed_subset_profile_terminal_wait_agents="
                  << planner_diagnostics.last_windowed_subset_profile_terminal_wait_agents
                  << " windowed_subset_profile_cluster_count="
                  << planner_diagnostics.last_windowed_subset_profile_cluster_count
                  << " windowed_subset_profile_max_cluster_size="
                  << planner_diagnostics.last_windowed_subset_profile_max_cluster_size
                  << " windowed_subset_profile_repaired_clusters="
                  << planner_diagnostics.last_windowed_subset_profile_repaired_clusters
                  << " windowed_subset_profile_improved_clusters="
                  << planner_diagnostics.last_windowed_subset_profile_improved_clusters
                  << " windowed_subset_profile_repaired_agents="
                  << planner_diagnostics.last_windowed_subset_profile_repaired_agents
                  << " windowed_subset_attempt="
                  << planner_diagnostics.last_windowed_subset_attempt
                  << " windowed_subset_commit="
                  << planner_diagnostics.last_windowed_subset_commit
                  << " windowed_subset_focus_agents="
                  << planner_diagnostics.last_windowed_subset_focus_agents
                  << " windowed_subset_unresolved_forward_agents="
                  << planner_diagnostics.last_windowed_subset_unresolved_forward_agents
                  << " windowed_subset_contested_forward_agents="
                  << planner_diagnostics.last_windowed_subset_contested_forward_agents
                  << " windowed_subset_terminal_wait_agents="
                  << planner_diagnostics.last_windowed_subset_terminal_wait_agents
                  << " windowed_subset_cluster_count="
                  << planner_diagnostics.last_windowed_subset_cluster_count
                  << " windowed_subset_max_cluster_size="
                  << planner_diagnostics.last_windowed_subset_max_cluster_size
                  << " windowed_subset_repaired_clusters="
                  << planner_diagnostics.last_windowed_subset_repaired_clusters
                  << " windowed_subset_improved_clusters="
                  << planner_diagnostics.last_windowed_subset_improved_clusters
                  << " windowed_subset_repaired_agents="
                  << planner_diagnostics.last_windowed_subset_repaired_agents
                  << " windowed_subset_active_slots="
                  << planner_diagnostics.last_windowed_subset_active_slots
                  << " windowed_subset_actionful_slots="
                  << planner_diagnostics.last_windowed_subset_actionful_slots
                  << " windowed_subset_requested_fw="
                  << planner_diagnostics.last_windowed_subset_requested_forward
                  << " windowed_subset_accepted_fw="
                  << planner_diagnostics.last_windowed_subset_accepted_forward
                  << " windowed_subset_blocked_fw="
                  << planner_diagnostics.last_windowed_subset_blocked_forward
                  << " windowed_subset_reason="
                  << (planner_diagnostics.last_windowed_subset_reason.empty()
                          ? "n/a"
                          : planner_diagnostics.last_windowed_subset_reason)
                  << " windowed_subset_preattempt_shadow_hit="
                  << planner_diagnostics.last_windowed_subset_preattempt_shadow_hit
                  << " two_cluster_shadow_probe="
                  << planner_diagnostics.last_two_cluster_shadow_probe
                  << " two_cluster_shadow_improved_probe="
                  << planner_diagnostics.last_two_cluster_shadow_improved_probe
                  << " two_cluster_shadow_cluster_agents="
                  << planner_diagnostics.last_two_cluster_shadow_cluster_agents
                  << " two_cluster_shadow_cluster_count="
                  << planner_diagnostics.last_two_cluster_shadow_cluster_count
                  << " two_cluster_shadow_max_cluster_size="
                  << planner_diagnostics.last_two_cluster_shadow_max_cluster_size
                  << " two_cluster_shadow_baseline_actionful="
                  << planner_diagnostics.last_two_cluster_shadow_baseline_actionful
                  << " two_cluster_shadow_baseline_accepted_fw="
                  << planner_diagnostics.last_two_cluster_shadow_baseline_accepted_forward
                  << " two_cluster_shadow_baseline_blocked_fw="
                  << planner_diagnostics.last_two_cluster_shadow_baseline_blocked_forward
                  << " two_cluster_shadow_repair_actionful="
                  << planner_diagnostics.last_two_cluster_shadow_repair_actionful
                  << " two_cluster_shadow_repair_accepted_fw="
                  << planner_diagnostics.last_two_cluster_shadow_repair_accepted_forward
                  << " two_cluster_shadow_repair_blocked_fw="
                  << planner_diagnostics.last_two_cluster_shadow_repair_blocked_forward
                  << " carry_over_shadow_probe="
                  << planner_diagnostics.last_carry_over_shadow_probe
                  << " carry_over_shadow_improved_probe="
                  << planner_diagnostics.last_carry_over_shadow_improved_probe
                  << " carry_over_shadow_cluster_agents="
                  << planner_diagnostics.last_carry_over_shadow_cluster_agents
                  << " carry_over_shadow_overlap_agents="
                  << planner_diagnostics.last_carry_over_shadow_overlap_agents
                  << " carry_over_shadow_step0_max_cluster_size="
                  << planner_diagnostics.last_carry_over_shadow_step0_max_cluster_size
                  << " carry_over_shadow_step1_max_cluster_size="
                  << planner_diagnostics.last_carry_over_shadow_step1_max_cluster_size
                  << " carry_over_shadow_baseline_actionful="
                  << planner_diagnostics.last_carry_over_shadow_baseline_actionful
                  << " carry_over_shadow_baseline_accepted_fw="
                  << planner_diagnostics.last_carry_over_shadow_baseline_accepted_forward
                  << " carry_over_shadow_baseline_blocked_fw="
                  << planner_diagnostics.last_carry_over_shadow_baseline_blocked_forward
                  << " carry_over_shadow_repair_actionful="
                  << planner_diagnostics.last_carry_over_shadow_repair_actionful
                  << " carry_over_shadow_repair_accepted_fw="
                  << planner_diagnostics.last_carry_over_shadow_repair_accepted_forward
                  << " carry_over_shadow_repair_blocked_fw="
                  << planner_diagnostics.last_carry_over_shadow_repair_blocked_forward
                  << " short_horizon_subset_primary_attempt="
                  << planner_diagnostics.last_short_horizon_subset_primary_attempt
                  << " short_horizon_subset_primary_commit="
                  << planner_diagnostics.last_short_horizon_subset_primary_commit
                  << " short_horizon_subset_primary_profile="
                  << (planner_diagnostics.last_short_horizon_subset_primary_profile.empty()
                          ? "n/a"
                          : planner_diagnostics.last_short_horizon_subset_primary_profile)
                  << " short_horizon_subset_primary_reason="
                  << (planner_diagnostics.last_short_horizon_subset_primary_reason.empty()
                          ? "n/a"
                          : planner_diagnostics.last_short_horizon_subset_primary_reason)
                  << " short_horizon_subset_primary_frontier_size="
                  << planner_diagnostics.last_short_horizon_subset_primary_frontier_size
                  << " short_horizon_subset_primary_subset_size="
                  << planner_diagnostics.last_short_horizon_subset_primary_subset_size
                  << " short_horizon_subset_primary_horizon="
                  << planner_diagnostics.last_short_horizon_subset_primary_horizon
                  << " short_horizon_subset_primary_base_accepted_fw="
                  << planner_diagnostics.last_short_horizon_subset_primary_base_accepted_forward
                  << " short_horizon_subset_primary_final_accepted_fw="
                  << planner_diagnostics.last_short_horizon_subset_primary_final_accepted_forward
                  << " short_horizon_subset_primary_base_blocked_fw="
                  << planner_diagnostics.last_short_horizon_subset_primary_base_blocked_forward
                  << " short_horizon_subset_primary_final_blocked_fw="
                  << planner_diagnostics.last_short_horizon_subset_primary_final_blocked_forward
                  << " short_horizon_subset_primary_base_actionful_slots="
                  << planner_diagnostics.last_short_horizon_subset_primary_base_actionful_slots
                  << " short_horizon_subset_primary_final_actionful_slots="
                  << planner_diagnostics.last_short_horizon_subset_primary_final_actionful_slots
                  << " short_horizon_subset_primary_changed_agents="
                  << planner_diagnostics.last_short_horizon_subset_primary_changed_agents
                  << " short_horizon_subset_primary_changed_slots="
                  << planner_diagnostics.last_short_horizon_subset_primary_changed_slots
                  << " short_horizon_subset_primary_solved_clusters="
                  << planner_diagnostics.last_short_horizon_subset_primary_solved_clusters
                  << " short_horizon_subset_primary_cluster_count="
                  << planner_diagnostics.last_short_horizon_subset_primary_cluster_count
                  << " short_horizon_subset_primary_max_cluster_size="
                  << planner_diagnostics.last_short_horizon_subset_primary_max_cluster_size
                  << " short_horizon_subset_primary_near_goal_agents="
                  << planner_diagnostics.last_short_horizon_subset_primary_near_goal_agents
                  << " short_horizon_subset_primary_contested_agents="
                  << planner_diagnostics.last_short_horizon_subset_primary_contested_agents
                  << " short_horizon_subset_primary_step0_pair_bucket_count="
                  << planner_diagnostics.last_short_horizon_subset_primary_step0_pair_bucket_count
                  << " short_horizon_subset_primary_step0_pair_plus_one_candidate_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_step0_pair_plus_one_candidate_count
                  << " short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_step0_selector_pair_plus_one_selected_count
                  << " short_horizon_subset_primary_step0_selector_contested_pair_selected_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_step0_selector_contested_pair_selected_count
                  << " short_horizon_subset_primary_executor_pair_plus_one_expanded_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_executor_pair_plus_one_expanded_count
                  << " short_horizon_subset_primary_step0_pair_plus_one_unselected_count="
                  << planner_diagnostics
                         .last_short_horizon_subset_primary_step0_pair_plus_one_unselected_count
                  << " accepted_cost_shadow_probe="
                  << (accepted_cost_shadow_probe ? 1 : 0)
                  << " accepted_cost_shadow_reject="
                  << (accepted_cost_shadow_reject ? 1 : 0)
                  << " accepted_cost_shadow_threshold_ms="
                  << accepted_cost_shadow_threshold_ms
                  << " accepted_cost_shadow_reason="
                  << accepted_cost_shadow_reason
                  << " primary_pipeline_lane="
                  << (planner_diagnostics.last_primary_pipeline_lane.empty()
                          ? "n/a"
                          : planner_diagnostics.last_primary_pipeline_lane)
                  << " primary_pipeline_build_attempted="
                  << planner_diagnostics.last_primary_pipeline_build_attempted
                  << " primary_pipeline_build_succeeded="
                  << planner_diagnostics.last_primary_pipeline_build_succeeded
                  << std::endl;
    }

}

// Set the next goal locations for each agent based on the proposed schedule
void Entry::update_goal_locations(std::vector<int> & proposed_schedule)
{
    // record the proposed schedule so that we can tell the planner
    env->curr_task_schedule = proposed_schedule;

    // The first unfinished errand/location of each task is the next goal for the assigned agent.
    for (size_t i = 0; i < proposed_schedule.size(); i++)
    {
        env->goal_locations[i].clear();
        int t_id = proposed_schedule[i];
        if (t_id == -1)
            continue;

        int i_loc = env->task_pool[t_id].idx_next_loc;
        env->goal_locations[i].push_back({env->task_pool[t_id].locations.at(i_loc), env->task_pool[t_id].t_revealed});
    }
    return;
}
