#include "combined_track_planner_huge_instance_pipeline.hpp"

#include "Profile.h"

bool huge_instance_bounded_frontier_trace_matches(
    const SharedEnvironment& env,
    int step)
{
    int trace_step = -1;
    int trace_cycle = -1;
    int trace_timestep = -1;
    int trace_begin_timestep = -1;
    int trace_end_timestep = -1;
    bool configured = false;
    configured =
        env_override_int("LORR_HUGE_BOUNDED_FRONTIER_TRACE_STEP", trace_step) ||
        configured;
    configured =
        env_override_int(
            "LORR_HUGE_BOUNDED_FRONTIER_TRACE_PLANNER_CYCLE",
            trace_cycle) ||
        configured;
    configured =
        env_override_int(
            "LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP",
            trace_timestep) ||
        configured;
    configured =
        env_override_int(
            "LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP_BEGIN",
            trace_begin_timestep) ||
        configured;
    configured =
        env_override_int(
            "LORR_HUGE_BOUNDED_FRONTIER_TRACE_TIMESTEP_END",
            trace_end_timestep) ||
        configured;
    if (!configured)
        return false;
    if (trace_step >= 0 && step != trace_step)
        return false;
    if (trace_cycle >= 0 && current_planner_cycle_value != trace_cycle)
        return false;

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (trace_timestep >= 0)
        return observed_timestep == trace_timestep;
    if (trace_begin_timestep >= 0 && trace_end_timestep >= 0)
    {
        const int lo = std::min(trace_begin_timestep, trace_end_timestep);
        const int hi = std::max(trace_begin_timestep, trace_end_timestep);
        return observed_timestep >= lo && observed_timestep <= hi;
    }
    return true;
}

void mix_large_instance_trace_value(std::uint64_t& hash, int value)
{
    const std::uint64_t mixed =
        static_cast<std::uint64_t>(static_cast<std::uint32_t>(value));
    hash ^= mixed + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2);
}

int large_instance_action_trace_value(Action action)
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

struct HugeFinalLegRepairStallState
{
    std::vector<int> last_task_id_by_agent;
    std::vector<int> last_task_index_by_agent;
    std::vector<int> last_distance_by_agent;
    std::vector<int> stalled_calls_by_agent;
};

std::unordered_map<const SharedEnvironment*, HugeFinalLegRepairStallState>
    huge_final_leg_repair_stall_states;

struct IronFinalLegFlowBucket
{
    int selected = 0;
    int actionful = 0;
    int forward = 0;
    int turn = 0;
    int wait = 0;
    int blocked_forward = 0;
    int guided_batch = 0;
    int guided_opened_wait = 0;
    int opened_wait = 0;
    long long distance_sum = 0;
};

struct IronFinalLegFlowDiagnostics
{
    bool enabled = false;
    IronFinalLegFlowBucket buckets[4];
};

struct IronBoundedRouteCommitmentMemory
{
    std::vector<int> last_task_id_by_agent;
    std::vector<int> last_task_index_by_agent;
    std::vector<int> last_goal_by_agent;
    std::vector<int> last_timestep_by_agent;
    std::vector<int> last_planner_cycle_by_agent;
};

std::unordered_map<const SharedEnvironment*, IronBoundedRouteCommitmentMemory>
    iron_bounded_route_commitment_memories;

struct IronBoundedRouteCommitmentDiagnostics
{
    bool enabled = false;
    int observed_timestep = 0;
    std::vector<int> call_task_id_by_agent;
    std::vector<int> call_task_index_by_agent;
    std::vector<int> call_goal_by_agent;
    std::vector<int> call_step_by_agent;
    long long selected = 0;
    long long actionful = 0;
    long long forward = 0;
    long long turn = 0;
    long long wait = 0;
    long long same_call_continuation = 0;
    long long cross_call_continuation = 0;
    long long cross_call_task_changed = 0;
    long long wait_after_same_call_continuation = 0;
    long long wait_after_cross_call_continuation = 0;
    long long wait_with_progress_target_free = 0;
    long long wait_with_progress_target_reserved = 0;
    long long wait_with_progress_target_occupied = 0;
    long long wait_with_progress_reverse_edge = 0;
    long long wait_without_progress_target = 0;
    long long opened_wait = 0;
    long long distance_sum = 0;
};

struct IronExecutableCommitOrderStats
{
    int invocations = 0;
    int candidates = 0;
    int clear_forward = 0;
    int occupied_forward = 0;
    int reverse_edge_risk = 0;
    int turn = 0;
    int wait = 0;
    int final_leg = 0;
    int opened_wait = 0;
};

struct IronExecutableFrontierSelectStats
{
    int invocations = 0;
    int candidates = 0;
    int kept = 0;
    int clear_forward = 0;
    int occupied_forward = 0;
    int turn = 0;
    int wait = 0;
    int final_leg = 0;
    int close_to_next = 0;
    int opened_wait = 0;
    int two_leg = 0;
    int paired_yield_candidates = 0;
    int paired_yield_escape_ready = 0;
    int paired_yield_turn_ready = 0;
};

struct IronCompletionYieldSelectStats
{
    int invocations = 0;
    int candidates = 0;
    int kept = 0;
    int reached = 0;
    int blocked = 0;
    int clear_forward = 0;
    int turns = 0;
    int waits = 0;
    int final_leg = 0;
    int close_to_next = 0;
    int opened_wait = 0;
    int two_leg = 0;
    long long progress_sum = 0;
};

struct IronBoundedOwnerGroupRhppStats
{
    int candidates = 0;
    int blocked_candidates = 0;
    int attempted_clusters = 0;
    int solver_failures = 0;
    int no_gain = 0;
    int applied_clusters = 0;
    int applied_agents = 0;
    int accepted_forward_gain = 0;
    int actionful_gain = 0;
    int forward_actions = 0;
    int skipped_assigned = 0;
};

struct IronContinuationAssignmentGuardStats
{
    int active_assignments = 0;
    int final_leg_assignments = 0;
    int final_leg_pct = 0;
    int min_active_required = 0;
    bool enabled = false;
    bool disabled_continuation = false;
};

int iron_continuation_assignment_guard_observed_timestep(
    const SharedEnvironment& env)
{
    return env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
}

bool iron_continuation_assignment_guard_enabled()
{
    return env_flag_enabled(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_ENABLE",
        false);
}

int iron_continuation_assignment_guard_start_timestep()
{
    int value = 0;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_START_TIMESTEP",
        value);
    return std::max(0, std::min(1000000, value));
}

int iron_continuation_assignment_guard_min_active_assignments()
{
    int value = 0;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_MIN_ACTIVE",
        value);
    return std::max(0, std::min(1000000, value));
}

int iron_continuation_assignment_guard_min_active_pct()
{
    int value = 0;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_MIN_ACTIVE_PCT",
        value);
    return std::max(0, std::min(100, value));
}

int iron_continuation_assignment_guard_max_final_leg_pct()
{
    int value = 100;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_ASSIGNMENT_GUARD_MAX_FINAL_LEG_PCT",
        value);
    return std::max(0, std::min(100, value));
}

IronContinuationAssignmentGuardStats evaluate_iron_continuation_assignment_guard(
    const SharedEnvironment& env)
{
    IronContinuationAssignmentGuardStats stats;
    stats.enabled = iron_continuation_assignment_guard_enabled();
    if (!stats.enabled)
        return stats;

    const int observed =
        iron_continuation_assignment_guard_observed_timestep(env);
    if (observed < iron_continuation_assignment_guard_start_timestep())
        return stats;

    for (int agent_id = 0;
         agent_id < static_cast<int>(env.curr_task_schedule.size()) &&
         agent_id < static_cast<int>(env.curr_states.size());
         ++agent_id)
    {
        if (env.curr_task_schedule[agent_id] < 0)
            continue;
        stats.active_assignments += 1;
        const LargeInstanceTaskFrontierInfo info =
            large_instance_task_frontier_info(
                env, agent_id, env.curr_states[agent_id]);
        if (info.assigned && info.final_leg)
            stats.final_leg_assignments += 1;
    }

    const int active_pct_required =
        env.num_of_agents > 0
            ? (env.num_of_agents *
                   iron_continuation_assignment_guard_min_active_pct() +
               99) /
                  100
            : 0;
    stats.min_active_required =
        std::max(
            iron_continuation_assignment_guard_min_active_assignments(),
            active_pct_required);
    stats.final_leg_pct =
        stats.active_assignments > 0
            ? (stats.final_leg_assignments * 100) / stats.active_assignments
            : 0;

    if (stats.active_assignments < stats.min_active_required)
        stats.disabled_continuation = true;
    if (stats.final_leg_pct >
        iron_continuation_assignment_guard_max_final_leg_pct())
    {
        stats.disabled_continuation = true;
    }
    return stats;
}

bool iron_bounded_owner_group_rhpp_enabled()
{
    return huge_instance_iron_harvest_profile_active() &&
           env_flag_enabled(
               "LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_ENABLE",
               false);
}

int iron_bounded_owner_group_rhpp_start_timestep()
{
    int value = 0;
    env_override_int(
        "LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_START_TIMESTEP",
        value);
    return std::max(0, std::min(1000000, value));
}

int iron_bounded_owner_group_rhpp_budget_per_step()
{
    int value = 4;
    env_override_int(
        "LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_BUDGET_PER_STEP",
        value);
    return std::max(0, std::min(128, value));
}

int iron_bounded_owner_group_rhpp_max_candidates()
{
    int value = 96;
    env_override_int(
        "LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_MAX_CANDIDATES",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_bounded_owner_group_rhpp_min_distance()
{
    int value = 32;
    env_override_int(
        "LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_MIN_DISTANCE",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_bounded_owner_group_rhpp_option_limit()
{
    int value = 4;
    env_override_int(
        "LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_OPTION_LIMIT",
        value);
    return std::max(1, std::min(8, value));
}

bool iron_bounded_owner_group_rhpp_stdout_enabled()
{
    return iron_bounded_owner_group_rhpp_enabled() &&
           env_flag_enabled(
               "LORR_IRON_BOUNDED_OWNER_GROUP_RHPP_STDOUT",
               false);
}

bool iron_executable_commit_order_enabled(const SharedEnvironment& env)
{
    return huge_instance_iron_harvest_profile_active() &&
           env_flag_enabled(
               "LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_ENABLE",
               false);
}

int iron_executable_commit_order_start_timestep()
{
    int value = 0;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_START_TIMESTEP",
        value);
    return std::max(0, std::min(1000000, value));
}

int iron_executable_commit_order_clear_forward_credit()
{
    int value = 64;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_CLEAR_FORWARD_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_commit_order_occupied_penalty()
{
    int value = 96;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_OCCUPIED_PENALTY",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_commit_order_turn_penalty()
{
    int value = 24;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_TURN_PENALTY",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_commit_order_wait_penalty()
{
    int value = 192;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_WAIT_PENALTY",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_commit_order_final_leg_credit()
{
    int value = 16;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_FINAL_LEG_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_commit_order_opened_wait_credit()
{
    int value = 8;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_OPENED_WAIT_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

bool iron_executable_commit_order_final_leg_only()
{
    return env_flag_enabled(
        "LORR_IRON_BOUNDED_EXECUTABLE_COMMIT_ORDER_FINAL_LEG_ONLY",
        false);
}

bool iron_executable_frontier_select_enabled(const SharedEnvironment& env)
{
    return huge_instance_iron_harvest_profile_active() &&
           env_flag_enabled(
               "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_ENABLE",
               false);
}

int iron_executable_frontier_select_start_timestep()
{
    int value = 0;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_START_TIMESTEP",
        value);
    return std::max(0, std::min(1000000, value));
}

int iron_executable_frontier_select_budget(int active_cap)
{
    int value = active_cap;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_BUDGET",
        value);
    return std::max(1, std::min(8192, value));
}

int iron_executable_frontier_select_clear_forward_credit()
{
    int value = 96;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_CLEAR_FORWARD_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_frontier_select_occupied_penalty()
{
    int value = 128;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_OCCUPIED_PENALTY",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_frontier_select_turn_penalty()
{
    int value = 32;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_TURN_PENALTY",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_frontier_select_wait_penalty()
{
    int value = 256;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_WAIT_PENALTY",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_frontier_select_final_leg_credit()
{
    int value = 32;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_FINAL_LEG_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_frontier_select_close_to_next_credit()
{
    int value = 32;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_CLOSE_TO_NEXT_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_frontier_select_opened_wait_credit()
{
    int value = 16;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_OPENED_WAIT_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_frontier_select_two_leg_credit()
{
    int value = 24;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_TWO_LEG_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_frontier_select_distance_divisor()
{
    int value = 64;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_DISTANCE_DIVISOR",
        value);
    return std::max(1, std::min(4096, value));
}

bool iron_executable_frontier_select_paired_yield_enabled()
{
    return env_flag_enabled(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_PAIRED_YIELD_ENABLE",
        false);
}

int iron_executable_frontier_select_paired_yield_credit()
{
    int value = 96;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_PAIRED_YIELD_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_executable_frontier_select_paired_yield_turn_credit()
{
    int value = 48;
    env_override_int(
        "LORR_IRON_BOUNDED_EXECUTABLE_FRONTIER_SELECT_PAIRED_YIELD_TURN_CREDIT",
        value);
    return std::max(0, std::min(4096, value));
}

bool iron_frontier_blocker_has_paired_yield_escape(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    const std::unordered_map<int, int>& occupant_by_location,
    int requester_location,
    int blocker_id,
    bool& turn_ready)
{
    turn_ready = false;
    if (blocker_id < 0 ||
        blocker_id >= static_cast<int>(simulated_states.size()))
    {
        return false;
    }

    const State& blocker_state = simulated_states[blocker_id];
    int forward_location = -1;
    if (try_forward_next_location(env, blocker_state, forward_location) &&
        forward_location != requester_location)
    {
        const auto occupant_it = occupant_by_location.find(forward_location);
        if (occupant_it == occupant_by_location.end() ||
            occupant_it->second == blocker_id)
        {
            return true;
        }
    }

    const int orientations[2] = {
        (blocker_state.orientation + 1) % 4,
        (blocker_state.orientation + 3) % 4};
    for (int orientation : orientations)
    {
        State turned_state = blocker_state;
        turned_state.orientation = orientation;
        int turned_forward_location = -1;
        if (!try_forward_next_location(env, turned_state, turned_forward_location) ||
            turned_forward_location == requester_location)
        {
            continue;
        }
        const auto occupant_it =
            occupant_by_location.find(turned_forward_location);
        if (occupant_it == occupant_by_location.end() ||
            occupant_it->second == blocker_id)
        {
            turn_ready = true;
            return true;
        }
    }
    return false;
}

bool iron_completion_yield_select_enabled(const SharedEnvironment& env)
{
    return huge_instance_iron_harvest_profile_active() &&
           env_flag_enabled(
               "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_ENABLE",
               false);
}

int iron_completion_yield_select_start_timestep()
{
    int value = 0;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_START_TIMESTEP",
        value);
    return std::max(0, std::min(1000000, value));
}

int iron_completion_yield_select_budget(int active_cap)
{
    int value = active_cap * 2;
    env_override_int("LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_BUDGET", value);
    return std::max(1, std::min(8192, value));
}

int iron_completion_yield_select_horizon()
{
    int value = 4;
    env_override_int("LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_HORIZON", value);
    return std::max(1, std::min(16, value));
}

int iron_completion_yield_select_progress_weight()
{
    int value = 24;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_PROGRESS_WEIGHT",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_completion_yield_select_reached_bonus()
{
    int value = 512;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_REACHED_BONUS",
        value);
    return std::max(0, std::min(16384, value));
}

int iron_completion_yield_select_blocked_penalty()
{
    int value = 256;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_BLOCKED_PENALTY",
        value);
    return std::max(0, std::min(8192, value));
}

int iron_completion_yield_select_turn_penalty()
{
    int value = 8;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_TURN_PENALTY",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_completion_yield_select_wait_penalty()
{
    int value = 64;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_WAIT_PENALTY",
        value);
    return std::max(0, std::min(4096, value));
}

int iron_completion_yield_select_final_leg_bonus()
{
    int value = 96;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_FINAL_LEG_BONUS",
        value);
    return std::max(0, std::min(8192, value));
}

int iron_completion_yield_select_close_to_next_bonus()
{
    int value = 96;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_CLOSE_TO_NEXT_BONUS",
        value);
    return std::max(0, std::min(8192, value));
}

int iron_completion_yield_select_opened_wait_bonus()
{
    int value = 32;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_OPENED_WAIT_BONUS",
        value);
    return std::max(0, std::min(8192, value));
}

int iron_completion_yield_select_two_leg_bonus()
{
    int value = 48;
    env_override_int(
        "LORR_IRON_BOUNDED_COMPLETION_YIELD_SELECT_TWO_LEG_BONUS",
        value);
    return std::max(0, std::min(8192, value));
}

void apply_iron_completion_yield_select(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    std::vector<PlannerFrontierCandidate>& frontier,
    int active_cap,
    IronCompletionYieldSelectStats& stats)
{
    if (!iron_completion_yield_select_enabled(env) ||
        static_cast<int>(frontier.size()) <= active_cap)
    {
        return;
    }

    const int now =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (now < iron_completion_yield_select_start_timestep())
        return;

    const int keep_count =
        std::min(
            static_cast<int>(frontier.size()),
            iron_completion_yield_select_budget(active_cap));
    if (keep_count >= static_cast<int>(frontier.size()))
        return;

    std::unordered_map<int, int> occupant_by_location;
    occupant_by_location.reserve(simulated_states.size() * 2);
    for (int agent_id = 0;
         agent_id < static_cast<int>(simulated_states.size());
         ++agent_id)
    {
        const int location = simulated_states[agent_id].location;
        if (location >= 0 && location < static_cast<int>(env.map.size()))
            occupant_by_location[location] = agent_id;
    }

    const int horizon = iron_completion_yield_select_horizon();
    const int progress_weight = iron_completion_yield_select_progress_weight();
    const int reached_bonus = iron_completion_yield_select_reached_bonus();
    const int blocked_penalty = iron_completion_yield_select_blocked_penalty();
    const int turn_penalty = iron_completion_yield_select_turn_penalty();
    const int wait_penalty = iron_completion_yield_select_wait_penalty();
    const int final_leg_bonus = iron_completion_yield_select_final_leg_bonus();
    const int close_to_next_bonus =
        iron_completion_yield_select_close_to_next_bonus();
    const int opened_wait_bonus =
        iron_completion_yield_select_opened_wait_bonus();
    const int two_leg_bonus = iron_completion_yield_select_two_leg_bonus();

    struct ScoredCandidate
    {
        PlannerFrontierCandidate candidate;
        int score = 0;
        int progress = 0;
        int distance = std::numeric_limits<int>::max() / 4;
        int original_index = 0;
    };

    std::vector<ScoredCandidate> scored;
    scored.reserve(frontier.size());
    for (int index = 0; index < static_cast<int>(frontier.size()); ++index)
    {
        const PlannerFrontierCandidate& candidate = frontier[index];
        ScoredCandidate entry;
        entry.candidate = candidate;
        entry.original_index = index;

        if (candidate.agent_id < 0 ||
            candidate.agent_id >= static_cast<int>(simulated_states.size()))
        {
            entry.score = -blocked_penalty * 2;
            scored.push_back(entry);
            continue;
        }

        const State& start_state = simulated_states[candidate.agent_id];
        const LargeInstanceTaskFrontierInfo info =
            large_instance_task_frontier_info(
                env, candidate.agent_id, start_state);
        const int target_location = candidate.goal_location;
        const int start_distance =
            large_instance_manhattan_distance(
                env, start_state.location, target_location);
        entry.distance = start_distance;

        State probe_state = start_state;
        int best_distance = start_distance;
        int clear_forwards = 0;
        int turns = 0;
        int waits = 0;
        bool blocked = false;
        bool reached = probe_state.location == target_location;
        for (int depth = 0; depth < horizon && !reached; ++depth)
        {
            const LargeInstancePreferredStep step =
                choose_large_instance_greedy_step(
                    probe_state, target_location, env);
            if (!step.has_target || step.action == Action::W)
            {
                waits += 1;
                break;
            }
            State next_state =
                rollout_next_state_simple(probe_state, step.action, env);
            if (step.action == Action::FW)
            {
                if (next_state.location == probe_state.location)
                {
                    blocked = true;
                    break;
                }
                const auto occupant_it =
                    occupant_by_location.find(next_state.location);
                if (occupant_it != occupant_by_location.end() &&
                    occupant_it->second != candidate.agent_id)
                {
                    blocked = true;
                    break;
                }
                clear_forwards += 1;
            }
            else
            {
                turns += 1;
            }
            probe_state = next_state;
            const int distance =
                large_instance_manhattan_distance(
                    env, probe_state.location, target_location);
            best_distance = std::min(best_distance, distance);
            reached = probe_state.location == target_location;
        }

        const int progress =
            start_distance < std::numeric_limits<int>::max() / 8
                ? std::max(0, start_distance - best_distance)
                : 0;
        int score = progress * progress_weight;
        if (reached)
            score += reached_bonus;
        if (blocked)
            score -= blocked_penalty;
        score -= turns * turn_penalty;
        score -= waits * wait_penalty;
        score += clear_forwards;

        if (info.final_leg)
        {
            score += final_leg_bonus;
            stats.final_leg += 1;
        }
        if (info.close_to_next)
        {
            score += close_to_next_bonus;
            stats.close_to_next += 1;
        }
        if (info.opened_wait_priority)
        {
            score += opened_wait_bonus;
            stats.opened_wait += 1;
        }
        if (candidate.task_frontier_handoff &&
            candidate.task_frontier_two_leg_first_at_next)
        {
            score += two_leg_bonus;
            stats.two_leg += 1;
        }

        if (reached)
            stats.reached += 1;
        if (blocked)
            stats.blocked += 1;
        stats.clear_forward += clear_forwards;
        stats.turns += turns;
        stats.waits += waits;
        stats.progress_sum += progress;

        entry.score = score;
        entry.progress = progress;
        scored.push_back(entry);
    }

    std::partial_sort(
        scored.begin(),
        scored.begin() + keep_count,
        scored.end(),
        [](const ScoredCandidate& lhs, const ScoredCandidate& rhs) {
            if (lhs.score != rhs.score)
                return lhs.score > rhs.score;
            if (lhs.progress != rhs.progress)
                return lhs.progress > rhs.progress;
            if (lhs.distance != rhs.distance)
                return lhs.distance < rhs.distance;
            return lhs.original_index < rhs.original_index;
        });

    std::vector<PlannerFrontierCandidate> selected;
    selected.reserve(keep_count);
    for (int index = 0; index < keep_count; ++index)
        selected.push_back(scored[index].candidate);
    frontier.swap(selected);

    stats.invocations += 1;
    stats.candidates += static_cast<int>(scored.size());
    stats.kept += keep_count;
}

void apply_iron_executable_frontier_select(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    std::vector<PlannerFrontierCandidate>& frontier,
    int active_cap,
    IronExecutableFrontierSelectStats& stats)
{
    if (!iron_executable_frontier_select_enabled(env) ||
        static_cast<int>(frontier.size()) <= active_cap)
    {
        return;
    }

    const int now =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (now < iron_executable_frontier_select_start_timestep())
        return;

    const int keep_count =
        std::min(
            static_cast<int>(frontier.size()),
            iron_executable_frontier_select_budget(active_cap));
    if (keep_count >= static_cast<int>(frontier.size()))
        return;

    std::unordered_map<int, int> occupant_by_location;
    occupant_by_location.reserve(simulated_states.size() * 2);
    for (int agent_id = 0;
         agent_id < static_cast<int>(simulated_states.size());
         ++agent_id)
    {
        const int location = simulated_states[agent_id].location;
        if (location >= 0 && location < static_cast<int>(env.map.size()))
            occupant_by_location[location] = agent_id;
    }

    const int clear_forward_credit =
        iron_executable_frontier_select_clear_forward_credit();
    const int occupied_penalty =
        iron_executable_frontier_select_occupied_penalty();
    const int turn_penalty = iron_executable_frontier_select_turn_penalty();
    const int wait_penalty = iron_executable_frontier_select_wait_penalty();
    const int final_leg_credit =
        iron_executable_frontier_select_final_leg_credit();
    const int close_to_next_credit =
        iron_executable_frontier_select_close_to_next_credit();
    const int opened_wait_credit =
        iron_executable_frontier_select_opened_wait_credit();
    const int two_leg_credit =
        iron_executable_frontier_select_two_leg_credit();
    const int distance_divisor =
        iron_executable_frontier_select_distance_divisor();
    const bool paired_yield_enabled =
        iron_executable_frontier_select_paired_yield_enabled();
    const int paired_yield_credit =
        iron_executable_frontier_select_paired_yield_credit();
    const int paired_yield_turn_credit =
        iron_executable_frontier_select_paired_yield_turn_credit();

    struct ScoredCandidate
    {
        PlannerFrontierCandidate candidate;
        int score = 0;
        int distance = std::numeric_limits<int>::max() / 4;
        int original_index = 0;
    };

    std::vector<ScoredCandidate> scored;
    scored.reserve(frontier.size());
    for (int index = 0; index < static_cast<int>(frontier.size()); ++index)
    {
        const PlannerFrontierCandidate& candidate = frontier[index];
        ScoredCandidate entry;
        entry.candidate = candidate;
        entry.original_index = index;

        if (candidate.agent_id < 0 ||
            candidate.agent_id >= static_cast<int>(simulated_states.size()))
        {
            entry.score = wait_penalty * 2;
            scored.push_back(entry);
            continue;
        }

        const State& state = simulated_states[candidate.agent_id];
        const LargeInstanceTaskFrontierInfo info =
            large_instance_task_frontier_info(env, candidate.agent_id, state);
        entry.distance = info.assigned
                             ? info.distance_to_next
                             : large_instance_manhattan_distance(
                                   env, state.location, candidate.goal_location);

        int score = entry.distance / distance_divisor;
        const LargeInstancePreferredStep preferred_step =
            choose_large_instance_greedy_step(state, candidate.goal_location, env);
        if (!preferred_step.has_target || preferred_step.action == Action::W)
        {
            score += wait_penalty;
            stats.wait += 1;
        }
        else if (preferred_step.action == Action::FW)
        {
            const auto occupant_it =
                occupant_by_location.find(preferred_step.target_location);
            if (occupant_it == occupant_by_location.end())
            {
                score -= clear_forward_credit;
                stats.clear_forward += 1;
            }
            else
            {
                score += occupied_penalty;
                if (paired_yield_enabled)
                {
                    stats.paired_yield_candidates += 1;
                    bool paired_turn_ready = false;
                    if (iron_frontier_blocker_has_paired_yield_escape(
                            env,
                            simulated_states,
                            occupant_by_location,
                            state.location,
                            occupant_it->second,
                            paired_turn_ready))
                    {
                        score -= paired_turn_ready
                                     ? paired_yield_turn_credit
                                     : paired_yield_credit;
                        if (paired_turn_ready)
                            stats.paired_yield_turn_ready += 1;
                        else
                            stats.paired_yield_escape_ready += 1;
                    }
                }
                stats.occupied_forward += 1;
            }
        }
        else
        {
            score += turn_penalty;
            stats.turn += 1;
        }

        if (info.final_leg)
        {
            score -= final_leg_credit;
            stats.final_leg += 1;
        }
        if (info.close_to_next)
        {
            score -= close_to_next_credit;
            stats.close_to_next += 1;
        }
        if (info.opened_wait_priority)
        {
            score -= opened_wait_credit;
            stats.opened_wait += 1;
        }
        if (candidate.task_frontier_handoff &&
            candidate.task_frontier_two_leg_first_at_next)
        {
            score -= two_leg_credit;
            stats.two_leg += 1;
        }

        entry.score = score;
        scored.push_back(entry);
    }

    std::partial_sort(
        scored.begin(),
        scored.begin() + keep_count,
        scored.end(),
        [](const ScoredCandidate& lhs, const ScoredCandidate& rhs) {
            if (lhs.score != rhs.score)
                return lhs.score < rhs.score;
            if (lhs.distance != rhs.distance)
                return lhs.distance < rhs.distance;
            return lhs.original_index < rhs.original_index;
        });

    std::vector<PlannerFrontierCandidate> selected;
    selected.reserve(keep_count);
    for (int index = 0; index < keep_count; ++index)
        selected.push_back(scored[index].candidate);
    frontier.swap(selected);

    stats.invocations += 1;
    stats.candidates += static_cast<int>(scored.size());
    stats.kept += keep_count;
}

void apply_iron_executable_commit_order(
    const SharedEnvironment& env,
    const std::vector<State>& simulated_states,
    std::vector<PlannerFrontierCandidate>& frontier,
    IronExecutableCommitOrderStats& stats)
{
    if (!iron_executable_commit_order_enabled(env) || frontier.size() <= 1)
        return;

    const int now =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (now < iron_executable_commit_order_start_timestep())
        return;

    std::unordered_map<int, int> occupant_by_location;
    occupant_by_location.reserve(simulated_states.size() * 2);
    for (int agent_id = 0;
         agent_id < static_cast<int>(simulated_states.size());
         ++agent_id)
    {
        const int location = simulated_states[agent_id].location;
        if (location >= 0 && location < static_cast<int>(env.map.size()))
            occupant_by_location[location] = agent_id;
    }

    std::vector<char> selected_agent(env.num_of_agents, 0);
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        if (candidate.agent_id >= 0 && candidate.agent_id < env.num_of_agents)
            selected_agent[candidate.agent_id] = 1;
    }

    const int clear_forward_credit =
        iron_executable_commit_order_clear_forward_credit();
    const int occupied_penalty =
        iron_executable_commit_order_occupied_penalty();
    const int turn_penalty = iron_executable_commit_order_turn_penalty();
    const int wait_penalty = iron_executable_commit_order_wait_penalty();
    const int final_leg_credit =
        iron_executable_commit_order_final_leg_credit();
    const int opened_wait_credit =
        iron_executable_commit_order_opened_wait_credit();
    const bool final_leg_only =
        iron_executable_commit_order_final_leg_only();

    struct ScoredCandidate
    {
        PlannerFrontierCandidate candidate;
        int score = 0;
        int distance = std::numeric_limits<int>::max() / 4;
        int original_index = 0;
    };

    std::vector<ScoredCandidate> scored;
    scored.reserve(frontier.size());
    for (int index = 0; index < static_cast<int>(frontier.size()); ++index)
    {
        const PlannerFrontierCandidate& candidate = frontier[index];
        ScoredCandidate entry;
        entry.candidate = candidate;
        entry.original_index = index;

        if (candidate.agent_id < 0 ||
            candidate.agent_id >= static_cast<int>(simulated_states.size()))
        {
            entry.score = wait_penalty * 2;
            scored.push_back(entry);
            continue;
        }

        const State& state = simulated_states[candidate.agent_id];
        const LargeInstanceTaskFrontierInfo info =
            large_instance_task_frontier_info(env, candidate.agent_id, state);
        entry.distance = info.assigned
                             ? info.distance_to_next
                             : large_instance_manhattan_distance(
                                   env, state.location, candidate.goal_location);
        if (final_leg_only && !info.final_leg)
        {
            entry.score = wait_penalty;
            scored.push_back(entry);
            continue;
        }

        const LargeInstancePreferredStep preferred_step =
            choose_large_instance_greedy_step(state, candidate.goal_location, env);
        Action action = preferred_step.action;
        int score = 0;
        if (!preferred_step.has_target || action == Action::W)
        {
            score += wait_penalty;
            stats.wait += 1;
        }
        else if (action == Action::FW)
        {
            const int target = preferred_step.target_location;
            const auto occupant_it = occupant_by_location.find(target);
            if (occupant_it == occupant_by_location.end())
            {
                score -= clear_forward_credit;
                stats.clear_forward += 1;
            }
            else
            {
                score += occupied_penalty;
                if (occupant_it->second >= 0 &&
                    occupant_it->second < static_cast<int>(selected_agent.size()) &&
                    selected_agent[occupant_it->second])
                {
                    score -= clear_forward_credit / 2;
                }
                stats.occupied_forward += 1;
            }

            const int forward_location = target;
            int blocker_forward_location = -1;
            if (occupant_it != occupant_by_location.end() &&
                occupant_it->second >= 0 &&
                occupant_it->second <
                    static_cast<int>(simulated_states.size()) &&
                try_forward_next_location(
                    env,
                    simulated_states[occupant_it->second],
                    blocker_forward_location) &&
                blocker_forward_location == state.location)
            {
                score += occupied_penalty;
                stats.reverse_edge_risk += 1;
            }
            (void) forward_location;
        }
        else
        {
            score += turn_penalty;
            stats.turn += 1;
        }

        if (info.final_leg)
        {
            score -= final_leg_credit;
            stats.final_leg += 1;
        }
        if (info.opened_wait_priority)
        {
            score -= opened_wait_credit;
            stats.opened_wait += 1;
        }
        if (candidate.task_frontier_handoff &&
            candidate.task_frontier_two_leg_first_at_next)
        {
            score -= opened_wait_credit;
        }

        entry.score = score;
        scored.push_back(entry);
    }

    std::stable_sort(
        scored.begin(),
        scored.end(),
        [](const ScoredCandidate& lhs, const ScoredCandidate& rhs) {
            if (lhs.score != rhs.score)
                return lhs.score < rhs.score;
            if (lhs.distance != rhs.distance)
                return lhs.distance < rhs.distance;
            return lhs.original_index < rhs.original_index;
        });

    for (std::size_t index = 0; index < scored.size(); ++index)
        frontier[index] = scored[index].candidate;

    stats.invocations += 1;
    stats.candidates += static_cast<int>(frontier.size());
}

IronBoundedOwnerGroupRhppStats apply_iron_bounded_owner_group_rhpp_step(
    const SharedEnvironment& env,
    int step,
    const std::vector<PlannerFrontierCandidate>& frontier,
    const CombinedTrackCuda::PlannerPathBatch& batched_paths,
    bool use_guided,
    const std::vector<State>& simulated_states,
    Plan& plan,
    std::vector<State>& next_states,
    std::set<int>& reserved_locations,
    std::set<std::pair<int, int>>& accepted_edges,
    std::unordered_map<int, int>& occupant_by_location,
    std::vector<char>& action_assigned)
{
    IronBoundedOwnerGroupRhppStats stats;
    if (!iron_bounded_owner_group_rhpp_enabled())
        return stats;
    if (!CombinedTrackGuidance::available())
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_bounded_owner_group_rhpp_guidance_unavailable");
        return stats;
    }

    const int observed =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (observed < iron_bounded_owner_group_rhpp_start_timestep())
        return stats;

    const int budget = iron_bounded_owner_group_rhpp_budget_per_step();
    const int max_candidates = iron_bounded_owner_group_rhpp_max_candidates();
    if (budget <= 0 || max_candidates <= 0 || frontier.empty())
        return stats;

    const int min_distance = iron_bounded_owner_group_rhpp_min_distance();
    const int option_limit = iron_bounded_owner_group_rhpp_option_limit();
    const bool sparse_mode = false;
    std::unordered_map<int, int> next_request_counts;

    auto agent_goal_location = [&](int agent_id) {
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
    };

    for (std::size_t index = 0;
         index < frontier.size() &&
         stats.candidates < max_candidates &&
         stats.applied_clusters < budget;
         ++index)
    {
        const PlannerFrontierCandidate& candidate = frontier[index];
        const int agent_id = candidate.agent_id;
        if (agent_id < 0 ||
            agent_id >= static_cast<int>(simulated_states.size()) ||
            agent_id >= static_cast<int>(action_assigned.size()))
        {
            continue;
        }
        if (action_assigned[agent_id])
        {
            stats.skipped_assigned += 1;
            continue;
        }

        const State& requester_state = simulated_states[agent_id];
        const LargeInstanceTaskFrontierInfo info =
            large_instance_task_frontier_info(env, agent_id, requester_state);
        if (!info.assigned || !info.final_leg ||
            info.distance_to_next < min_distance)
        {
            continue;
        }

        Action base_action = Action::W;
        int intended_location = -1;
        if (use_guided &&
            index < batched_paths.next_locations.size() &&
            batched_paths.next_locations[index] >= 0)
        {
            intended_location = batched_paths.next_locations[index];
            (void)try_resolve_action_for_next_location(
                requester_state,
                intended_location,
                env,
                base_action);
        }
        if (base_action == Action::W)
        {
            const LargeInstancePreferredStep greedy_step =
                choose_large_instance_greedy_step(
                    requester_state, candidate.goal_location, env);
            base_action = greedy_step.action;
            intended_location = greedy_step.target_location;
        }
        if (base_action != Action::FW || intended_location < 0 ||
            intended_location == requester_state.location)
        {
            continue;
        }

        stats.candidates += 1;
        const auto reverse_edge =
            std::make_pair(intended_location, requester_state.location);
        const bool blocked =
            reserved_locations.find(intended_location) !=
                reserved_locations.end() ||
            accepted_edges.find(reverse_edge) != accepted_edges.end();
        if (!blocked)
            continue;
        stats.blocked_candidates += 1;

        const auto blocker_it = occupant_by_location.find(intended_location);
        if (blocker_it == occupant_by_location.end())
            continue;
        const int blocker_id = blocker_it->second;
        if (blocker_id == agent_id ||
            blocker_id < 0 ||
            blocker_id >= static_cast<int>(simulated_states.size()) ||
            blocker_id >= static_cast<int>(action_assigned.size()) ||
            action_assigned[blocker_id])
        {
            continue;
        }

        std::vector<LocalClusterAgent> cluster;
        cluster.reserve(2);
        LocalClusterAgent requester;
        requester.agent_id = agent_id;
        requester.goal_location = candidate.goal_location;
        requester.lower_bound = std::max(0, info.distance_to_next);
        requester.next_location = intended_location;
        requester.next_conflict = 2;
        requester.base_action = Action::FW;
        requester.requested_forward = true;
        requester.dependency_target = true;
        cluster.push_back(requester);

        LocalClusterAgent blocker;
        blocker.agent_id = blocker_id;
        blocker.goal_location = agent_goal_location(blocker_id);
        if (blocker.goal_location < 0)
            blocker.goal_location = simulated_states[blocker_id].location;
        blocker.lower_bound =
            large_instance_manhattan_distance(
                env,
                simulated_states[blocker_id].location,
                blocker.goal_location);
        if (blocker.lower_bound >= INT_MAX / 8)
            blocker.lower_bound = 0;
        blocker.next_location = simulated_states[blocker_id].location;
        blocker.next_conflict = 1;
        blocker.base_action = Action::W;
        blocker.requested_forward = false;
        blocker.yield_priority = true;
        cluster.push_back(blocker);

        std::set<int> cluster_reserved = reserved_locations;
        std::set<std::pair<int, int>> cluster_edges = accepted_edges;
        for (const LocalClusterAgent& cluster_agent : cluster)
        {
            const State& state = simulated_states[cluster_agent.agent_id];
            cluster_reserved.erase(state.location);
        }

        LocalClusterShadowEvaluation baseline;
        baseline.blocked_forward = 1;
        std::unordered_map<int, LocalActionOption> solution;
        stats.attempted_clusters += 1;
        if (!solve_local_cluster_joint_step(
                cluster,
                simulated_states,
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
            stats.solver_failures += 1;
            continue;
        }

        const LocalClusterShadowEvaluation repaired =
            evaluate_local_cluster_solution(cluster, solution);
        if (repaired.accepted_forward <= baseline.accepted_forward ||
            repaired.blocked_forward > 0 ||
            repaired.actionful <= 0)
        {
            stats.no_gain += 1;
            continue;
        }

        for (const LocalClusterAgent& cluster_agent : cluster)
        {
            const State& state = simulated_states[cluster_agent.agent_id];
            reserved_locations.erase(state.location);
            occupant_by_location.erase(state.location);
        }
        for (const LocalClusterAgent& cluster_agent : cluster)
        {
            const auto option_it = solution.find(cluster_agent.agent_id);
            if (option_it == solution.end())
                continue;
            const LocalActionOption& option = option_it->second;
            const State& state = simulated_states[cluster_agent.agent_id];
            plan.actions[cluster_agent.agent_id][step] = option.action;
            next_states[cluster_agent.agent_id] = option.next_state;
            action_assigned[cluster_agent.agent_id] = 1;
            reserved_locations.insert(option.next_state.location);
            occupant_by_location[option.next_state.location] =
                cluster_agent.agent_id;
            if (option.next_state.location != state.location)
            {
                accepted_edges.emplace(
                    state.location,
                    option.next_state.location);
            }
            if (option.action != Action::W)
            {
                stats.actionful_gain += 1;
                if (option.action == Action::FW)
                    stats.forward_actions += 1;
            }
            stats.applied_agents += 1;
        }
        stats.accepted_forward_gain +=
            repaired.accepted_forward - baseline.accepted_forward;
        stats.applied_clusters += 1;
    }

    if (iron_bounded_owner_group_rhpp_stdout_enabled() &&
        (observed % 100) == 0)
    {
        std::cout << "[LORR_IRON_BOUNDED_OWNER_GROUP_RHPP]"
                  << " timestep=" << observed
                  << " step=" << step
                  << " candidates=" << stats.candidates
                  << " blocked=" << stats.blocked_candidates
                  << " attempts=" << stats.attempted_clusters
                  << " applied_clusters=" << stats.applied_clusters
                  << " applied_agents=" << stats.applied_agents
                  << " accepted_gain=" << stats.accepted_forward_gain
                  << " actionful_gain=" << stats.actionful_gain
                  << " solver_failures=" << stats.solver_failures
                  << " no_gain=" << stats.no_gain
                  << std::endl;
    }
    return stats;
}

bool iron_final_leg_flow_diagnostics_enabled()
{
    return huge_instance_iron_harvest_profile_active() &&
           env_flag_enabled(
               "LORR_IRON_PLANNER_FINAL_LEG_FLOW_DIAGNOSTICS_ENABLE",
               false);
}

IronFinalLegFlowDiagnostics make_iron_final_leg_flow_diagnostics()
{
    IronFinalLegFlowDiagnostics diagnostics;
    diagnostics.enabled = iron_final_leg_flow_diagnostics_enabled();
    return diagnostics;
}

int iron_final_leg_flow_bucket_index(int distance_to_next)
{
    if (distance_to_next <= 32)
        return 0;
    if (distance_to_next <= 128)
        return 1;
    if (distance_to_next <= 512)
        return 2;
    return 3;
}

const char* iron_final_leg_flow_bucket_name(int bucket)
{
    switch (bucket)
    {
    case 0:
        return "le32";
    case 1:
        return "le128";
    case 2:
        return "le512";
    default:
        return "gt512";
    }
}

void record_iron_final_leg_flow_selected(
    IronFinalLegFlowDiagnostics& diagnostics,
    const LargeInstanceTaskFrontierInfo& info,
    bool used_batched_guided_step,
    bool used_opened_wait_guided_step)
{
    if (!diagnostics.enabled || !info.assigned || !info.final_leg)
        return;
    IronFinalLegFlowBucket& bucket =
        diagnostics.buckets[iron_final_leg_flow_bucket_index(
            info.distance_to_next)];
    bucket.selected += 1;
    bucket.distance_sum += std::max(0, info.distance_to_next);
    if (used_batched_guided_step)
        bucket.guided_batch += 1;
    if (used_opened_wait_guided_step)
        bucket.guided_opened_wait += 1;
    if (info.opened_wait_priority)
        bucket.opened_wait += 1;
}

void record_iron_final_leg_flow_action(
    IronFinalLegFlowDiagnostics& diagnostics,
    const LargeInstanceTaskFrontierInfo& info,
    Action action,
    bool blocked_forward)
{
    if (!diagnostics.enabled || !info.assigned || !info.final_leg)
        return;
    IronFinalLegFlowBucket& bucket =
        diagnostics.buckets[iron_final_leg_flow_bucket_index(
            info.distance_to_next)];
    if (action != Action::W)
        bucket.actionful += 1;
    if (action == Action::FW)
        bucket.forward += 1;
    else if (action == Action::CR || action == Action::CCR)
        bucket.turn += 1;
    else if (action == Action::W)
        bucket.wait += 1;
    if (blocked_forward)
        bucket.blocked_forward += 1;
}

void emit_iron_final_leg_flow_diagnostics_if_due(
    const SharedEnvironment& env,
    const IronFinalLegFlowDiagnostics& diagnostics,
    int horizon,
    int total_selected,
    int total_forward,
    int total_blocked_forward)
{
    if (!diagnostics.enabled)
        return;

    int emit_every = 100;
    env_override_int(
        "LORR_IRON_PLANNER_FINAL_LEG_FLOW_DIAGNOSTICS_INTERVAL",
        emit_every);
    emit_every = std::max(1, std::min(10000, emit_every));
    if (current_planner_cycle_value % emit_every != 0)
        return;

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    std::cout << "[LORR_IRON_FINAL_LEG_FLOW]"
              << " timestep=" << observed_timestep
              << " planner_cycle=" << current_planner_cycle_value
              << " horizon=" << horizon
              << " selected=" << total_selected
              << " forward=" << total_forward
              << " blocked_forward=" << total_blocked_forward;
    for (int bucket_index = 0; bucket_index < 4; ++bucket_index)
    {
        const IronFinalLegFlowBucket& bucket =
            diagnostics.buckets[bucket_index];
        const char* name = iron_final_leg_flow_bucket_name(bucket_index);
        std::cout << ' ' << name << "_selected=" << bucket.selected
                  << ' ' << name << "_actionful=" << bucket.actionful
                  << ' ' << name << "_forward=" << bucket.forward
                  << ' ' << name << "_turn=" << bucket.turn
                  << ' ' << name << "_wait=" << bucket.wait
                  << ' ' << name
                  << "_blocked_forward=" << bucket.blocked_forward
                  << ' ' << name
                  << "_guided_batch=" << bucket.guided_batch
                  << ' ' << name
                  << "_guided_opened_wait=" << bucket.guided_opened_wait
                  << ' ' << name << "_opened_wait=" << bucket.opened_wait
                  << ' ' << name
                  << "_distance_sum=" << bucket.distance_sum;
    }
    std::cout << std::endl;
}

bool iron_bounded_route_commitment_diagnostics_enabled()
{
    return huge_instance_iron_harvest_profile_active() &&
           env_flag_enabled(
               "LORR_IRON_BOUNDED_ROUTE_COMMITMENT_DIAGNOSTICS_ENABLE",
               false);
}

IronBoundedRouteCommitmentDiagnostics
make_iron_bounded_route_commitment_diagnostics(const SharedEnvironment& env)
{
    IronBoundedRouteCommitmentDiagnostics diagnostics;
    diagnostics.enabled = iron_bounded_route_commitment_diagnostics_enabled();
    diagnostics.observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    if (!diagnostics.enabled)
        return diagnostics;

    diagnostics.call_task_id_by_agent.assign(env.num_of_agents, -1);
    diagnostics.call_task_index_by_agent.assign(env.num_of_agents, -1);
    diagnostics.call_goal_by_agent.assign(env.num_of_agents, -1);
    diagnostics.call_step_by_agent.assign(env.num_of_agents, -1);

    IronBoundedRouteCommitmentMemory& memory =
        iron_bounded_route_commitment_memories[&env];
    if (static_cast<int>(memory.last_task_id_by_agent.size()) !=
        env.num_of_agents)
    {
        memory.last_task_id_by_agent.assign(env.num_of_agents, -1);
        memory.last_task_index_by_agent.assign(env.num_of_agents, -1);
        memory.last_goal_by_agent.assign(env.num_of_agents, -1);
        memory.last_timestep_by_agent.assign(env.num_of_agents, -1);
        memory.last_planner_cycle_by_agent.assign(env.num_of_agents, -1);
    }
    return diagnostics;
}

void record_iron_bounded_route_commitment(
    const SharedEnvironment& env,
    IronBoundedRouteCommitmentDiagnostics& diagnostics,
    int step,
    const PlannerFrontierCandidate& candidate,
    const LargeInstanceTaskFrontierInfo& info,
    const State& prev_state,
    Action action,
    bool has_intended_location,
    int intended_location,
    const std::set<int>& reserved_locations,
    const std::set<std::pair<int, int>>& accepted_edges,
    const std::unordered_map<int, int>& occupant_by_location)
{
    if (!diagnostics.enabled || !info.assigned || !info.final_leg)
        return;
    const int agent_id = candidate.agent_id;
    if (agent_id < 0 || agent_id >= env.num_of_agents)
        return;

    diagnostics.selected += 1;
    diagnostics.distance_sum += std::max(0, info.distance_to_next);
    if (action != Action::W)
        diagnostics.actionful += 1;
    if (action == Action::FW)
        diagnostics.forward += 1;
    else if (action == Action::CR || action == Action::CCR)
        diagnostics.turn += 1;
    else if (action == Action::W)
        diagnostics.wait += 1;
    if (info.opened_wait_priority)
        diagnostics.opened_wait += 1;

    const bool same_call_continuation =
        diagnostics.call_step_by_agent[agent_id] == step - 1 &&
        diagnostics.call_task_id_by_agent[agent_id] == info.task_id &&
        diagnostics.call_task_index_by_agent[agent_id] == info.next_index &&
        diagnostics.call_goal_by_agent[agent_id] == info.next_location;
    if (same_call_continuation)
    {
        diagnostics.same_call_continuation += 1;
        if (action == Action::W)
            diagnostics.wait_after_same_call_continuation += 1;
    }

    IronBoundedRouteCommitmentMemory& memory =
        iron_bounded_route_commitment_memories[&env];
    if (step == 0)
    {
        const bool has_previous =
            memory.last_planner_cycle_by_agent[agent_id] ==
            current_planner_cycle_value - 1;
        if (has_previous)
        {
            const bool same_route =
                memory.last_task_id_by_agent[agent_id] == info.task_id &&
                memory.last_task_index_by_agent[agent_id] == info.next_index &&
                memory.last_goal_by_agent[agent_id] == info.next_location;
            if (same_route)
            {
                diagnostics.cross_call_continuation += 1;
                if (action == Action::W)
                    diagnostics.wait_after_cross_call_continuation += 1;
            }
            else
            {
                diagnostics.cross_call_task_changed += 1;
            }
        }
    }

    if (action == Action::W)
    {
        bool has_progress_target =
            has_intended_location && intended_location >= 0 &&
            intended_location != prev_state.location;
        if (!has_progress_target)
        {
            const LargeInstancePreferredStep greedy_step =
                choose_large_instance_greedy_step(
                    prev_state,
                    info.next_location,
                    env);
            has_progress_target =
                greedy_step.has_target &&
                greedy_step.target_location >= 0 &&
                greedy_step.target_location != prev_state.location &&
                greedy_step.action != Action::W;
            if (has_progress_target)
                intended_location = greedy_step.target_location;
        }

        if (has_progress_target)
        {
            const auto reverse_edge =
                std::make_pair(intended_location, prev_state.location);
            const bool reserved =
                reserved_locations.find(intended_location) !=
                reserved_locations.end();
            const bool occupied =
                occupant_by_location.find(intended_location) !=
                occupant_by_location.end();
            const bool reverse_blocked =
                accepted_edges.find(reverse_edge) != accepted_edges.end();
            if (!reserved && !occupied && !reverse_blocked)
                diagnostics.wait_with_progress_target_free += 1;
            if (reserved)
                diagnostics.wait_with_progress_target_reserved += 1;
            if (occupied)
                diagnostics.wait_with_progress_target_occupied += 1;
            if (reverse_blocked)
                diagnostics.wait_with_progress_reverse_edge += 1;
        }
        else
        {
            diagnostics.wait_without_progress_target += 1;
        }
    }

    diagnostics.call_task_id_by_agent[agent_id] = info.task_id;
    diagnostics.call_task_index_by_agent[agent_id] = info.next_index;
    diagnostics.call_goal_by_agent[agent_id] = info.next_location;
    diagnostics.call_step_by_agent[agent_id] = step;

    memory.last_task_id_by_agent[agent_id] = info.task_id;
    memory.last_task_index_by_agent[agent_id] = info.next_index;
    memory.last_goal_by_agent[agent_id] = info.next_location;
    memory.last_timestep_by_agent[agent_id] = diagnostics.observed_timestep;
    memory.last_planner_cycle_by_agent[agent_id] = current_planner_cycle_value;
}

void emit_iron_bounded_route_commitment_diagnostics_if_due(
    const SharedEnvironment& env,
    const IronBoundedRouteCommitmentDiagnostics& diagnostics,
    int horizon,
    int total_selected,
    int total_forward,
    int total_blocked_forward)
{
    if (!diagnostics.enabled)
        return;

    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_selected",
        diagnostics.selected);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_actionful",
        diagnostics.actionful);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_forward",
        diagnostics.forward);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_turn",
        diagnostics.turn);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_wait",
        diagnostics.wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_same_call_continuation",
        diagnostics.same_call_continuation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_cross_call_continuation",
        diagnostics.cross_call_continuation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_cross_call_task_changed",
        diagnostics.cross_call_task_changed);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_wait_after_same_call",
        diagnostics.wait_after_same_call_continuation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_wait_after_cross_call",
        diagnostics.wait_after_cross_call_continuation);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_wait_progress_free",
        diagnostics.wait_with_progress_target_free);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_wait_progress_reserved",
        diagnostics.wait_with_progress_target_reserved);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_wait_progress_occupied",
        diagnostics.wait_with_progress_target_occupied);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_wait_progress_reverse_edge",
        diagnostics.wait_with_progress_reverse_edge);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_wait_no_progress",
        diagnostics.wait_without_progress_target);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_opened_wait",
        diagnostics.opened_wait);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_route_commit_distance_sum",
        diagnostics.distance_sum);

    int emit_every = 100;
    env_override_int(
        "LORR_IRON_BOUNDED_ROUTE_COMMITMENT_DIAGNOSTICS_INTERVAL",
        emit_every);
    emit_every = std::max(1, std::min(10000, emit_every));
    if (current_planner_cycle_value % emit_every != 0)
        return;

    std::cout << "[LORR_IRON_BOUNDED_ROUTE_COMMIT]"
              << " timestep=" << diagnostics.observed_timestep
              << " planner_cycle=" << current_planner_cycle_value
              << " horizon=" << horizon
              << " total_selected=" << total_selected
              << " total_forward=" << total_forward
              << " total_blocked_forward=" << total_blocked_forward
              << " selected=" << diagnostics.selected
              << " actionful=" << diagnostics.actionful
              << " forward=" << diagnostics.forward
              << " turn=" << diagnostics.turn
              << " wait=" << diagnostics.wait
              << " same_call_cont=" << diagnostics.same_call_continuation
              << " cross_call_cont=" << diagnostics.cross_call_continuation
              << " cross_call_changed=" << diagnostics.cross_call_task_changed
              << " wait_same_call="
              << diagnostics.wait_after_same_call_continuation
              << " wait_cross_call="
              << diagnostics.wait_after_cross_call_continuation
              << " wait_progress_free="
              << diagnostics.wait_with_progress_target_free
              << " wait_progress_reserved="
              << diagnostics.wait_with_progress_target_reserved
              << " wait_progress_occupied="
              << diagnostics.wait_with_progress_target_occupied
              << " wait_progress_reverse="
              << diagnostics.wait_with_progress_reverse_edge
              << " wait_no_progress="
              << diagnostics.wait_without_progress_target
              << " opened_wait=" << diagnostics.opened_wait
              << " distance_sum=" << diagnostics.distance_sum
              << std::endl;
}

struct IronBlockedHotspotDiagnostics
{
    bool enabled = false;
    int bin_size = 64;
    int bin_rows = 0;
    int bin_cols = 0;
    int total = 0;
    int unresolved = 0;
    int resolved = 0;
    int not_moved = 0;
    int reserved = 0;
    int reverse_edge = 0;
    int occupied = 0;
    int blocker_action_assigned = 0;
    int blocker_unassigned = 0;
    int final_leg = 0;
    int opened_wait = 0;
    int close_to_next = 0;
    int distance_le8 = 0;
    int distance_le32 = 0;
    int distance_gt32 = 0;
    int step0 = 0;
    int later_step = 0;
    std::vector<int> target_bins;
    std::vector<int> requester_bins;
};

bool iron_blocked_hotspot_diagnostics_enabled()
{
    return huge_instance_iron_harvest_profile_active() &&
           env_flag_enabled(
               "LORR_IRON_PLANNER_BLOCKED_HOTSPOT_DIAGNOSTICS_ENABLE",
               false);
}

IronBlockedHotspotDiagnostics make_iron_blocked_hotspot_diagnostics(
    const SharedEnvironment& env)
{
    IronBlockedHotspotDiagnostics diagnostics;
    diagnostics.enabled = iron_blocked_hotspot_diagnostics_enabled();
    if (!diagnostics.enabled)
        return diagnostics;

    env_override_int(
        "LORR_IRON_PLANNER_BLOCKED_HOTSPOT_BIN_SIZE",
        diagnostics.bin_size);
    diagnostics.bin_size = std::max(1, std::min(512, diagnostics.bin_size));
    diagnostics.bin_rows =
        std::max(1, (env.rows + diagnostics.bin_size - 1) / diagnostics.bin_size);
    diagnostics.bin_cols =
        std::max(1, (env.cols + diagnostics.bin_size - 1) / diagnostics.bin_size);
    const int bin_count = std::max(1, diagnostics.bin_rows * diagnostics.bin_cols);
    diagnostics.target_bins.assign(bin_count, 0);
    diagnostics.requester_bins.assign(bin_count, 0);
    return diagnostics;
}

int iron_blocked_hotspot_bin_index(
    const SharedEnvironment& env,
    const IronBlockedHotspotDiagnostics& diagnostics,
    int location)
{
    if (!diagnostics.enabled || location < 0 || env.cols <= 0)
        return -1;
    const int row = location / env.cols;
    const int col = location % env.cols;
    if (row < 0 || col < 0 || row >= env.rows || col >= env.cols)
        return -1;
    const int bin_row =
        std::min(diagnostics.bin_rows - 1, row / diagnostics.bin_size);
    const int bin_col =
        std::min(diagnostics.bin_cols - 1, col / diagnostics.bin_size);
    return bin_row * diagnostics.bin_cols + bin_col;
}

std::pair<int, int> iron_blocked_hotspot_top_bin(const std::vector<int>& bins)
{
    int best_index = -1;
    int best_count = 0;
    for (int index = 0; index < static_cast<int>(bins.size()); ++index)
    {
        if (bins[index] > best_count)
        {
            best_count = bins[index];
            best_index = index;
        }
    }
    return {best_index, best_count};
}

void record_iron_blocked_hotspot(
    const SharedEnvironment& env,
    IronBlockedHotspotDiagnostics& diagnostics,
    int step,
    int requester_location,
    int target_location,
    bool final_blocked,
    bool initial_not_moved,
    bool initial_reserved,
    bool initial_reverse_edge,
    bool initial_occupied,
    bool blocker_action_assigned,
    const LargeInstanceTaskFrontierInfo& requester_info)
{
    if (!diagnostics.enabled)
        return;

    diagnostics.total += 1;
    if (final_blocked)
        diagnostics.unresolved += 1;
    else
        diagnostics.resolved += 1;
    if (initial_not_moved)
        diagnostics.not_moved += 1;
    if (initial_reserved)
        diagnostics.reserved += 1;
    if (initial_reverse_edge)
        diagnostics.reverse_edge += 1;
    if (initial_occupied)
        diagnostics.occupied += 1;
    if (initial_occupied && blocker_action_assigned)
        diagnostics.blocker_action_assigned += 1;
    else if (initial_occupied)
        diagnostics.blocker_unassigned += 1;
    if (requester_info.final_leg)
        diagnostics.final_leg += 1;
    if (requester_info.opened_wait_priority)
        diagnostics.opened_wait += 1;
    if (requester_info.close_to_next)
        diagnostics.close_to_next += 1;
    if (requester_info.distance_to_next <= 8)
        diagnostics.distance_le8 += 1;
    else if (requester_info.distance_to_next <= 32)
        diagnostics.distance_le32 += 1;
    else
        diagnostics.distance_gt32 += 1;
    if (step == 0)
        diagnostics.step0 += 1;
    else
        diagnostics.later_step += 1;

    const int target_bin =
        iron_blocked_hotspot_bin_index(env, diagnostics, target_location);
    if (target_bin >= 0 &&
        target_bin < static_cast<int>(diagnostics.target_bins.size()))
    {
        diagnostics.target_bins[target_bin] += 1;
    }
    const int requester_bin =
        iron_blocked_hotspot_bin_index(env, diagnostics, requester_location);
    if (requester_bin >= 0 &&
        requester_bin < static_cast<int>(diagnostics.requester_bins.size()))
    {
        diagnostics.requester_bins[requester_bin] += 1;
    }
}

void emit_iron_blocked_hotspot_diagnostics_if_due(
    const SharedEnvironment& env,
    const IronBlockedHotspotDiagnostics& diagnostics,
    int horizon,
    int total_selected,
    int total_forward,
    int total_blocked_forward)
{
    if (!diagnostics.enabled)
        return;

    int emit_every = 100;
    env_override_int(
        "LORR_IRON_PLANNER_BLOCKED_HOTSPOT_EMIT_EVERY",
        emit_every);
    emit_every = std::max(1, std::min(10000, emit_every));
    if (current_planner_cycle_value % emit_every != 0 && diagnostics.total == 0)
        return;
    if (current_planner_cycle_value % emit_every != 0)
        return;

    const auto top_target = iron_blocked_hotspot_top_bin(diagnostics.target_bins);
    const auto top_requester =
        iron_blocked_hotspot_top_bin(diagnostics.requester_bins);
    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    std::cout << "[LORR_IRON_BLOCKED_HOTSPOT]"
              << " timestep=" << observed_timestep
              << " planner_cycle=" << current_planner_cycle_value
              << " horizon=" << horizon
              << " selected=" << total_selected
              << " forward=" << total_forward
              << " blocked_forward=" << total_blocked_forward
              << " initial_blocked=" << diagnostics.total
              << " unresolved=" << diagnostics.unresolved
              << " resolved_by_repair=" << diagnostics.resolved
              << " not_moved=" << diagnostics.not_moved
              << " reserved=" << diagnostics.reserved
              << " reverse_edge=" << diagnostics.reverse_edge
              << " occupied=" << diagnostics.occupied
              << " blocker_action_assigned="
              << diagnostics.blocker_action_assigned
              << " blocker_unassigned=" << diagnostics.blocker_unassigned
              << " final_leg=" << diagnostics.final_leg
              << " opened_wait=" << diagnostics.opened_wait
              << " close_to_next=" << diagnostics.close_to_next
              << " distance_le8=" << diagnostics.distance_le8
              << " distance_le32=" << diagnostics.distance_le32
              << " distance_gt32=" << diagnostics.distance_gt32
              << " step0=" << diagnostics.step0
              << " later_step=" << diagnostics.later_step
              << " bin_size=" << diagnostics.bin_size
              << " bin_rows=" << diagnostics.bin_rows
              << " bin_cols=" << diagnostics.bin_cols
              << " top_target_bin=" << top_target.first
              << " top_target_count=" << top_target.second
              << " top_requester_bin=" << top_requester.first
              << " top_requester_count=" << top_requester.second
              << std::endl;
}

std::vector<char> final_leg_repair_stalled_agents(
    const SharedEnvironment& env,
    int min_stalled_calls,
    int min_distance)
{
    const int agent_count =
        std::min(
            static_cast<int>(env.curr_task_schedule.size()),
            static_cast<int>(env.curr_states.size()));
    HugeFinalLegRepairStallState& state =
        huge_final_leg_repair_stall_states[&env];
    if (static_cast<int>(state.last_task_id_by_agent.size()) != agent_count)
    {
        state.last_task_id_by_agent.assign(agent_count, -1);
        state.last_task_index_by_agent.assign(agent_count, -1);
        state.last_distance_by_agent.assign(agent_count, -1);
        state.stalled_calls_by_agent.assign(agent_count, 0);
    }

    std::vector<char> stalled(agent_count, 0);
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
        const bool final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc < static_cast<int>(task.locations.size()) &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!final_leg)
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
        const bool same_frontier =
            state.last_task_id_by_agent[agent_id] == task_id &&
            state.last_task_index_by_agent[agent_id] == task.idx_next_loc &&
            state.last_distance_by_agent[agent_id] >= 0;
        if (same_frontier && distance >= state.last_distance_by_agent[agent_id])
            state.stalled_calls_by_agent[agent_id] += 1;
        else
            state.stalled_calls_by_agent[agent_id] = 0;

        if (state.stalled_calls_by_agent[agent_id] >= min_stalled_calls &&
            distance >= min_distance)
        {
            stalled[agent_id] = 1;
        }

        state.last_task_id_by_agent[agent_id] = task_id;
        state.last_task_index_by_agent[agent_id] = task.idx_next_loc;
        state.last_distance_by_agent[agent_id] = distance;
    }
    return stalled;
}

void emit_large_instance_bounded_frontier_trace(
    const SharedEnvironment& env,
    int step,
    const std::vector<PlannerFrontierCandidate>& frontier,
    const std::vector<int>& unique_goals,
    const std::vector<char>& opened_wait_priority_agent,
    const std::vector<char>& opened_wait_guided_follow_agent,
    int active_cap,
    int guided_goal_cap,
    int opened_wait_guided_budget,
    int opened_wait_guided_deadend_budget,
    int opened_wait_guided_blocked_retry_budget,
    bool task_frontier_continuation_enabled,
    int task_frontier_simulated_advances)
{
    if (!huge_instance_bounded_frontier_trace_matches(env, step))
        return;

    std::uint64_t frontier_hash = 1469598103934665603ULL;
    int opened_wait_priority_count = 0;
    int opened_wait_follow_count = 0;
    int task_frontier_handoff_count = 0;
    for (const PlannerFrontierCandidate& candidate : frontier)
    {
        mix_large_instance_trace_value(frontier_hash, candidate.agent_id);
        mix_large_instance_trace_value(frontier_hash, candidate.agent_location);
        mix_large_instance_trace_value(frontier_hash, candidate.goal_location);
        mix_large_instance_trace_value(frontier_hash, candidate.goal_index);
        mix_large_instance_trace_value(
            frontier_hash, candidate.task_frontier_handoff ? 1 : 0);
        if (candidate.agent_id >= 0 &&
            candidate.agent_id <
                static_cast<int>(opened_wait_priority_agent.size()) &&
            opened_wait_priority_agent[candidate.agent_id])
        {
            opened_wait_priority_count += 1;
            mix_large_instance_trace_value(frontier_hash, 17);
        }
        if (candidate.agent_id >= 0 &&
            candidate.agent_id <
                static_cast<int>(opened_wait_guided_follow_agent.size()) &&
            opened_wait_guided_follow_agent[candidate.agent_id])
        {
            opened_wait_follow_count += 1;
            mix_large_instance_trace_value(frontier_hash, 31);
        }
        if (candidate.task_frontier_handoff)
            task_frontier_handoff_count += 1;
    }

    std::uint64_t goal_hash = 1469598103934665603ULL;
    for (int goal_location : unique_goals)
        mix_large_instance_trace_value(goal_hash, goal_location);

    int head_cap = 12;
    env_override_int("LORR_HUGE_BOUNDED_FRONTIER_TRACE_HEAD_CAP", head_cap);
    head_cap = std::max(0, std::min(512, head_cap));
    std::ostringstream head;
    const int head_count =
        std::min(head_cap, static_cast<int>(frontier.size()));
    for (int i = 0; i < head_count; ++i)
    {
        const PlannerFrontierCandidate& candidate = frontier[i];
        if (i > 0)
            head << ",";
        head << candidate.agent_id << ":" << candidate.agent_location << ">"
             << candidate.goal_location << "#" << candidate.goal_index;
        if (candidate.task_frontier_handoff)
            head << ":handoff";
        if (candidate.agent_id >= 0 &&
            candidate.agent_id <
                static_cast<int>(opened_wait_priority_agent.size()) &&
            opened_wait_priority_agent[candidate.agent_id])
        {
            head << ":opened";
        }
        if (candidate.agent_id >= 0 &&
            candidate.agent_id <
                static_cast<int>(opened_wait_guided_follow_agent.size()) &&
            opened_wait_guided_follow_agent[candidate.agent_id])
        {
            head << ":follow";
        }
    }

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    std::cout << "[LORR_HUGE_BOUNDED_FRONTIER_TRACE]"
              << " timestep=" << observed_timestep
              << " planner_cycle=" << current_planner_cycle_value
              << " step=" << step
              << " frontier=" << frontier.size()
              << " active_cap=" << active_cap
              << " unique_goals=" << unique_goals.size()
              << " guided_goal_cap=" << guided_goal_cap
              << " opened_wait_priority=" << opened_wait_priority_count
              << " opened_wait_follow=" << opened_wait_follow_count
              << " task_frontier_handoff=" << task_frontier_handoff_count
              << " continuation=" << (task_frontier_continuation_enabled ? 1 : 0)
              << " simulated_advances=" << task_frontier_simulated_advances
              << " guided_budget=" << opened_wait_guided_budget
              << " deadend_budget=" << opened_wait_guided_deadend_budget
              << " blocked_retry_budget="
              << opened_wait_guided_blocked_retry_budget
              << " frontier_hash=" << frontier_hash
              << " goal_hash=" << goal_hash
              << " head=" << head.str()
              << std::endl;
}

void emit_large_instance_bounded_step_trace(
    const SharedEnvironment& env,
    int step,
    const std::vector<State>& simulated_states,
    const std::vector<std::vector<Action>>& actions,
    const std::vector<char>& action_assigned,
    int total_actionful,
    int total_forward,
    int total_blocked_forward)
{
    if (!huge_instance_bounded_frontier_trace_matches(env, step))
        return;

    std::uint64_t state_hash = 1469598103934665603ULL;
    for (int agent_id = 0; agent_id < static_cast<int>(simulated_states.size());
         ++agent_id)
    {
        const State& state = simulated_states[agent_id];
        mix_large_instance_trace_value(state_hash, agent_id);
        mix_large_instance_trace_value(state_hash, state.location);
        mix_large_instance_trace_value(state_hash, state.orientation);
        mix_large_instance_trace_value(
            state_hash, state.delay.inDelay ? 1 : 0);
    }

    std::uint64_t action_hash = 1469598103934665603ULL;
    int assigned = 0;
    int fw = 0;
    int cr = 0;
    int ccr = 0;
    int wait = 0;
    const int agent_count = static_cast<int>(actions.size());
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const Action action =
            step >= 0 && step < static_cast<int>(actions[agent_id].size())
                ? actions[agent_id][step]
                : Action::W;
        mix_large_instance_trace_value(action_hash, agent_id);
        mix_large_instance_trace_value(
            action_hash, large_instance_action_trace_value(action));
        if (agent_id < static_cast<int>(action_assigned.size()) &&
            action_assigned[agent_id])
        {
            assigned += 1;
        }
        if (action == Action::FW)
            fw += 1;
        else if (action == Action::CR)
            cr += 1;
        else if (action == Action::CCR)
            ccr += 1;
        else
            wait += 1;
    }

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    std::cout << "[LORR_HUGE_BOUNDED_STEP_TRACE]"
              << " timestep=" << observed_timestep
              << " planner_cycle=" << current_planner_cycle_value
              << " step=" << step
              << " assigned=" << assigned
              << " fw=" << fw
              << " cr=" << cr
              << " ccr=" << ccr
              << " wait=" << wait
              << " total_actionful=" << total_actionful
              << " total_forward=" << total_forward
              << " total_blocked_forward=" << total_blocked_forward
              << " action_hash=" << action_hash
              << " state_hash=" << state_hash
              << std::endl;
}

void emit_large_instance_bounded_plan_trace(
    const SharedEnvironment& env,
    const std::vector<std::vector<Action>>& actions,
    int total_selected,
    int total_actionful,
    int total_forward,
    int total_blocked_forward,
    bool quality_rejected)
{
    if (!huge_instance_bounded_frontier_trace_matches(env, -1))
        return;

    std::uint64_t plan_hash = 1469598103934665603ULL;
    std::vector<std::uint64_t> step_hashes;
    const int agent_count = static_cast<int>(actions.size());
    const int horizon =
        actions.empty() ? 0 : static_cast<int>(actions.front().size());
    step_hashes.assign(horizon, 1469598103934665603ULL);
    int nonwait = 0;
    int fw = 0;
    int cr = 0;
    int ccr = 0;
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        mix_large_instance_trace_value(plan_hash, agent_id);
        mix_large_instance_trace_value(
            plan_hash, static_cast<int>(actions[agent_id].size()));
        for (int step = 0; step < static_cast<int>(actions[agent_id].size());
             ++step)
        {
            const Action action = actions[agent_id][step];
            const int action_value = large_instance_action_trace_value(action);
            mix_large_instance_trace_value(plan_hash, step);
            mix_large_instance_trace_value(plan_hash, action_value);
            if (step < static_cast<int>(step_hashes.size()))
            {
                mix_large_instance_trace_value(step_hashes[step], agent_id);
                mix_large_instance_trace_value(step_hashes[step], action_value);
            }
            if (action != Action::W && action != Action::NA)
                nonwait += 1;
            if (action == Action::FW)
                fw += 1;
            else if (action == Action::CR)
                cr += 1;
            else if (action == Action::CCR)
                ccr += 1;
        }
    }

    std::ostringstream step_hashes_text;
    for (int step = 0; step < static_cast<int>(step_hashes.size()); ++step)
    {
        if (step > 0)
            step_hashes_text << ",";
        step_hashes_text << step << ":" << step_hashes[step];
    }

    const int observed_timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    std::cout << "[LORR_HUGE_BOUNDED_PLAN_TRACE]"
              << " timestep=" << observed_timestep
              << " planner_cycle=" << current_planner_cycle_value
              << " horizon=" << horizon
              << " agents=" << agent_count
              << " selected=" << total_selected
              << " total_actionful=" << total_actionful
              << " total_forward=" << total_forward
              << " total_blocked_forward=" << total_blocked_forward
              << " nonwait=" << nonwait
              << " fw=" << fw
              << " cr=" << cr
              << " ccr=" << ccr
              << " quality_rejected=" << (quality_rejected ? 1 : 0)
              << " plan_hash=" << plan_hash
              << " step_hashes=" << step_hashes_text.str()
              << std::endl;
}

bool try_plan_huge_instance_bounded(
    SharedEnvironment& env,
    int min_plan_steps,
    Plan& plan)
{
    last_huge_instance_bounded_quality_rejected = false;
    if (!huge_instance_bounded_planner_enabled())
        return false;

    active_huge_instance_profile = select_huge_instance_profile(env);
    if (active_huge_instance_profile == HugeInstanceProfile::iron_harvest)
    {
        LORR_PROFILE_COUNT("combined.planner.huge_instance_profile_iron_harvest");
        external_planner_diagnostics_accumulator
            .huge_bounded_profile_iron_harvest_invocations += 1;
    }
    else
    {
        LORR_PROFILE_COUNT("combined.planner.huge_instance_profile_generic");
        external_planner_diagnostics_accumulator
            .huge_bounded_profile_generic_invocations += 1;
    }
    const HugeInstancePhasePolicy huge_phase_policy =
        select_huge_instance_phase_policy(env);
    if (huge_phase_policy.kind ==
        HugeInstancePhasePolicyKind::warehouse_early_bounded)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.huge_instance_phase_policy_warehouse_early_bounded");
    }
    else if (huge_phase_policy.kind == HugeInstancePhasePolicyKind::iron_harvest)
    {
        LORR_PROFILE_COUNT(
            "combined.planner.huge_instance_phase_policy_iron_harvest");
    }
    else
    {
        LORR_PROFILE_COUNT("combined.planner.huge_instance_phase_policy_generic");
    }

    update_large_instance_task_progress_observer(env);
    refresh_large_instance_yield_conversion_probes(env);
    refresh_large_instance_requester_corridors(env);
    refresh_large_instance_opened_wait_guided_follows(env);
    const LargeInstanceOpenedFrontierWaitSummary opened_wait_summary =
        refresh_large_instance_opened_frontier_waits(env);
    const int planner_trace_agent_id = large_instance_planner_trace_agent();
    if (planner_trace_agent_id >= 0 &&
        planner_trace_agent_id < static_cast<int>(env.curr_states.size()))
    {
        emit_large_instance_planner_agent_trace(
            env,
            planner_trace_agent_id,
            "after_refresh",
            -1,
            -1,
            &env.curr_states[planner_trace_agent_id]);
    }

    std::vector<PlannerFrontierCandidate> initial_frontier =
        collect_active_frontier(env);
    if (initial_frontier.empty())
        return false;

    LORR_PROFILE_SCOPE("combined.planner.huge_instance_bounded_plan");
    const int active_cap = huge_instance_planner_active_cap(env);
    const int horizon = std::max(
        1,
        std::min(std::max(1, min_plan_steps), huge_instance_planner_horizon_cap()));
    const int guided_goal_cap = huge_instance_planner_guided_goal_cap();
    const int blocker_chain_depth = huge_instance_blocker_chain_depth();
    const bool allow_active_blocker_yield =
        huge_instance_active_blocker_yield_enabled();

    plan.actions.assign(
        env.num_of_agents,
        std::vector<Action>(horizon, Action::W));

    std::vector<State> simulated_states = env.curr_states;
    LargeInstanceLocalReservationTargets local_reservation_targets(horizon);
    int total_selected = 0;
    int total_actionful = 0;
    int total_forward = 0;
    int total_blocked_forward = 0;
    IronBlockedHotspotDiagnostics iron_blocked_hotspot_diagnostics =
        make_iron_blocked_hotspot_diagnostics(env);
    IronFinalLegFlowDiagnostics iron_final_leg_flow_diagnostics =
        make_iron_final_leg_flow_diagnostics();
    IronBoundedRouteCommitmentDiagnostics iron_route_commitment_diagnostics =
        make_iron_bounded_route_commitment_diagnostics(env);
    IronCompletionYieldSelectStats iron_completion_yield_select_stats;
    IronExecutableFrontierSelectStats iron_executable_frontier_select_stats;
    IronExecutableCommitOrderStats iron_executable_commit_order_stats;
    IronBoundedOwnerGroupRhppStats iron_owner_group_rhpp_total_stats;
    LargeInstanceYieldStats total_yield_stats;
    int task_frontier_simulated_advances = 0;
    int task_frontier_continuation_actions = 0;
    int task_frontier_two_leg_first_at_next_selected = 0;
    int task_frontier_two_leg_first_at_next_actionful = 0;
    int task_frontier_two_leg_first_at_next_forward = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_selected = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_actionful = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_forward = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_selected = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_actionful = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_forward = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_selected = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_actionful = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_forward = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_selected =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_actionful =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_forward =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_selected =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_actionful =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_forward =
        0;
    int task_frontier_two_leg_first_at_next_wait = 0;
    int task_frontier_two_leg_first_at_next_turn_cr = 0;
    int task_frontier_two_leg_first_at_next_turn_ccr = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_wait = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_turn_cr = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_turn_ccr = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_wait = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_cr = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_ccr = 0;
    int task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_attempts =
        0;
    int task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_applied =
        0;
    int task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected =
        0;
    int task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance =
        0;
    int task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_blocked =
        0;
    int task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_guided =
        0;
    int task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_attempts =
        0;
    int task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_applied =
        0;
    int task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_rejected_side =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_wait =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_cr =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_ccr =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_wait =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_cr =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_ccr =
        0;
    int task_frontier_two_leg_first_at_next_yield_assisted = 0;
    int task_frontier_two_leg_first_at_next_pre_yield_successes = 0;
    int task_frontier_two_leg_first_at_next_chain_successes = 0;
    int task_frontier_two_leg_first_at_next_local_reservations = 0;
    int task_frontier_two_leg_first_at_next_requester_corridor_reservations = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_yield_assisted = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_pre_yield_successes = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_chain_successes = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_local_reservations = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_requester_corridor_reservations = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_yield_assisted = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_pre_yield_successes = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_chain_successes = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_local_reservations = 0;
    int task_frontier_two_leg_first_at_next_origin_direct_bypass_requester_corridor_reservations = 0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_yield_assisted =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_pre_yield_successes =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_chain_successes =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_local_reservations =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_requester_corridor_reservations =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_yield_assisted =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_pre_yield_successes =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_chain_successes =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_local_reservations =
        0;
    int task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_requester_corridor_reservations =
        0;
    int opened_frontier_wait_selected = 0;
    int opened_frontier_wait_actions = 0;
    int opened_frontier_wait_guided_actions = 0;
    int opened_frontier_wait_guided_deadend_actions = 0;
    int opened_frontier_wait_guided_follow_selected = 0;
    int opened_frontier_wait_guided_follow_actions = 0;
    int opened_frontier_wait_guided_blocked_retry_attempts = 0;
    int opened_frontier_wait_guided_blocked_retry_actions = 0;
    int opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts = 0;
    int opened_frontier_wait_guided_blocked_retry_requester_corridor_actions = 0;
    int opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts = 0;
    int opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions = 0;
    int opened_frontier_wait_guided_blocked_retry_rejected_window = 0;
    int opened_frontier_wait_guided_blocked_retry_rejected_final_leg = 0;
    int opened_frontier_wait_guided_blocked_retry_rejected_distance = 0;
    int opened_wait_guided_budget =
        huge_instance_task_frontier_opened_wait_guided_escape_budget();
    int opened_wait_guided_deadend_budget =
        huge_instance_task_frontier_deadend_guided_budget();
    int opened_wait_guided_blocked_retry_budget =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_budget();
    const bool opened_wait_guided_follow_enabled =
        huge_instance_task_frontier_opened_wait_guided_follow_enabled();
    std::vector<char> opened_wait_guided_rollout_follow_agent(
        env.num_of_agents, 0);
    std::vector<int> simulated_task_indices =
        initialize_large_instance_simulated_task_indices(env);
    const bool requested_task_frontier_continuation_enabled =
        huge_instance_task_frontier_continuation_enabled();
    int task_frontier_continuation_start_timestep = 0;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_START_TIMESTEP",
        task_frontier_continuation_start_timestep);
    task_frontier_continuation_start_timestep =
        std::max(
            0,
            std::min(1000000, task_frontier_continuation_start_timestep));
    int task_frontier_continuation_end_timestep = -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_CONTINUATION_END_TIMESTEP",
        task_frontier_continuation_end_timestep);
    task_frontier_continuation_end_timestep =
        std::max(-1, std::min(1000000, task_frontier_continuation_end_timestep));
    const int task_frontier_continuation_now =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    IronContinuationAssignmentGuardStats
        task_frontier_continuation_assignment_guard_stats =
            evaluate_iron_continuation_assignment_guard(env);
    const bool task_frontier_continuation_enabled =
        requested_task_frontier_continuation_enabled &&
        task_frontier_continuation_now >=
            task_frontier_continuation_start_timestep &&
        (task_frontier_continuation_end_timestep < 0 ||
         task_frontier_continuation_now <=
             task_frontier_continuation_end_timestep) &&
        !task_frontier_continuation_assignment_guard_stats
             .disabled_continuation;
    const bool task_frontier_continuation_merge_active =
        task_frontier_continuation_enabled &&
        huge_instance_task_frontier_continuation_merge_active_enabled();
    const bool task_frontier_continuation_final_target_only =
        huge_instance_task_frontier_continuation_final_target_only();
    const int task_frontier_continuation_max_target_distance =
        huge_instance_task_frontier_continuation_max_target_distance();
    const bool task_frontier_continuation_require_corridor =
        huge_instance_task_frontier_continuation_require_corridor();
    const int task_frontier_continuation_max_staged_nonwait =
        huge_instance_task_frontier_continuation_max_staged_nonwait();
    const int noncritical_local_yield_budget_per_step =
        huge_instance_noncritical_local_yield_budget_per_step();
    const bool noncritical_local_yield_opened_wait_only =
        huge_instance_noncritical_local_yield_opened_wait_only();
    const bool noncritical_local_yield_progress_gate =
        huge_instance_noncritical_local_yield_require_progress_evidence();
    const int noncritical_local_yield_progress_fallback_budget_per_step =
        huge_instance_noncritical_local_yield_progress_fallback_budget_per_step();
    const bool opened_wait_guided_blocked_retry_enabled =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_enabled();
    const bool opened_wait_guided_blocked_retry_requester_corridor_enabled =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_requester_corridor_enabled();
    const bool opened_wait_guided_blocked_retry_requester_corridor_eta_ready_only =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_requester_corridor_eta_ready_only();
    const int opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks =
        huge_instance_task_frontier_opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks();
    int opened_wait_guided_blocked_retry_start_timestep = 0;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_START_TIMESTEP",
        opened_wait_guided_blocked_retry_start_timestep);
    opened_wait_guided_blocked_retry_start_timestep =
        std::max(0, std::min(1000000, opened_wait_guided_blocked_retry_start_timestep));
    const bool opened_wait_guided_blocked_retry_final_leg_only =
        env_flag_enabled(
            "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_FINAL_LEG_ONLY",
            false);
    int opened_wait_guided_blocked_retry_min_distance = -1;
    env_override_int(
        "LORR_HUGE_TASK_FRONTIER_OPENED_WAIT_GUIDED_BLOCKED_RETRY_MIN_DISTANCE",
        opened_wait_guided_blocked_retry_min_distance);
    opened_wait_guided_blocked_retry_min_distance =
        std::max(-1, std::min(4096, opened_wait_guided_blocked_retry_min_distance));
    const bool two_leg_direct_bypass_forward_steering_enabled =
        env_flag_enabled(
            "LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_ENABLE",
            false);
    int two_leg_direct_bypass_forward_steering_max_extra_distance = 0;
    env_override_int(
        "LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_MAX_EXTRA_DISTANCE",
        two_leg_direct_bypass_forward_steering_max_extra_distance);
    two_leg_direct_bypass_forward_steering_max_extra_distance =
        std::max(
            0,
            std::min(8, two_leg_direct_bypass_forward_steering_max_extra_distance));
    const bool two_leg_direct_bypass_forward_steering_require_clear =
        env_flag_enabled(
            "LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_REQUIRE_CLEAR",
            true);
    const bool two_leg_direct_bypass_forward_steering_require_guided =
        env_flag_enabled(
            "LORR_HUGE_TWO_LEG_DIRECT_BYPASS_FORWARD_STEERING_REQUIRE_GUIDED",
            false);
    const bool two_leg_direct_bypass_u_turn_countersteer_enabled =
        env_flag_enabled(
            "LORR_HUGE_TWO_LEG_DIRECT_BYPASS_U_TURN_COUNTERSTEER_ENABLE",
            false);
    const bool two_leg_direct_bypass_u_turn_countersteer_require_side_advantage =
        env_flag_enabled(
            "LORR_HUGE_TWO_LEG_DIRECT_BYPASS_U_TURN_COUNTERSTEER_REQUIRE_SIDE_ADVANTAGE",
            true);
    const bool final_leg_repair_gpu_action_enabled =
        env_flag_enabled(
            "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_ENABLE",
            false);
    const bool final_leg_repair_gpu_action_require_blocked =
        env_flag_enabled(
            "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_REQUIRE_BLOCKED",
            true);
    const bool final_leg_repair_gpu_action_require_stalled =
        env_flag_enabled(
            "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_REQUIRE_STALLED",
            false);
    int final_leg_repair_gpu_action_min_stalled_calls = 20;
    env_override_int(
        "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_MIN_STALLED_CALLS",
        final_leg_repair_gpu_action_min_stalled_calls);
    final_leg_repair_gpu_action_min_stalled_calls =
        std::max(1, std::min(200, final_leg_repair_gpu_action_min_stalled_calls));
    int final_leg_repair_gpu_action_min_stalled_distance = 32;
    env_override_int(
        "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_MIN_STALLED_DISTANCE",
        final_leg_repair_gpu_action_min_stalled_distance);
    final_leg_repair_gpu_action_min_stalled_distance =
        std::max(
            0,
            std::min(4096, final_leg_repair_gpu_action_min_stalled_distance));
    int final_leg_repair_gpu_action_min_delta = 1;
    env_override_int(
        "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_MIN_DELTA",
        final_leg_repair_gpu_action_min_delta);
    final_leg_repair_gpu_action_min_delta =
        std::max(1, std::min(16, final_leg_repair_gpu_action_min_delta));
    int final_leg_repair_gpu_action_budget_per_step = 8;
    env_override_int(
        "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_ACTION_BUDGET_PER_STEP",
        final_leg_repair_gpu_action_budget_per_step);
    final_leg_repair_gpu_action_budget_per_step =
        std::max(0, std::min(256, final_leg_repair_gpu_action_budget_per_step));
    const std::vector<int> staged_nonwait_counts =
        count_large_instance_staged_nonwait_actions(env);
    int noncritical_local_yield_progress_gate_rejects = 0;
    int noncritical_local_yield_progress_fallback_uses = 0;
    int final_leg_repair_gpu_action_available = 0;
    int final_leg_repair_gpu_action_applied = 0;
    int final_leg_repair_gpu_action_budget_exhausted = 0;
    int final_leg_repair_gpu_action_rejected_not_blocked = 0;
    int final_leg_repair_gpu_action_rejected_not_stalled = 0;
    int final_leg_repair_gpu_scoring_stall_filtered = 0;
    int final_leg_repair_gpu_stalled_candidates = 0;
    int final_leg_repair_gpu_action_rejected_invalid = 0;
    int final_leg_repair_gpu_action_rejected_blocked = 0;
    const bool final_close_blocked_turn_retry_enabled =
        env_flag_enabled(
            "LORR_HUGE_FINAL_CLOSE_BLOCKED_TURN_RETRY_ENABLE",
            false);
    int final_close_blocked_turn_retry_start_timestep = 0;
    env_override_int(
        "LORR_HUGE_FINAL_CLOSE_BLOCKED_TURN_RETRY_START_TIMESTEP",
        final_close_blocked_turn_retry_start_timestep);
    final_close_blocked_turn_retry_start_timestep =
        std::max(
            0,
            std::min(1000000, final_close_blocked_turn_retry_start_timestep));
    int final_close_blocked_turn_retry_max_distance = 8;
    env_override_int(
        "LORR_HUGE_FINAL_CLOSE_BLOCKED_TURN_RETRY_MAX_DISTANCE",
        final_close_blocked_turn_retry_max_distance);
    final_close_blocked_turn_retry_max_distance =
        std::max(0, std::min(512, final_close_blocked_turn_retry_max_distance));
    int final_close_blocked_turn_retry_budget_per_step = 16;
    env_override_int(
        "LORR_HUGE_FINAL_CLOSE_BLOCKED_TURN_RETRY_BUDGET_PER_STEP",
        final_close_blocked_turn_retry_budget_per_step);
    final_close_blocked_turn_retry_budget_per_step =
        std::max(
            0,
            std::min(1024, final_close_blocked_turn_retry_budget_per_step));
    const bool final_close_blocked_wait_defer_enabled =
        env_flag_enabled(
            "LORR_HUGE_FINAL_CLOSE_BLOCKED_WAIT_DEFER_ENABLE",
            false);
    int final_close_blocked_wait_defer_start_timestep = 0;
    env_override_int(
        "LORR_HUGE_FINAL_CLOSE_BLOCKED_WAIT_DEFER_START_TIMESTEP",
        final_close_blocked_wait_defer_start_timestep);
    final_close_blocked_wait_defer_start_timestep =
        std::max(
            0,
            std::min(1000000, final_close_blocked_wait_defer_start_timestep));
    int final_close_blocked_wait_defer_max_distance = 8;
    env_override_int(
        "LORR_HUGE_FINAL_CLOSE_BLOCKED_WAIT_DEFER_MAX_DISTANCE",
        final_close_blocked_wait_defer_max_distance);
    final_close_blocked_wait_defer_max_distance =
        std::max(0, std::min(512, final_close_blocked_wait_defer_max_distance));
    int final_close_blocked_wait_defer_budget_per_step = 8;
    env_override_int(
        "LORR_HUGE_FINAL_CLOSE_BLOCKED_WAIT_DEFER_BUDGET_PER_STEP",
        final_close_blocked_wait_defer_budget_per_step);
    final_close_blocked_wait_defer_budget_per_step =
        std::max(
            0,
            std::min(1024, final_close_blocked_wait_defer_budget_per_step));
    const bool iron_final_leg_local_repair_band_enabled =
        huge_instance_iron_harvest_profile_active() &&
        env_flag_enabled(
            "LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_ENABLE",
            false);
    int iron_final_leg_local_repair_band_start_timestep = 0;
    env_override_int(
        "LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_START_TIMESTEP",
        iron_final_leg_local_repair_band_start_timestep);
    iron_final_leg_local_repair_band_start_timestep =
        std::max(
            0,
            std::min(
                1000000,
                iron_final_leg_local_repair_band_start_timestep));
    int iron_final_leg_local_repair_band_budget_per_step = 16;
    env_override_int(
        "LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_BUDGET_PER_STEP",
        iron_final_leg_local_repair_band_budget_per_step);
    iron_final_leg_local_repair_band_budget_per_step =
        std::max(
            0,
            std::min(2048, iron_final_leg_local_repair_band_budget_per_step));
    int iron_final_leg_local_repair_band_max_total_cost = 128;
    env_override_int(
        "LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_MAX_TOTAL_COST",
        iron_final_leg_local_repair_band_max_total_cost);
    iron_final_leg_local_repair_band_max_total_cost =
        std::max(
            1,
            std::min(
                4096,
                iron_final_leg_local_repair_band_max_total_cost));
    int iron_final_leg_local_repair_band_chain_depth = blocker_chain_depth;
    env_override_int(
        "LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_CHAIN_DEPTH",
        iron_final_leg_local_repair_band_chain_depth);
    iron_final_leg_local_repair_band_chain_depth =
        std::max(
            0,
            std::min(16, iron_final_leg_local_repair_band_chain_depth));
    const bool iron_final_leg_local_repair_band_guided_step =
        env_flag_enabled(
            "LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_GUIDED_STEP",
            false);
    const bool iron_final_leg_local_repair_band_require_blocked =
        env_flag_enabled(
            "LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_REQUIRE_BLOCKED",
            false);
    const bool iron_final_leg_local_repair_band_stdout =
        iron_final_leg_local_repair_band_enabled &&
        env_flag_enabled(
            "LORR_IRON_PLANNER_FINAL_LEG_LOCAL_REPAIR_BAND_STDOUT",
            false);
    const bool iron_final_leg_blocked_yield_band_enabled =
        huge_instance_iron_harvest_profile_active() &&
        env_flag_enabled(
            "LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_ENABLE",
            false);
    int iron_final_leg_blocked_yield_band_start_timestep = 0;
    env_override_int(
        "LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_START_TIMESTEP",
        iron_final_leg_blocked_yield_band_start_timestep);
    iron_final_leg_blocked_yield_band_start_timestep =
        std::max(
            0,
            std::min(
                1000000,
                iron_final_leg_blocked_yield_band_start_timestep));
    int iron_final_leg_blocked_yield_band_budget_per_step = 16;
    env_override_int(
        "LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_BUDGET_PER_STEP",
        iron_final_leg_blocked_yield_band_budget_per_step);
    iron_final_leg_blocked_yield_band_budget_per_step =
        std::max(
            0,
            std::min(2048, iron_final_leg_blocked_yield_band_budget_per_step));
    int iron_final_leg_blocked_yield_band_max_distance = 128;
    env_override_int(
        "LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_MAX_DISTANCE",
        iron_final_leg_blocked_yield_band_max_distance);
    iron_final_leg_blocked_yield_band_max_distance =
        std::max(
            1,
            std::min(4096, iron_final_leg_blocked_yield_band_max_distance));
    int iron_final_leg_blocked_yield_band_chain_depth = blocker_chain_depth;
    env_override_int(
        "LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_CHAIN_DEPTH",
        iron_final_leg_blocked_yield_band_chain_depth);
    iron_final_leg_blocked_yield_band_chain_depth =
        std::max(
            0,
            std::min(16, iron_final_leg_blocked_yield_band_chain_depth));
    const bool iron_final_leg_blocked_yield_band_stdout =
        iron_final_leg_blocked_yield_band_enabled &&
        env_flag_enabled(
            "LORR_IRON_PLANNER_FINAL_LEG_BLOCKED_YIELD_BAND_STDOUT",
            false);
    int iron_final_leg_local_repair_band_candidates = 0;
    int iron_final_leg_local_repair_band_attempts = 0;
    int iron_final_leg_local_repair_band_applied = 0;
    int iron_final_leg_local_repair_band_blocked_candidates = 0;
    int iron_final_leg_local_repair_band_budget_exhausted = 0;
    int iron_final_leg_local_repair_band_rejected_window = 0;
    int iron_final_leg_local_repair_band_rejected_cost = 0;
    int iron_final_leg_local_repair_band_rejected_step = 0;
    int iron_final_leg_local_repair_band_rejected_not_blocked = 0;
    int iron_final_leg_blocked_yield_band_candidates = 0;
    int iron_final_leg_blocked_yield_band_attempts = 0;
    int iron_final_leg_blocked_yield_band_successes = 0;
    int iron_final_leg_blocked_yield_band_failures = 0;
    int iron_final_leg_blocked_yield_band_budget_exhausted = 0;
    int iron_final_leg_blocked_yield_band_rejected_window = 0;
    int iron_final_leg_blocked_yield_band_rejected_distance = 0;
    int final_close_blocked_turn_retry_rejected_window = 0;
    int final_close_blocked_turn_retry_rejected_scope = 0;
    int final_close_blocked_turn_retry_attempts = 0;
    int final_close_blocked_turn_retry_applied = 0;
    int final_close_blocked_turn_retry_no_turn = 0;
    int final_close_blocked_wait_defer_rejected_window = 0;
    int final_close_blocked_wait_defer_rejected_scope = 0;
    int final_close_blocked_wait_defer_budget_exhausted = 0;
    int final_close_blocked_wait_defer_applied = 0;
    int final_close_dynamic_blocked_final_leg = 0;
    int final_close_dynamic_blocked_reserved = 0;
    int final_close_dynamic_blocked_edge = 0;
    int final_close_dynamic_blocked_occupied = 0;
    int final_close_dynamic_blocked_action_assigned = 0;
    int final_close_filter_candidates = 0;
    int final_close_filter_kept = 0;
    int final_close_filter_requester_kept = 0;
    int final_close_filter_neighbor_kept = 0;
    int final_close_filter_dependency_kept = 0;
    int final_close_filter_removed = 0;
    int final_close_filter_max_kept_dropped = 0;
    int final_close_filter_require_blocked_candidates = 0;
    int final_close_filter_require_blocked_kept = 0;
    int final_close_filter_require_blocked_rejected = 0;
    const std::vector<char> final_leg_repair_gpu_stalled_agents =
        final_leg_repair_gpu_action_enabled &&
                final_leg_repair_gpu_action_require_stalled
            ? final_leg_repair_stalled_agents(
                  env,
                  final_leg_repair_gpu_action_min_stalled_calls,
                  final_leg_repair_gpu_action_min_stalled_distance)
            : std::vector<char>();
    const auto record_two_leg_first_at_next_yield_stats =
        [&](const PlannerFrontierCandidate& candidate,
            const LargeInstanceYieldStats& stats) {
            if (!candidate.task_frontier_handoff ||
                !candidate.task_frontier_two_leg_first_at_next)
            {
                return;
            }
            const int assisted =
                count_large_instance_yield_actions(stats);
            if (assisted > 0)
                task_frontier_two_leg_first_at_next_yield_assisted += 1;
            task_frontier_two_leg_first_at_next_pre_yield_successes +=
                stats.pre_yield_successes;
            task_frontier_two_leg_first_at_next_chain_successes +=
                stats.chain_successes;
            task_frontier_two_leg_first_at_next_local_reservations +=
                stats.local_reservations;
            task_frontier_two_leg_first_at_next_requester_corridor_reservations +=
                stats.requester_corridor_reservations;
            if (candidate.task_frontier_origin_bucket ==
                kFreshHandoffOriginCarryover)
            {
                if (assisted > 0)
                    task_frontier_two_leg_first_at_next_origin_carryover_yield_assisted += 1;
                task_frontier_two_leg_first_at_next_origin_carryover_pre_yield_successes +=
                    stats.pre_yield_successes;
                task_frontier_two_leg_first_at_next_origin_carryover_chain_successes +=
                    stats.chain_successes;
                task_frontier_two_leg_first_at_next_origin_carryover_local_reservations +=
                    stats.local_reservations;
                task_frontier_two_leg_first_at_next_origin_carryover_requester_corridor_reservations +=
                    stats.requester_corridor_reservations;
                if (candidate.task_frontier_carryover_age <= 2)
                {
                    if (candidate.task_frontier_previous_origin_bucket ==
                        kFreshHandoffOriginCarryover)
                    {
                        if (assisted > 0)
                        {
                            task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_yield_assisted +=
                                1;
                        }
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_pre_yield_successes +=
                            stats.pre_yield_successes;
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_chain_successes +=
                            stats.chain_successes;
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_local_reservations +=
                            stats.local_reservations;
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_requester_corridor_reservations +=
                            stats.requester_corridor_reservations;
                    }
                    else if (
                        candidate.task_frontier_previous_origin_bucket ==
                        kFreshHandoffOriginDirectBypass)
                    {
                        if (assisted > 0)
                        {
                            task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_yield_assisted +=
                                1;
                        }
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_pre_yield_successes +=
                            stats.pre_yield_successes;
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_chain_successes +=
                            stats.chain_successes;
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_local_reservations +=
                            stats.local_reservations;
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_requester_corridor_reservations +=
                            stats.requester_corridor_reservations;
                    }
                }
            }
            else if (candidate.task_frontier_origin_bucket ==
                     kFreshHandoffOriginDirectBypass)
            {
                if (assisted > 0)
                    task_frontier_two_leg_first_at_next_origin_direct_bypass_yield_assisted += 1;
                task_frontier_two_leg_first_at_next_origin_direct_bypass_pre_yield_successes +=
                    stats.pre_yield_successes;
                task_frontier_two_leg_first_at_next_origin_direct_bypass_chain_successes +=
                    stats.chain_successes;
                task_frontier_two_leg_first_at_next_origin_direct_bypass_local_reservations +=
                    stats.local_reservations;
                task_frontier_two_leg_first_at_next_origin_direct_bypass_requester_corridor_reservations +=
                    stats.requester_corridor_reservations;
            }
        };

    for (int step = 0; step < horizon; ++step)
    {
        int noncritical_local_yield_budget_used = 0;
        int noncritical_local_yield_progress_fallback_budget_used = 0;
        if (task_frontier_continuation_enabled)
        {
            advance_large_instance_simulated_task_indices(
                env,
                simulated_states,
                simulated_task_indices,
                task_frontier_simulated_advances);
        }
        std::vector<PlannerFrontierCandidate> frontier;
        if (task_frontier_continuation_merge_active)
        {
            frontier = collect_active_frontier(env, simulated_states);
            apply_large_instance_simulated_task_frontier_continuation(
                env,
                simulated_states,
                simulated_task_indices,
                task_frontier_continuation_require_corridor,
                staged_nonwait_counts,
                task_frontier_continuation_max_staged_nonwait,
                task_frontier_continuation_final_target_only,
                task_frontier_continuation_max_target_distance,
                frontier);
        }
        else
        {
            frontier =
                task_frontier_continuation_enabled
                    ? collect_large_instance_simulated_task_frontier(
                          env,
                          simulated_states,
                          simulated_task_indices,
                          task_frontier_continuation_require_corridor,
                          staged_nonwait_counts,
                          task_frontier_continuation_max_staged_nonwait)
                    : collect_active_frontier(env, simulated_states);
        }
        if (frontier.empty())
            break;
        if (huge_instance_planner_final_close_filter_distance_override >= 0)
        {
            const int before_filter = static_cast<int>(frontier.size());
            final_close_filter_candidates += before_filter;
            const int neighbor_radius =
                std::max(
                    0,
                    huge_instance_planner_final_close_filter_neighbor_radius_override);
            std::vector<int> final_close_requester_locations;
            std::vector<int> final_close_target_locations;
            std::vector<char> keep_requester(env.num_of_agents, 0);
            std::vector<char> keep_neighbor(env.num_of_agents, 0);
            std::vector<char> keep_dependency(env.num_of_agents, 0);
            final_close_requester_locations.reserve(16);
            final_close_target_locations.reserve(16);
            std::unordered_map<int, int> filter_occupant_by_location;
            filter_occupant_by_location.reserve(simulated_states.size() * 2);
            for (int agent_id = 0;
                 agent_id < static_cast<int>(simulated_states.size());
                 ++agent_id)
            {
                const int location = simulated_states[agent_id].location;
                if (location >= 0 &&
                    location < static_cast<int>(env.map.size()) &&
                    agent_id < env.num_of_agents)
                {
                    filter_occupant_by_location[location] = agent_id;
                }
            }
            const int dependency_depth =
                std::max(
                    0,
                    huge_instance_planner_final_close_filter_dependency_depth_override);
            const bool require_blocked_final_close =
                huge_instance_planner_final_close_require_blocked_override > 0;
            for (const PlannerFrontierCandidate& candidate : frontier)
            {
                if (candidate.agent_id < 0 ||
                    candidate.agent_id >=
                        static_cast<int>(simulated_states.size()) ||
                    candidate.agent_id >= env.num_of_agents)
                {
                    continue;
                }
                const LargeInstanceTaskFrontierInfo info =
                    large_instance_task_frontier_info(
                        env,
                        candidate.agent_id,
                        simulated_states[candidate.agent_id]);
                const bool final_close_requester =
                    info.final_leg &&
                    info.distance_to_next <=
                        huge_instance_planner_final_close_filter_distance_override;
                if (final_close_requester)
                {
                    bool requester_blocked = true;
                    if (require_blocked_final_close)
                    {
                        final_close_filter_require_blocked_candidates += 1;
                        requester_blocked = false;
                        const LargeInstancePreferredStep preferred_step =
                            choose_large_instance_greedy_step(
                                simulated_states[candidate.agent_id],
                                info.next_location,
                                env);
                        if (preferred_step.has_target &&
                            preferred_step.target_location !=
                                simulated_states[candidate.agent_id].location)
                        {
                            const auto blocker_it =
                                filter_occupant_by_location.find(
                                    preferred_step.target_location);
                            requester_blocked =
                                blocker_it != filter_occupant_by_location.end() &&
                                blocker_it->second >= 0 &&
                                blocker_it->second < env.num_of_agents &&
                                blocker_it->second != candidate.agent_id;
                        }
                        if (requester_blocked)
                            final_close_filter_require_blocked_kept += 1;
                        else
                            final_close_filter_require_blocked_rejected += 1;
                    }
                    if (!requester_blocked)
                        continue;
                    keep_requester[candidate.agent_id] = 1;
                    final_close_requester_locations.push_back(
                        simulated_states[candidate.agent_id].location);
                    final_close_target_locations.push_back(info.next_location);
                    if (dependency_depth > 0)
                    {
                        int requester_id = candidate.agent_id;
                        for (int depth = 0; depth < dependency_depth; ++depth)
                        {
                            if (requester_id < 0 ||
                                requester_id >=
                                    static_cast<int>(simulated_states.size()))
                            {
                                break;
                            }
                            const LargeInstanceTaskFrontierInfo requester_info =
                                large_instance_task_frontier_info(
                                    env,
                                    requester_id,
                                    simulated_states[requester_id]);
                            if (!requester_info.assigned)
                                break;
                            const LargeInstancePreferredStep preferred_step =
                                choose_large_instance_greedy_step(
                                    simulated_states[requester_id],
                                    requester_info.next_location,
                                    env);
                            if (!preferred_step.has_target ||
                                preferred_step.target_location ==
                                    simulated_states[requester_id].location)
                            {
                                break;
                            }
                            const auto blocker_it =
                                filter_occupant_by_location.find(
                                    preferred_step.target_location);
                            if (blocker_it ==
                                filter_occupant_by_location.end())
                            {
                                break;
                            }
                            const int blocker_id = blocker_it->second;
                            if (blocker_id < 0 ||
                                blocker_id >= env.num_of_agents ||
                                blocker_id == requester_id)
                            {
                                break;
                            }
                            keep_dependency[blocker_id] = 1;
                            requester_id = blocker_id;
                        }
                    }
                }
            }
            if (neighbor_radius > 0 &&
                !final_close_requester_locations.empty())
            {
                for (const PlannerFrontierCandidate& candidate : frontier)
                {
                    if (candidate.agent_id < 0 ||
                        candidate.agent_id >=
                            static_cast<int>(simulated_states.size()) ||
                        candidate.agent_id >= env.num_of_agents ||
                        keep_requester[candidate.agent_id])
                    {
                        continue;
                    }
                    const int location =
                        simulated_states[candidate.agent_id].location;
                    for (std::size_t i = 0;
                         i < final_close_requester_locations.size();
                         ++i)
                    {
                        const int requester_distance =
                            large_instance_manhattan_distance(
                                env,
                                location,
                                final_close_requester_locations[i]);
                        const int target_distance =
                            large_instance_manhattan_distance(
                                env,
                                location,
                                final_close_target_locations[i]);
                        if (requester_distance <= neighbor_radius ||
                            target_distance <= neighbor_radius)
                        {
                            keep_neighbor[candidate.agent_id] = 1;
                            break;
                        }
                    }
                }
            }
            frontier.erase(
                std::remove_if(
                    frontier.begin(),
                    frontier.end(),
                    [&](const PlannerFrontierCandidate& candidate) {
                        if (candidate.agent_id < 0 ||
                            candidate.agent_id >=
                                static_cast<int>(simulated_states.size()) ||
                            candidate.agent_id >= env.num_of_agents)
                        {
                            return true;
                        }
                        return !keep_requester[candidate.agent_id] &&
                               !keep_dependency[candidate.agent_id] &&
                               !keep_neighbor[candidate.agent_id];
                    }),
                frontier.end());
            const int max_kept =
                huge_instance_planner_final_close_filter_max_kept_override;
            if (max_kept > 0 &&
                static_cast<int>(frontier.size()) > max_kept)
            {
                std::vector<PlannerFrontierCandidate> capped_frontier;
                capped_frontier.reserve(max_kept);
                for (const PlannerFrontierCandidate& candidate : frontier)
                {
                    if (candidate.agent_id >= 0 &&
                        candidate.agent_id < env.num_of_agents &&
                        keep_requester[candidate.agent_id])
                    {
                        capped_frontier.push_back(candidate);
                        if (static_cast<int>(capped_frontier.size()) >= max_kept)
                            break;
                    }
                }
                if (static_cast<int>(capped_frontier.size()) < max_kept)
                {
                    for (const PlannerFrontierCandidate& candidate : frontier)
                    {
                        if (candidate.agent_id >= 0 &&
                            candidate.agent_id < env.num_of_agents &&
                            keep_dependency[candidate.agent_id])
                        {
                            capped_frontier.push_back(candidate);
                            if (static_cast<int>(capped_frontier.size()) >= max_kept)
                                break;
                        }
                    }
                }
                if (static_cast<int>(capped_frontier.size()) < max_kept)
                {
                    for (const PlannerFrontierCandidate& candidate : frontier)
                    {
                        if (candidate.agent_id >= 0 &&
                            candidate.agent_id < env.num_of_agents &&
                            keep_neighbor[candidate.agent_id])
                        {
                            capped_frontier.push_back(candidate);
                            if (static_cast<int>(capped_frontier.size()) >= max_kept)
                                break;
                        }
                    }
                }
                final_close_filter_max_kept_dropped +=
                    static_cast<int>(frontier.size()) -
                    static_cast<int>(capped_frontier.size());
                frontier.swap(capped_frontier);
            }
            const int after_filter = static_cast<int>(frontier.size());
            final_close_filter_kept += after_filter;
            for (const PlannerFrontierCandidate& candidate : frontier)
            {
                if (candidate.agent_id >= 0 &&
                    candidate.agent_id < env.num_of_agents)
                {
                    if (keep_requester[candidate.agent_id])
                        final_close_filter_requester_kept += 1;
                    else if (keep_dependency[candidate.agent_id])
                        final_close_filter_dependency_kept += 1;
                    else if (keep_neighbor[candidate.agent_id])
                        final_close_filter_neighbor_kept += 1;
                }
            }
            final_close_filter_removed += before_filter - after_filter;
        }
        if (frontier.empty())
            break;
        LargeInstanceYieldStats early_owner_stats;
        seed_iron_early_final_leg_corridor_owners(
            env, simulated_states, frontier, early_owner_stats);
        accumulate_large_instance_yield_stats(
            total_yield_stats, early_owner_stats);
        apply_iron_completion_yield_select(
            env,
            simulated_states,
            frontier,
            active_cap,
            iron_completion_yield_select_stats);
        apply_iron_executable_frontier_select(
            env,
            simulated_states,
            frontier,
            active_cap,
            iron_executable_frontier_select_stats);
        trim_large_instance_frontier(env, simulated_states, frontier, active_cap);
        LargeInstanceYieldStats proactive_corridor_stats;
        seed_large_instance_proactive_requester_corridors(
            env, simulated_states, frontier, proactive_corridor_stats);
        accumulate_large_instance_yield_stats(
            total_yield_stats, proactive_corridor_stats);
        prioritize_large_instance_frontier_for_local_pibt(
            env, simulated_states, frontier);
        const bool iron_final_close_priority_first =
            huge_instance_iron_harvest_profile_active() &&
            env_flag_enabled(
                "LORR_IRON_PLANNER_FINAL_CLOSE_PRIORITY_FIRST_ENABLE",
                false);
        if (huge_instance_planner_final_close_priority_first_override > 0 ||
            iron_final_close_priority_first)
        {
            LORR_PROFILE_COUNT(
                "combined.planner.huge_instance_bounded_final_close_priority_first");
            if (iron_final_close_priority_first)
            {
                LORR_PROFILE_COUNT(
                    "combined.planner.iron_final_close_priority_first_direct");
            }
            std::stable_sort(
                frontier.begin(),
                frontier.end(),
                [&](const PlannerFrontierCandidate& lhs,
                    const PlannerFrontierCandidate& rhs) {
                    auto final_close_score =
                        [&](const PlannerFrontierCandidate& candidate) {
                            if (candidate.agent_id < 0 ||
                                candidate.agent_id >=
                                    static_cast<int>(simulated_states.size()))
                            {
                                return std::numeric_limits<int>::max() / 4;
                            }
                            const LargeInstanceTaskFrontierInfo info =
                                large_instance_task_frontier_info(
                                    env,
                                    candidate.agent_id,
                                    simulated_states[candidate.agent_id]);
                            if (!info.final_leg)
                                return std::numeric_limits<int>::max() / 4;
                            return info.distance_to_next;
                        };
                    const int lhs_score = final_close_score(lhs);
                    const int rhs_score = final_close_score(rhs);
                    if (lhs_score != rhs_score)
                        return lhs_score < rhs_score;
                    return false;
                });
        }
        apply_iron_executable_commit_order(
            env,
            simulated_states,
            frontier,
            iron_executable_commit_order_stats);
        std::vector<char> opened_wait_priority_agent(env.num_of_agents, 0);
        std::vector<char> opened_wait_guided_follow_agent(env.num_of_agents, 0);
        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            if (candidate.agent_id < 0 ||
                candidate.agent_id >= static_cast<int>(simulated_states.size()) ||
                candidate.agent_id >= env.num_of_agents)
            {
                continue;
            }

            const LargeInstanceTaskFrontierInfo info =
                large_instance_task_frontier_info(
                    env,
                    candidate.agent_id,
                    simulated_states[candidate.agent_id]);
            if (info.opened_wait_priority)
            {
                opened_wait_priority_agent[candidate.agent_id] = 1;
                opened_frontier_wait_selected += 1;
            }
            if (opened_wait_guided_follow_enabled &&
                (!huge_instance_task_frontier_opened_wait_guided_follow_require_priority() ||
                 info.opened_wait_priority) &&
                (info.opened_wait_guided_follow ||
                 (candidate.agent_id <
                      static_cast<int>(
                          opened_wait_guided_rollout_follow_agent.size()) &&
                  opened_wait_guided_rollout_follow_agent[candidate.agent_id])))
            {
                opened_wait_guided_follow_agent[candidate.agent_id] = 1;
                opened_frontier_wait_guided_follow_selected += 1;
            }
            emit_large_instance_planner_agent_trace(
                env,
                candidate.agent_id,
                "selected_frontier",
                step,
                candidate.goal_location,
                &simulated_states[candidate.agent_id]);
            if (candidate.task_frontier_handoff &&
                candidate.task_frontier_two_leg_first_at_next)
            {
                task_frontier_two_leg_first_at_next_selected += 1;
                if (candidate.task_frontier_origin_bucket ==
                    kFreshHandoffOriginCarryover)
                {
                    task_frontier_two_leg_first_at_next_origin_carryover_selected +=
                        1;
                    if (candidate.task_frontier_carryover_age <= 2)
                    {
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_selected +=
                            1;
                        if (candidate.task_frontier_previous_origin_bucket ==
                            kFreshHandoffOriginCarryover)
                        {
                            task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_selected +=
                                1;
                        }
                        else if (
                            candidate.task_frontier_previous_origin_bucket ==
                            kFreshHandoffOriginDirectBypass)
                        {
                            task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_selected +=
                                1;
                        }
                    }
                }
                else if (
                    candidate.task_frontier_origin_bucket ==
                    kFreshHandoffOriginDirectBypass)
                {
                    task_frontier_two_leg_first_at_next_origin_direct_bypass_selected +=
                        1;
                }
            }
        }
        total_selected += static_cast<int>(frontier.size());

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
                goal_to_index.emplace(
                    candidate.goal_location,
                    static_cast<int>(unique_goals.size()));
            if (inserted)
                unique_goals.push_back(candidate.goal_location);
            candidate.goal_index = it->second;
            agent_locations.push_back(candidate.agent_location);
            agent_goal_indices.push_back(candidate.goal_index);
        }
        emit_large_instance_bounded_frontier_trace(
            env,
            step,
            frontier,
            unique_goals,
            opened_wait_priority_agent,
            opened_wait_guided_follow_agent,
            active_cap,
            guided_goal_cap,
            opened_wait_guided_budget,
            opened_wait_guided_deadend_budget,
            opened_wait_guided_blocked_retry_budget,
            task_frontier_continuation_enabled,
            task_frontier_simulated_advances);

        auto is_final_leg_candidate = [&](std::size_t index) {
            if (index >= frontier.size())
                return false;
            const PlannerFrontierCandidate& candidate = frontier[index];
            if (candidate.agent_id < 0 ||
                candidate.agent_id >=
                    static_cast<int>(env.curr_task_schedule.size()))
            {
                return false;
            }
            const int task_id = env.curr_task_schedule[candidate.agent_id];
            const auto task_it = env.task_pool.find(task_id);
            if (task_id < 0 || task_it == env.task_pool.end())
                return false;
            const Task& task = task_it->second;
            return task.idx_next_loc > 0 &&
                   task.idx_next_loc <
                       static_cast<int>(task.locations.size()) &&
                   task.idx_next_loc + 1 >=
                       static_cast<int>(task.locations.size()) &&
                   task.locations[task.idx_next_loc] ==
                       candidate.goal_location;
        };

        std::vector<int> final_leg_repair_gpu_next_locations(frontier.size(), -1);
        std::vector<int> final_leg_repair_gpu_deltas(frontier.size(), 0);
        std::vector<int> final_leg_repair_gpu_scores(
            frontier.size(), INT_MIN / 4);
        std::vector<std::vector<std::pair<int, int>>>
            final_leg_repair_gpu_ranked_proposals(frontier.size());
        if (env_flag_enabled(
                "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_SCORING_ENABLE",
                false))
        {
            if (!CombinedTrackCuda::runtime_available())
            {
                LORR_PROFILE_COUNT(
                    "combined.planner.huge_instance_final_leg_repair_gpu_scoring_skip_no_cuda");
            }
            else
            {
                int max_repair_candidates = 64;
                env_override_int(
                    "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_SCORING_MAX_CANDIDATES",
                    max_repair_candidates);
                max_repair_candidates =
                    std::max(0, std::min(4096, max_repair_candidates));
                int local_window_radius = 128;
                env_override_int(
                    "LORR_HUGE_PLANNER_FINAL_LEG_REPAIR_GPU_SCORING_LOCAL_RADIUS",
                    local_window_radius);
                local_window_radius =
                    std::max(-1, std::min(4096, local_window_radius));

                std::vector<int> repair_current_locations;
                std::vector<int> repair_target_locations;
                std::vector<int> repair_proposal_next_locations;
                std::vector<int> repair_proposal_candidate_indices;
                std::vector<std::size_t> repair_source_indices;
                repair_current_locations.reserve(max_repair_candidates);
                repair_target_locations.reserve(max_repair_candidates);
                repair_proposal_next_locations.reserve(
                    static_cast<std::size_t>(max_repair_candidates) * 5);
                repair_proposal_candidate_indices.reserve(
                    static_cast<std::size_t>(max_repair_candidates) * 5);
                repair_source_indices.reserve(max_repair_candidates);

                for (std::size_t index = 0;
                     index < frontier.size() &&
                     static_cast<int>(repair_current_locations.size()) <
                         max_repair_candidates;
                     ++index)
                {
                    if (!is_final_leg_candidate(index))
                        continue;

                    const PlannerFrontierCandidate& candidate =
                        frontier[index];
                    if (final_leg_repair_gpu_action_require_stalled)
                    {
                        if (candidate.agent_id < 0 ||
                            candidate.agent_id >=
                                static_cast<int>(
                                    final_leg_repair_gpu_stalled_agents.size()) ||
                            !final_leg_repair_gpu_stalled_agents
                                [candidate.agent_id])
                        {
                            final_leg_repair_gpu_scoring_stall_filtered += 1;
                            continue;
                        }
                        final_leg_repair_gpu_stalled_candidates += 1;
                    }
                    if (candidate.agent_id < 0 ||
                        candidate.agent_id >=
                            static_cast<int>(simulated_states.size()))
                    {
                        continue;
                    }
                    const State& state =
                        simulated_states[candidate.agent_id];
                    if (state.location < 0 ||
                        state.location >= static_cast<int>(env.map.size()) ||
                        env.map[state.location] != 0)
                    {
                        continue;
                    }
                    const int distance =
                        large_instance_manhattan_distance(
                            env, state.location, candidate.goal_location);
                    if (local_window_radius >= 0 &&
                        distance > local_window_radius)
                    {
                        continue;
                    }

                    const int local_candidate_index =
                        static_cast<int>(repair_current_locations.size());
                    repair_current_locations.push_back(state.location);
                    repair_target_locations.push_back(candidate.goal_location);
                    repair_source_indices.push_back(index);

                    auto add_repair_proposal = [&](int next_location) {
                        if (next_location < 0 ||
                            next_location >=
                                static_cast<int>(env.map.size()))
                        {
                            return;
                        }
                        if (next_location != state.location &&
                            !DefaultPlanner::validateMove(
                                state.location, next_location, &env))
                        {
                            return;
                        }
                        repair_proposal_next_locations.push_back(next_location);
                        repair_proposal_candidate_indices.push_back(
                            local_candidate_index);
                    };

                    add_repair_proposal(state.location);
                    if (env.cols > 0)
                    {
                        const int row = state.location / env.cols;
                        const int col = state.location % env.cols;
                        if (row > 0)
                            add_repair_proposal(state.location - env.cols);
                        if (row + 1 < env.rows)
                            add_repair_proposal(state.location + env.cols);
                        if (col > 0)
                            add_repair_proposal(state.location - 1);
                        if (col + 1 < env.cols)
                            add_repair_proposal(state.location + 1);
                    }
                }

                LORR_PROFILE_ADD(
                    "combined.planner.huge_instance_final_leg_repair_gpu_scoring_candidates",
                    static_cast<std::int64_t>(
                        repair_current_locations.size()));
                LORR_PROFILE_ADD(
                    "combined.planner.huge_instance_final_leg_repair_gpu_scoring_proposals",
                    static_cast<std::int64_t>(
                        repair_proposal_next_locations.size()));
                LORR_PROFILE_ADD(
                    "combined.planner.huge_instance_final_leg_repair_gpu_scoring_stall_filtered",
                    final_leg_repair_gpu_scoring_stall_filtered);
                LORR_PROFILE_ADD(
                    "combined.planner.huge_instance_final_leg_repair_gpu_scoring_stalled_candidates",
                    final_leg_repair_gpu_stalled_candidates);

                if (!repair_current_locations.empty() &&
                    !repair_proposal_next_locations.empty())
                {
                    LORR_PROFILE_COUNT(
                        "combined.planner.huge_instance_final_leg_repair_gpu_scoring_calls");
                    const CombinedTrackCuda::FinalLegRepairProposalScores
                        repair_scores =
                            CombinedTrackCuda::
                                batch_score_final_leg_repair_proposals(
                                    env,
                                    repair_current_locations,
                                    repair_target_locations,
                                    repair_proposal_next_locations,
                                    repair_proposal_candidate_indices,
                                    local_window_radius);

                    std::vector<int> best_scores(
                        repair_current_locations.size(), INT_MIN / 4);
                    std::vector<int> best_deltas(
                        repair_current_locations.size(), INT_MIN / 4);
                    std::vector<int> best_next_locations(
                        repair_current_locations.size(), -1);
                    int valid_scores = 0;
                    int positive_deltas = 0;
                    for (std::size_t proposal_index = 0;
                         proposal_index < repair_scores.scores.size() &&
                         proposal_index <
                             repair_proposal_candidate_indices.size();
                         ++proposal_index)
                    {
                        const int score = repair_scores.scores[proposal_index];
                        if (score <= INT_MIN / 8)
                            continue;
                        const int local_candidate_index =
                            repair_proposal_candidate_indices[proposal_index];
                        if (local_candidate_index < 0 ||
                            local_candidate_index >=
                                static_cast<int>(best_scores.size()))
                        {
                            continue;
                        }
                        valid_scores += 1;
                        const int delta =
                            proposal_index <
                                    repair_scores.distance_deltas.size()
                                ? repair_scores
                                      .distance_deltas[proposal_index]
                                : 0;
                        if (delta > 0)
                            positive_deltas += 1;
                        const int proposal_next_location =
                            proposal_index <
                                    repair_proposal_next_locations.size()
                                ? repair_proposal_next_locations[proposal_index]
                                : -1;
                        if (delta >= final_leg_repair_gpu_action_min_delta &&
                            proposal_next_location >= 0 &&
                            proposal_next_location !=
                                repair_current_locations[local_candidate_index] &&
                            static_cast<std::size_t>(local_candidate_index) <
                                repair_source_indices.size())
                        {
                            const std::size_t source_index =
                                repair_source_indices[local_candidate_index];
                            if (source_index <
                                final_leg_repair_gpu_ranked_proposals.size())
                            {
                                final_leg_repair_gpu_ranked_proposals[source_index]
                                    .emplace_back(score, proposal_next_location);
                            }
                        }
                        if (score > best_scores[local_candidate_index])
                        {
                            best_scores[local_candidate_index] = score;
                            best_deltas[local_candidate_index] = delta;
                            best_next_locations[local_candidate_index] =
                                proposal_next_location;
                        }
                    }

                    for (auto& ranked :
                         final_leg_repair_gpu_ranked_proposals)
                    {
                        if (ranked.size() <= 1)
                            continue;
                        std::sort(
                            ranked.begin(),
                            ranked.end(),
                            [](const auto& lhs, const auto& rhs) {
                                if (lhs.first != rhs.first)
                                    return lhs.first > rhs.first;
                                return lhs.second < rhs.second;
                            });
                        ranked.erase(
                            std::unique(
                                ranked.begin(),
                                ranked.end(),
                                [](const auto& lhs, const auto& rhs) {
                                    return lhs.second == rhs.second;
                                }),
                            ranked.end());
                    }

                    int best_positive_candidates = 0;
                    int action_ready_candidates = 0;
                    std::int64_t best_score_sum = 0;
                    std::int64_t best_delta_sum = 0;
                    for (std::size_t candidate_index = 0;
                         candidate_index < best_scores.size();
                         ++candidate_index)
                    {
                        if (best_scores[candidate_index] <= INT_MIN / 8)
                            continue;
                        best_score_sum += best_scores[candidate_index];
                        best_delta_sum += best_deltas[candidate_index];
                        if (best_deltas[candidate_index] > 0)
                            best_positive_candidates += 1;
                        if (candidate_index < repair_source_indices.size() &&
                            best_deltas[candidate_index] >=
                                final_leg_repair_gpu_action_min_delta &&
                            best_next_locations[candidate_index] >= 0 &&
                            best_next_locations[candidate_index] !=
                                repair_current_locations[candidate_index])
                        {
                            const std::size_t source_index =
                                repair_source_indices[candidate_index];
                            if (source_index <
                                final_leg_repair_gpu_next_locations.size())
                            {
                                final_leg_repair_gpu_next_locations[source_index] =
                                    best_next_locations[candidate_index];
                                final_leg_repair_gpu_deltas[source_index] =
                                    best_deltas[candidate_index];
                                final_leg_repair_gpu_scores[source_index] =
                                    best_scores[candidate_index];
                            }
                        }
                    }
                    for (const auto& ranked :
                         final_leg_repair_gpu_ranked_proposals)
                    {
                        if (!ranked.empty())
                            action_ready_candidates += 1;
                    }

                    LORR_PROFILE_ADD(
                        "combined.planner.huge_instance_final_leg_repair_gpu_scoring_valid_scores",
                        valid_scores);
                    LORR_PROFILE_ADD(
                        "combined.planner.huge_instance_final_leg_repair_gpu_scoring_positive_deltas",
                        positive_deltas);
                    LORR_PROFILE_ADD(
                        "combined.planner.huge_instance_final_leg_repair_gpu_scoring_best_positive_candidates",
                        best_positive_candidates);
                    LORR_PROFILE_ADD(
                        "combined.planner.huge_instance_final_leg_repair_gpu_scoring_best_score_sum",
                        best_score_sum);
                    LORR_PROFILE_ADD(
                        "combined.planner.huge_instance_final_leg_repair_gpu_scoring_best_delta_sum",
                        best_delta_sum);
                    LORR_PROFILE_ADD(
                        "combined.planner.huge_instance_final_leg_repair_gpu_scoring_action_ready_candidates",
                        action_ready_candidates);
                }
                else
                {
                    LORR_PROFILE_COUNT(
                        "combined.planner.huge_instance_final_leg_repair_gpu_scoring_empty");
                }
            }
        }

        CombinedTrackCuda::PlannerPathBatch batched_paths;
        bool use_guided =
            guided_goal_cap > 0 &&
            static_cast<int>(unique_goals.size()) <= guided_goal_cap &&
            CombinedTrackCuda::runtime_available();
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_guided_candidate_agents",
            static_cast<std::int64_t>(agent_locations.size()));
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_guided_unique_goals",
            static_cast<std::int64_t>(unique_goals.size()));
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_guided_goal_cap",
            guided_goal_cap);
        const bool final_leg_batch_only =
            env_flag_enabled(
                "LORR_HUGE_PLANNER_GUIDED_FINAL_LEG_BATCH_ENABLE", false);
        if (use_guided)
        {
            LORR_PROFILE_COUNT("combined.planner.huge_instance_guided_batch_used");
            batched_paths = CombinedTrackCuda::batch_plan_guided_paths(
                env, agent_locations, unique_goals, agent_goal_indices);
        }
        else if (
            guided_goal_cap > 0 &&
            CombinedTrackCuda::runtime_available() &&
            (env_flag_enabled(
                 "LORR_HUGE_PLANNER_GUIDED_CHUNKED_BATCH_ENABLE", false) ||
             final_leg_batch_only))
        {
            int max_chunks = 1;
            env_override_int(
                "LORR_HUGE_PLANNER_GUIDED_CHUNKED_MAX_CHUNKS", max_chunks);
            max_chunks = std::max(0, std::min(128, max_chunks));
            int max_agents_per_chunk = 512;
            env_override_int(
                "LORR_HUGE_PLANNER_GUIDED_CHUNKED_MAX_AGENTS_PER_CHUNK",
                max_agents_per_chunk);
            max_agents_per_chunk =
                std::max(1, std::min(4096, max_agents_per_chunk));
            const bool chunked_use_static_paths =
                env_flag_enabled(
                    "LORR_HUGE_PLANNER_GUIDED_CHUNKED_USE_STATIC_PATHS",
                    true);

            batched_paths.num_agents = agent_locations.size();
            batched_paths.num_goals = unique_goals.size();
            batched_paths.exact_distances.assign(
                agent_locations.size(), std::numeric_limits<int>::max() / 4);
            batched_paths.next_locations.assign(agent_locations.size(), -1);

            int chunk_count = 0;
            int chunked_agents = 0;
            int chunked_unique_goals = 0;
            std::size_t begin = 0;
            while (begin < frontier.size() && chunk_count < max_chunks)
            {
                std::vector<int> chunk_agent_locations;
                std::vector<int> chunk_goals;
                std::vector<int> chunk_goal_indices;
                std::vector<std::size_t> chunk_source_indices;
                std::unordered_map<int, int> chunk_goal_to_index;
                chunk_agent_locations.reserve(
                    std::min<std::size_t>(
                        static_cast<std::size_t>(max_agents_per_chunk),
                        frontier.size() - begin));
                chunk_goals.reserve(guided_goal_cap);
                chunk_goal_indices.reserve(chunk_agent_locations.capacity());
                chunk_source_indices.reserve(chunk_agent_locations.capacity());

                std::size_t index = begin;
                for (; index < frontier.size(); ++index)
                {
                    if (final_leg_batch_only &&
                        !is_final_leg_candidate(index))
                    {
                        continue;
                    }
                    const int goal_location = frontier[index].goal_location;
                    auto found = chunk_goal_to_index.find(goal_location);
                    if (found == chunk_goal_to_index.end())
                    {
                        if (static_cast<int>(chunk_goals.size()) >= guided_goal_cap)
                            break;
                        const int next_index =
                            static_cast<int>(chunk_goals.size());
                        found =
                            chunk_goal_to_index.emplace(goal_location, next_index).first;
                        chunk_goals.push_back(goal_location);
                    }

                    chunk_agent_locations.push_back(
                        frontier[index].agent_location);
                    chunk_goal_indices.push_back(found->second);
                    chunk_source_indices.push_back(index);
                    if (static_cast<int>(chunk_agent_locations.size()) >=
                        max_agents_per_chunk)
                    {
                        ++index;
                        break;
                    }
                }

                if (chunk_agent_locations.empty())
                    break;

                CombinedTrackCuda::PlannerPathBatch chunk_batch =
                    chunked_use_static_paths
                        ? CombinedTrackCuda::batch_plan_static_paths(
                              env,
                              chunk_agent_locations,
                              chunk_goals,
                              chunk_goal_indices)
                        : CombinedTrackCuda::batch_plan_guided_paths(
                              env,
                              chunk_agent_locations,
                              chunk_goals,
                              chunk_goal_indices);
                for (std::size_t local = 0;
                     local < chunk_source_indices.size();
                     ++local)
                {
                    const std::size_t source_index = chunk_source_indices[local];
                    if (local < chunk_batch.exact_distances.size())
                    {
                        batched_paths.exact_distances[source_index] =
                            chunk_batch.exact_distances[local];
                    }
                    if (local < chunk_batch.next_locations.size())
                    {
                        batched_paths.next_locations[source_index] =
                            chunk_batch.next_locations[local];
                    }
                }

                chunk_count += 1;
                chunked_agents += static_cast<int>(chunk_agent_locations.size());
                chunked_unique_goals += static_cast<int>(chunk_goals.size());
                begin = index;
            }

            use_guided = chunked_agents > 0;
            if (use_guided)
            {
                LORR_PROFILE_COUNT(
                    "combined.planner.huge_instance_guided_chunked_batch_used");
                LORR_PROFILE_ADD(
                    "combined.planner.huge_instance_guided_chunked_batches",
                    chunk_count);
                LORR_PROFILE_ADD(
                    "combined.planner.huge_instance_guided_chunked_agents",
                    chunked_agents);
                LORR_PROFILE_ADD(
                    "combined.planner.huge_instance_guided_chunked_unique_goals",
                    chunked_unique_goals);
                if (chunked_use_static_paths)
                {
                    LORR_PROFILE_COUNT(
                        "combined.planner.huge_instance_guided_chunked_static_paths");
                }
                else
                {
                    LORR_PROFILE_COUNT(
                        "combined.planner.huge_instance_guided_chunked_guided_paths");
                }
                if (final_leg_batch_only)
                {
                    LORR_PROFILE_COUNT(
                        "combined.planner.huge_instance_guided_final_leg_batch_used");
                }
            }
            else
            {
                LORR_PROFILE_COUNT(
                    "combined.planner.huge_instance_guided_chunked_batch_empty");
            }
        }
        else if (guided_goal_cap <= 0)
        {
            LORR_PROFILE_COUNT(
                "combined.planner.huge_instance_guided_batch_skip_disabled");
        }
        else if (static_cast<int>(unique_goals.size()) > guided_goal_cap)
        {
            LORR_PROFILE_COUNT(
                "combined.planner.huge_instance_guided_batch_skip_goal_cap");
        }
        else
        {
            LORR_PROFILE_COUNT(
                "combined.planner.huge_instance_guided_batch_skip_no_cuda");
        }

        std::vector<State> next_states = simulated_states;
        std::set<int> reserved_locations;
        std::set<std::pair<int, int>> accepted_edges;
        std::unordered_map<int, int> occupant_by_location;
        occupant_by_location.reserve(simulated_states.size() * 2);
        for (const State& state : simulated_states)
        {
            reserved_locations.insert(state.location);
        }
        for (int agent_id = 0;
             agent_id < static_cast<int>(simulated_states.size());
             ++agent_id)
        {
            const int location = simulated_states[agent_id].location;
            if (location >= 0 && location < static_cast<int>(env.map.size()))
                occupant_by_location[location] = agent_id;
        }

        std::vector<char> selected_active(env.num_of_agents, 0);
        for (const PlannerFrontierCandidate& candidate : frontier)
        {
            if (candidate.agent_id >= 0 && candidate.agent_id < env.num_of_agents)
                selected_active[candidate.agent_id] = 1;
        }
        std::vector<char> action_assigned(env.num_of_agents, 0);
        int final_leg_repair_gpu_action_budget_remaining =
            final_leg_repair_gpu_action_budget_per_step;
        int final_close_blocked_turn_retry_budget_remaining =
            final_close_blocked_turn_retry_budget_per_step;
        int final_close_blocked_wait_defer_budget_remaining =
            final_close_blocked_wait_defer_budget_per_step;
        int iron_final_leg_local_repair_band_budget_remaining =
            iron_final_leg_local_repair_band_budget_per_step;
        int iron_final_leg_blocked_yield_band_budget_remaining =
            iron_final_leg_blocked_yield_band_budget_per_step;

        const IronBoundedOwnerGroupRhppStats owner_group_step_stats =
            apply_iron_bounded_owner_group_rhpp_step(
                env,
                step,
                frontier,
                batched_paths,
                use_guided,
                simulated_states,
                plan,
                next_states,
                reserved_locations,
                accepted_edges,
                occupant_by_location,
                action_assigned);
        iron_owner_group_rhpp_total_stats.candidates +=
            owner_group_step_stats.candidates;
        iron_owner_group_rhpp_total_stats.blocked_candidates +=
            owner_group_step_stats.blocked_candidates;
        iron_owner_group_rhpp_total_stats.attempted_clusters +=
            owner_group_step_stats.attempted_clusters;
        iron_owner_group_rhpp_total_stats.solver_failures +=
            owner_group_step_stats.solver_failures;
        iron_owner_group_rhpp_total_stats.no_gain +=
            owner_group_step_stats.no_gain;
        iron_owner_group_rhpp_total_stats.applied_clusters +=
            owner_group_step_stats.applied_clusters;
        iron_owner_group_rhpp_total_stats.applied_agents +=
            owner_group_step_stats.applied_agents;
        iron_owner_group_rhpp_total_stats.accepted_forward_gain +=
            owner_group_step_stats.accepted_forward_gain;
        iron_owner_group_rhpp_total_stats.actionful_gain +=
            owner_group_step_stats.actionful_gain;
        iron_owner_group_rhpp_total_stats.forward_actions +=
            owner_group_step_stats.forward_actions;
        iron_owner_group_rhpp_total_stats.skipped_assigned +=
            owner_group_step_stats.skipped_assigned;
        total_actionful += owner_group_step_stats.actionful_gain;
        total_forward += owner_group_step_stats.forward_actions;

        LargeInstanceYieldStats corridor_stats;
        record_large_instance_persistent_requester_corridor_reservations(
            step,
            env,
            simulated_states,
            local_reservation_targets,
            corridor_stats);
        accumulate_large_instance_yield_stats(total_yield_stats, corridor_stats);

        if (step < static_cast<int>(local_reservation_targets.size()) &&
            !local_reservation_targets[step].empty())
        {
            std::vector<std::pair<int, int>> local_targets(
                local_reservation_targets[step].begin(),
                local_reservation_targets[step].end());
            std::sort(
                local_targets.begin(),
                local_targets.end(),
                [&](const auto& lhs, const auto& rhs) {
                    const int lhs_priority =
                        large_instance_local_reservation_priority(
                            env, lhs.first, simulated_states);
                    const int rhs_priority =
                        large_instance_local_reservation_priority(
                            env, rhs.first, simulated_states);
                    if (lhs_priority != rhs_priority)
                        return lhs_priority > rhs_priority;
                    return lhs.first < rhs.first;
                });
            for (const auto& [agent_id, target_location] : local_targets)
            {
                const int local_chain_depth =
                    agent_id >= 0 &&
                            agent_id <
                                static_cast<int>(simulated_states.size())
                        ? large_instance_requester_corridor_chain_depth_for_state(
                              env,
                              agent_id,
                              simulated_states[agent_id],
                              blocker_chain_depth)
                        : blocker_chain_depth;
                LargeInstanceYieldStats reservation_stats;
                if (try_large_instance_apply_local_reservation(
                        agent_id,
                        target_location,
                        step,
                        local_chain_depth,
                        env,
                        plan,
                        simulated_states,
                        next_states,
                        reserved_locations,
                        accepted_edges,
                        occupant_by_location,
                        selected_active,
                        action_assigned,
                        allow_active_blocker_yield,
                        local_reservation_targets,
                        reservation_stats))
                {
                    total_actionful +=
                        count_large_instance_yield_actions(reservation_stats);
                    accumulate_large_instance_yield_stats(
                        total_yield_stats, reservation_stats);
                }
            }
        }

        if (iron_final_leg_local_repair_band_enabled &&
            iron_final_leg_local_repair_band_budget_remaining > 0)
        {
            const int observed_timestep =
                env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
            const bool window_ready =
                observed_timestep >=
                iron_final_leg_local_repair_band_start_timestep;
            if (!window_ready)
            {
                iron_final_leg_local_repair_band_rejected_window +=
                    static_cast<int>(frontier.size());
            }
            else
            {
                for (const PlannerFrontierCandidate& candidate : frontier)
                {
                    if (iron_final_leg_local_repair_band_budget_remaining <= 0)
                    {
                        iron_final_leg_local_repair_band_budget_exhausted += 1;
                        break;
                    }
                    if (candidate.agent_id < 0 ||
                        candidate.agent_id >=
                            static_cast<int>(simulated_states.size()) ||
                        candidate.agent_id >=
                            static_cast<int>(action_assigned.size()) ||
                        action_assigned[candidate.agent_id])
                    {
                        continue;
                    }

                    const State& prev_state =
                        simulated_states[candidate.agent_id];
                    const LargeInstanceTaskFrontierInfo info =
                        large_instance_task_frontier_info(
                            env,
                            candidate.agent_id,
                            prev_state);
                    if (!info.assigned || !info.final_leg)
                        continue;

                    iron_final_leg_local_repair_band_candidates += 1;
                    if (info.distance_to_next >
                        iron_final_leg_local_repair_band_max_total_cost)
                    {
                        iron_final_leg_local_repair_band_rejected_cost += 1;
                        continue;
                    }

                    const LargeInstancePreferredStep repair_step =
                        iron_final_leg_local_repair_band_guided_step
                            ? choose_large_instance_guided_step(
                                  prev_state,
                                  info.next_location,
                                  env,
                                  true)
                            : choose_large_instance_greedy_step(
                                  prev_state,
                                  info.next_location,
                                  env);
                    if (!repair_step.has_target ||
                        repair_step.action == Action::W)
                    {
                        iron_final_leg_local_repair_band_rejected_step += 1;
                        continue;
                    }

                    bool blocked_candidate = false;
                    if (repair_step.action == Action::FW)
                    {
                        const State repair_next =
                            rollout_next_state_simple(
                                prev_state,
                                repair_step.action,
                                env);
                        const auto reverse_edge =
                            std::make_pair(
                                repair_next.location,
                                prev_state.location);
                        blocked_candidate =
                            repair_next.location == prev_state.location ||
                            reserved_locations.find(repair_next.location) !=
                                reserved_locations.end() ||
                            accepted_edges.find(reverse_edge) !=
                                accepted_edges.end();
                    }
                    if (blocked_candidate)
                        iron_final_leg_local_repair_band_blocked_candidates += 1;
                    if (iron_final_leg_local_repair_band_require_blocked &&
                        !blocked_candidate)
                    {
                        iron_final_leg_local_repair_band_rejected_not_blocked +=
                            1;
                        continue;
                    }

                    LargeInstanceYieldStats repair_stats;
                    iron_final_leg_local_repair_band_attempts += 1;
                    if (try_large_instance_apply_local_reservation(
                            candidate.agent_id,
                            repair_step.target_location,
                            step,
                            iron_final_leg_local_repair_band_chain_depth,
                            env,
                            plan,
                            simulated_states,
                            next_states,
                            reserved_locations,
                            accepted_edges,
                            occupant_by_location,
                            selected_active,
                            action_assigned,
                            allow_active_blocker_yield,
                            local_reservation_targets,
                            repair_stats))
                    {
                        iron_final_leg_local_repair_band_applied += 1;
                        iron_final_leg_local_repair_band_budget_remaining -= 1;
                        total_actionful +=
                            count_large_instance_yield_actions(repair_stats);
                        accumulate_large_instance_yield_stats(
                            total_yield_stats,
                            repair_stats);
                    }
                }
            }
        }

        for (std::size_t i = 0; i < frontier.size(); ++i)
        {
            const PlannerFrontierCandidate& candidate = frontier[i];
            if (candidate.agent_id < 0 ||
                candidate.agent_id >= static_cast<int>(simulated_states.size()))
            {
                continue;
            }
            if (candidate.agent_id < static_cast<int>(action_assigned.size()) &&
                action_assigned[candidate.agent_id])
            {
                continue;
            }

            const State& prev_state = simulated_states[candidate.agent_id];
            Action action = Action::W;
            int intended_location = -1;
            bool has_intended_location = false;
            bool used_batched_guided_step = false;
            bool used_opened_wait_guided_step = false;
            LargeInstanceTaskFrontierInfo iron_final_leg_flow_info;
            bool iron_final_leg_flow_candidate = false;
            bool iron_final_leg_flow_blocked_forward = false;
            if (iron_final_leg_flow_diagnostics.enabled)
            {
                iron_final_leg_flow_info =
                    large_instance_task_frontier_info(
                        env,
                        candidate.agent_id,
                        prev_state);
                iron_final_leg_flow_candidate =
                    iron_final_leg_flow_info.assigned &&
                    iron_final_leg_flow_info.final_leg;
            }
            const bool opened_wait_guided_follow =
                candidate.agent_id >= 0 &&
                candidate.agent_id <
                    static_cast<int>(opened_wait_guided_follow_agent.size()) &&
                opened_wait_guided_follow_agent[candidate.agent_id];
            const bool opened_wait_priority =
                candidate.agent_id >= 0 &&
                candidate.agent_id <
                    static_cast<int>(opened_wait_priority_agent.size()) &&
                opened_wait_priority_agent[candidate.agent_id];
            const bool active_requester_corridor =
                candidate.agent_id >= 0 &&
                large_instance_has_active_requester_corridor(
                    env, candidate.agent_id);
            const bool active_requester_corridor_eta_due =
                active_requester_corridor &&
                large_instance_requester_corridor_eta_due(
                    env, candidate.agent_id);
            int active_requester_corridor_eta_ticks =
                std::numeric_limits<int>::max() / 4;
            bool active_requester_corridor_eta_near = false;
            if (active_requester_corridor &&
                (opened_wait_guided_blocked_retry_requester_corridor_eta_ready_only ||
                 opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks >= 0))
            {
                const auto corridor_it =
                    large_instance_requester_corridors.find(candidate.agent_id);
                if (corridor_it != large_instance_requester_corridors.end())
                {
                    const State& eta_state =
                        large_instance_requester_eta_state(
                            env, candidate.agent_id, prev_state);
                    active_requester_corridor_eta_ticks =
                        large_instance_exact_requester_eta_ticks(
                            env,
                            eta_state.location,
                            corridor_it->second.target_location);
                    active_requester_corridor_eta_near =
                        active_requester_corridor_eta_ticks <=
                        huge_instance_requester_reachable_window_ticks() +
                            huge_instance_requester_reachable_probe_margin_ticks();
                }
            }
            const bool active_requester_corridor_eta_ready =
                active_requester_corridor_eta_due ||
                active_requester_corridor_eta_near;
            const bool active_requester_corridor_eta_within_retry =
                active_requester_corridor &&
                (opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks < 0 ||
                 active_requester_corridor_eta_ticks <=
                     opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks);
            const bool requester_corridor_blocked_retry_eligible =
                opened_wait_guided_blocked_retry_requester_corridor_enabled &&
                active_requester_corridor &&
                (active_requester_corridor_eta_ready ||
                 (!opened_wait_guided_blocked_retry_requester_corridor_eta_ready_only &&
                  active_requester_corridor) ||
                 (opened_wait_guided_blocked_retry_requester_corridor_max_eta_ticks >= 0 &&
                  active_requester_corridor_eta_within_retry));
            if (use_guided &&
                i < batched_paths.next_locations.size() &&
                batched_paths.next_locations[i] >= 0)
            {
                intended_location = batched_paths.next_locations[i];
                has_intended_location =
                    intended_location != prev_state.location;
                (void) try_resolve_action_for_next_location(
                    prev_state,
                    intended_location,
                    env,
                    action);
                used_batched_guided_step = action != Action::W;
            }
            if (action == Action::W &&
                opened_wait_guided_follow &&
                opened_wait_guided_budget > 0 &&
                prev_state.location != candidate.goal_location)
            {
                const LargeInstancePreferredStep guided_step =
                    choose_large_instance_guided_step(
                        prev_state, candidate.goal_location, env, true);
                if (guided_step.has_target &&
                    guided_step.action != Action::W)
                {
                    action = guided_step.action;
                    intended_location = guided_step.target_location;
                    has_intended_location =
                        intended_location != prev_state.location;
                    opened_frontier_wait_guided_actions += 1;
                    opened_frontier_wait_guided_follow_actions += 1;
                    opened_wait_guided_budget -= 1;
                    used_opened_wait_guided_step = true;
                }
            }
            if (action == Action::W && prev_state.location != candidate.goal_location)
            {
                const LargeInstancePreferredStep greedy_step =
                    choose_large_instance_greedy_step(
                        prev_state, candidate.goal_location, env);
                action = greedy_step.action;
                intended_location = greedy_step.target_location;
                has_intended_location =
                    greedy_step.has_target &&
                    intended_location != prev_state.location;
            }
            if (action == Action::W &&
                !used_batched_guided_step &&
                huge_instance_task_frontier_deadend_guided_step_enabled() &&
                opened_wait_guided_deadend_budget > 0 &&
                opened_wait_priority &&
                prev_state.location != candidate.goal_location)
            {
                const LargeInstanceTaskFrontierInfo deadend_info =
                    large_instance_task_frontier_info(
                        env, candidate.agent_id, prev_state);
                if (deadend_info.assigned &&
                    deadend_info.final_leg &&
                    deadend_info.next_location == candidate.goal_location &&
                    deadend_info.distance_to_next <=
                        huge_instance_task_frontier_deadend_guided_max_distance())
                {
                    const LargeInstancePreferredStep guided_step =
                        choose_large_instance_guided_step(
                            prev_state, candidate.goal_location, env, true);
                    if (guided_step.has_target &&
                        guided_step.action != Action::W)
                    {
                        action = guided_step.action;
                        intended_location = guided_step.target_location;
                        has_intended_location =
                            intended_location != prev_state.location;
                        opened_frontier_wait_guided_actions += 1;
                        opened_frontier_wait_guided_deadend_actions += 1;
                        opened_wait_guided_deadend_budget -= 1;
                        used_opened_wait_guided_step = true;
                    }
                }
            }
            if (action == Action::W &&
                opened_wait_priority &&
                (huge_instance_task_frontier_opened_wait_guided_step_enabled() ||
                 huge_instance_task_frontier_opened_wait_guided_escape_enabled()) &&
                opened_wait_guided_budget > 0 &&
                large_instance_opened_wait_guided_follow_can_start(
                    env, candidate.agent_id) &&
                prev_state.location != candidate.goal_location)
            {
                const LargeInstancePreferredStep guided_step =
                    choose_large_instance_guided_step(
                        prev_state, candidate.goal_location, env, true);
                if (guided_step.has_target &&
                    guided_step.action != Action::W)
                {
                    action = guided_step.action;
                    intended_location = guided_step.target_location;
                    has_intended_location =
                        intended_location != prev_state.location;
                    opened_frontier_wait_guided_actions += 1;
                    opened_wait_guided_budget -= 1;
                    used_opened_wait_guided_step = true;
                }
            }
            if (two_leg_direct_bypass_u_turn_countersteer_enabled &&
                candidate.task_frontier_handoff &&
                candidate.task_frontier_two_leg_first_at_next &&
                candidate.task_frontier_origin_bucket ==
                    kFreshHandoffOriginDirectBypass &&
                action == Action::CR &&
                has_intended_location &&
                prev_state.location != candidate.goal_location)
            {
                int target_orientation = -1;
                const int diff = intended_location - prev_state.location;
                if (diff == 1)
                    target_orientation = 0;
                else if (diff == env.cols)
                    target_orientation = 1;
                else if (diff == -1)
                    target_orientation = 2;
                else if (diff == -env.cols)
                    target_orientation = 3;
                if (target_orientation ==
                    (prev_state.orientation + 2) % 4)
                {
                    task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_attempts +=
                        1;
                    const auto side_forward_score =
                        [&](int orientation) {
                            State side_state = prev_state;
                            side_state.orientation = orientation;
                            int side_forward_location = -1;
                            if (!try_forward_next_location(
                                    env, side_state, side_forward_location))
                            {
                                return std::numeric_limits<int>::max() / 4;
                            }
                            int score =
                                large_instance_manhattan_distance(
                                    env,
                                    side_forward_location,
                                    candidate.goal_location) *
                                4;
                            const auto reverse_edge = std::make_pair(
                                side_forward_location, prev_state.location);
                            if (reserved_locations.find(side_forward_location) !=
                                    reserved_locations.end() ||
                                accepted_edges.find(reverse_edge) !=
                                    accepted_edges.end())
                            {
                                score += 16;
                            }
                            return score;
                        };
                    const int cr_side_score =
                        side_forward_score((prev_state.orientation + 1) % 4);
                    const int ccr_side_score =
                        side_forward_score((prev_state.orientation + 3) % 4);
                    const bool side_advantage =
                        !two_leg_direct_bypass_u_turn_countersteer_require_side_advantage ||
                        ccr_side_score < cr_side_score;
                    if (side_advantage)
                    {
                        action = Action::CCR;
                        task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_applied +=
                            1;
                    }
                    else
                    {
                        task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_rejected_side +=
                            1;
                    }
                }
            }
            if (two_leg_direct_bypass_forward_steering_enabled &&
                candidate.task_frontier_handoff &&
                candidate.task_frontier_two_leg_first_at_next &&
                candidate.task_frontier_origin_bucket ==
                    kFreshHandoffOriginDirectBypass &&
                action == Action::CR &&
                prev_state.location != candidate.goal_location)
            {
                task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_attempts +=
                    1;
                int forward_location = -1;
                const int current_distance =
                    large_instance_manhattan_distance(
                        env, prev_state.location, candidate.goal_location);
                const bool can_try_forward =
                    try_forward_next_location(env, prev_state, forward_location) &&
                    current_distance < std::numeric_limits<int>::max() / 8;
                if (can_try_forward)
                {
                    const int forward_distance =
                        large_instance_manhattan_distance(
                            env, forward_location, candidate.goal_location);
                    if (forward_distance < std::numeric_limits<int>::max() / 8 &&
                        forward_distance <=
                            current_distance +
                                two_leg_direct_bypass_forward_steering_max_extra_distance)
                    {
                        const auto forward_reverse_edge =
                            std::make_pair(forward_location, prev_state.location);
                        const bool forward_clear =
                            reserved_locations.find(forward_location) ==
                                reserved_locations.end() &&
                            accepted_edges.find(forward_reverse_edge) ==
                                accepted_edges.end();
                        bool guided_prefers_forward = true;
                        if (two_leg_direct_bypass_forward_steering_require_guided)
                        {
                            const LargeInstancePreferredStep guided_step =
                                choose_large_instance_guided_step(
                                    prev_state,
                                    candidate.goal_location,
                                    env,
                                    true);
                            guided_prefers_forward =
                                guided_step.has_target &&
                                guided_step.action == Action::FW &&
                                guided_step.target_location == forward_location;
                        }
                        if (!guided_prefers_forward)
                        {
                            task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected +=
                                1;
                            task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_guided +=
                                1;
                        }
                        else if (
                            !two_leg_direct_bypass_forward_steering_require_clear ||
                            forward_clear)
                        {
                            action = Action::FW;
                            intended_location = forward_location;
                            has_intended_location = true;
                            task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_applied +=
                                1;
                        }
                        else
                        {
                            task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected +=
                                1;
                            task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_blocked +=
                                1;
                        }
                    }
                    else
                    {
                        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected +=
                            1;
                        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance +=
                            1;
                    }
                }
                else
                {
                    task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected +=
                        1;
                    task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance +=
                        1;
                }
            }

            if (final_leg_repair_gpu_action_enabled &&
                i < final_leg_repair_gpu_ranked_proposals.size() &&
                !final_leg_repair_gpu_ranked_proposals[i].empty() &&
                is_final_leg_candidate(i))
            {
                final_leg_repair_gpu_action_available += 1;
                const bool repair_agent_stalled =
                    !final_leg_repair_gpu_action_require_stalled ||
                    (frontier[i].agent_id >= 0 &&
                     frontier[i].agent_id <
                         static_cast<int>(
                             final_leg_repair_gpu_stalled_agents.size()) &&
                     final_leg_repair_gpu_stalled_agents[frontier[i].agent_id]);
                if (!repair_agent_stalled)
                {
                    final_leg_repair_gpu_action_rejected_not_stalled += 1;
                }
                else if (final_leg_repair_gpu_action_budget_remaining <= 0)
                {
                    final_leg_repair_gpu_action_budget_exhausted += 1;
                }
                else
                {
                    bool baseline_needs_repair = action == Action::W;
                    if (action == Action::FW)
                    {
                        const State baseline_next =
                            rollout_next_state_simple(prev_state, action, env);
                        const auto baseline_reverse_edge = std::make_pair(
                            baseline_next.location, prev_state.location);
                        baseline_needs_repair =
                            baseline_next.location == prev_state.location ||
                            reserved_locations.find(baseline_next.location) !=
                                reserved_locations.end() ||
                            accepted_edges.find(baseline_reverse_edge) !=
                                accepted_edges.end();
                    }

                    if (!baseline_needs_repair &&
                        final_leg_repair_gpu_action_require_blocked)
                    {
                        final_leg_repair_gpu_action_rejected_not_blocked += 1;
                    }
                    else
                    {
                        bool applied_repair = false;
                        bool saw_invalid_repair = false;
                        bool saw_blocked_repair = false;
                        for (const auto& [repair_score, repair_next_location] :
                             final_leg_repair_gpu_ranked_proposals[i])
                        {
                            (void) repair_score;
                            Action repair_action = Action::W;
                            if (!try_resolve_action_for_next_location(
                                    prev_state,
                                    repair_next_location,
                                    env,
                                    repair_action) ||
                                repair_action == Action::W)
                            {
                                saw_invalid_repair = true;
                                continue;
                            }

                            const State repair_next =
                                rollout_next_state_simple(
                                    prev_state, repair_action, env);
                            bool repair_blocked = false;
                            if (repair_action == Action::FW)
                            {
                                const auto repair_reverse_edge = std::make_pair(
                                    repair_next.location, prev_state.location);
                                repair_blocked =
                                    repair_next.location == prev_state.location ||
                                    reserved_locations.find(repair_next.location) !=
                                        reserved_locations.end() ||
                                    accepted_edges.find(repair_reverse_edge) !=
                                        accepted_edges.end();
                            }
                            if (repair_blocked)
                            {
                                saw_blocked_repair = true;
                                continue;
                            }

                            action = repair_action;
                            intended_location = repair_next_location;
                            has_intended_location =
                                intended_location != prev_state.location;
                            final_leg_repair_gpu_action_applied += 1;
                            final_leg_repair_gpu_action_budget_remaining -= 1;
                            applied_repair = true;
                            break;
                        }
                        if (!applied_repair)
                        {
                            if (saw_blocked_repair)
                                final_leg_repair_gpu_action_rejected_blocked +=
                                    1;
                            else if (saw_invalid_repair)
                                final_leg_repair_gpu_action_rejected_invalid +=
                                    1;
                        }
                    }
                }
            }

            if (has_intended_location &&
                action != Action::W &&
                action != Action::FW)
            {
                const int requester_chain_depth =
                    large_instance_requester_corridor_chain_depth_for_state(
                        env,
                        candidate.agent_id,
                        prev_state,
                        blocker_chain_depth);
                LargeInstanceYieldStats pre_yield_stats;
                if (try_large_instance_prepare_blocker_for_target(
                        candidate.agent_id,
                        intended_location,
                        step,
                        requester_chain_depth,
                        env,
                        plan,
                        simulated_states,
                        next_states,
                        reserved_locations,
                        accepted_edges,
                        occupant_by_location,
                        selected_active,
                        action_assigned,
                        allow_active_blocker_yield,
                        local_reservation_targets,
                        pre_yield_stats))
                {
                    total_actionful +=
                        count_large_instance_yield_actions(pre_yield_stats);
                }
                record_two_leg_first_at_next_yield_stats(
                    candidate, pre_yield_stats);
                accumulate_large_instance_yield_stats(
                    total_yield_stats, pre_yield_stats);
            }

            State candidate_next =
                rollout_next_state_simple(prev_state, action, env);
            if (action == Action::FW)
            {
                total_forward += 1;
                const auto reverse_edge =
                    std::make_pair(candidate_next.location, prev_state.location);
                const bool moved = candidate_next.location != prev_state.location;
                const bool initial_reserved_blocked =
                    reserved_locations.find(candidate_next.location) !=
                    reserved_locations.end();
                const bool initial_reverse_edge_blocked =
                    accepted_edges.find(reverse_edge) != accepted_edges.end();
                bool blocked =
                    !moved ||
                    initial_reserved_blocked ||
                    initial_reverse_edge_blocked;
                const bool initial_blocked = blocked;
                const int initial_target_location = candidate_next.location;
                int initial_blocker_id = -1;
                if (initial_blocked && moved && initial_reserved_blocked)
                {
                    const auto initial_blocker_it =
                        occupant_by_location.find(candidate_next.location);
                    if (initial_blocker_it != occupant_by_location.end())
                        initial_blocker_id = initial_blocker_it->second;
                }
                const bool initial_occupied = initial_blocker_id >= 0;
                const bool initial_blocker_action_assigned =
                    initial_blocker_id >= 0 &&
                    initial_blocker_id <
                        static_cast<int>(action_assigned.size()) &&
                    action_assigned[initial_blocker_id];
                const bool final_close_retry_candidate =
                    candidate.agent_id >= 0 &&
                    candidate.agent_id <
                        static_cast<int>(simulated_states.size()) &&
                    is_final_leg_candidate(i);
                if (blocked && moved && final_close_retry_candidate)
                {
                    final_close_dynamic_blocked_final_leg += 1;
                    if (reserved_locations.find(candidate_next.location) !=
                        reserved_locations.end())
                    {
                        final_close_dynamic_blocked_reserved += 1;
                    }
                    if (accepted_edges.find(reverse_edge) != accepted_edges.end())
                    {
                        final_close_dynamic_blocked_edge += 1;
                    }
                    const auto dynamic_blocker_it =
                        occupant_by_location.find(candidate_next.location);
                    if (dynamic_blocker_it != occupant_by_location.end())
                    {
                        final_close_dynamic_blocked_occupied += 1;
                        const int dynamic_blocker_id =
                            dynamic_blocker_it->second;
                        if (dynamic_blocker_id >= 0 &&
                            dynamic_blocker_id <
                                static_cast<int>(action_assigned.size()) &&
                            action_assigned[dynamic_blocker_id])
                        {
                            final_close_dynamic_blocked_action_assigned += 1;
                        }
                    }
                }
                if (blocked &&
                    moved &&
                    final_close_blocked_wait_defer_enabled &&
                    final_close_retry_candidate &&
                    accepted_edges.find(reverse_edge) == accepted_edges.end())
                {
                    const int observed_timestep =
                        env.system_timestep > 0
                            ? env.system_timestep
                            : env.curr_timestep;
                    const bool defer_window_ready =
                        observed_timestep >=
                        final_close_blocked_wait_defer_start_timestep;
                    LargeInstanceTaskFrontierInfo defer_info;
                    bool defer_scope_ready = false;
                    if (defer_window_ready)
                    {
                        defer_info =
                            large_instance_task_frontier_info(
                                env,
                                candidate.agent_id,
                                prev_state);
                        defer_scope_ready =
                            defer_info.final_leg &&
                            defer_info.distance_to_next <=
                                final_close_blocked_wait_defer_max_distance;
                    }
                    if (!defer_window_ready)
                    {
                        final_close_blocked_wait_defer_rejected_window += 1;
                    }
                    else if (!defer_scope_ready)
                    {
                        final_close_blocked_wait_defer_rejected_scope += 1;
                    }
                    else if (
                        final_close_blocked_wait_defer_budget_remaining <= 0)
                    {
                        final_close_blocked_wait_defer_budget_exhausted += 1;
                    }
                    else
                    {
                        action = Action::W;
                        intended_location = prev_state.location;
                        has_intended_location = false;
                        candidate_next =
                            rollout_next_state_simple(prev_state, Action::W, env);
                        blocked = false;
                        total_forward -= 1;
                        final_close_blocked_wait_defer_budget_remaining -= 1;
                        final_close_blocked_wait_defer_applied += 1;
                    }
                }
                if (blocked && moved &&
                    accepted_edges.find(reverse_edge) == accepted_edges.end() &&
                    candidate_next.location >= 0)
                {
                    const auto blocker_it =
                        occupant_by_location.find(candidate_next.location);
                    const int blocker_id =
                        blocker_it == occupant_by_location.end()
                            ? -1
                            : blocker_it->second;
                    std::vector<char> chain_visited(env.num_of_agents, 0);
                    LargeInstanceYieldStats step_yield_stats;
                    LargeInstanceTaskFrontierInfo requester_info;
                    const bool requester_critical =
                        large_instance_requester_is_task_critical(
                            env,
                            candidate.agent_id,
                            simulated_states,
                            &requester_info);
                    const bool requester_opened_wait_local_yield =
                        large_instance_opened_wait_local_yield_ready(
                            env,
                            candidate.agent_id,
                            prev_state,
                            requester_info);
                    const bool noncritical_progress_supported =
                        !noncritical_local_yield_progress_gate ||
                        large_instance_noncritical_yield_has_progress_evidence(
                            env,
                            candidate,
                            requester_info,
                            simulated_task_indices,
                            task_frontier_continuation_enabled);
                    const bool noncritical_progress_fallback_available =
                        noncritical_local_yield_progress_gate &&
                        !noncritical_progress_supported &&
                        noncritical_local_yield_progress_fallback_budget_per_step > 0 &&
                        noncritical_local_yield_progress_fallback_budget_used <
                            noncritical_local_yield_progress_fallback_budget_per_step;
                    const bool noncritical_progress_allowed =
                        noncritical_progress_supported ||
                        noncritical_progress_fallback_available;
                    const bool controlled_noncritical_yield_eligible =
                        !requester_critical &&
                        !requester_opened_wait_local_yield &&
                        noncritical_local_yield_budget_per_step > 0 &&
                        noncritical_progress_allowed &&
                        (!noncritical_local_yield_opened_wait_only ||
                         requester_info.opened_wait_priority);
                    const int observed_timestep =
                        env.system_timestep > 0
                            ? env.system_timestep
                            : env.curr_timestep;
                    const bool final_leg_blocked_yield_window_ready =
                        observed_timestep >=
                        iron_final_leg_blocked_yield_band_start_timestep;
                    bool final_leg_blocked_yield_eligible =
                        iron_final_leg_blocked_yield_band_enabled &&
                        requester_info.final_leg &&
                        blocker_id >= 0;
                    if (final_leg_blocked_yield_eligible)
                    {
                        iron_final_leg_blocked_yield_band_candidates += 1;
                        if (!final_leg_blocked_yield_window_ready)
                        {
                            final_leg_blocked_yield_eligible = false;
                            iron_final_leg_blocked_yield_band_rejected_window +=
                                1;
                        }
                        else if (
                            requester_info.distance_to_next >
                            iron_final_leg_blocked_yield_band_max_distance)
                        {
                            final_leg_blocked_yield_eligible = false;
                            iron_final_leg_blocked_yield_band_rejected_distance +=
                                1;
                        }
                        else if (
                            iron_final_leg_blocked_yield_band_budget_remaining <=
                            0)
                        {
                            final_leg_blocked_yield_eligible = false;
                            iron_final_leg_blocked_yield_band_budget_exhausted +=
                                1;
                        }
                    }
                    bool controlled_noncritical_yield = false;
                    if (blocker_id >= 0 &&
                        !requester_critical &&
                        !requester_opened_wait_local_yield &&
                        noncritical_local_yield_budget_per_step > 0 &&
                        !noncritical_progress_allowed)
                    {
                        noncritical_local_yield_progress_gate_rejects += 1;
                    }
                    if (blocker_id >= 0 &&
                        controlled_noncritical_yield_eligible &&
                        noncritical_local_yield_budget_used <
                            noncritical_local_yield_budget_per_step)
                    {
                        controlled_noncritical_yield = true;
                        noncritical_local_yield_budget_used += 1;
                        if (noncritical_progress_fallback_available)
                        {
                            noncritical_local_yield_progress_fallback_budget_used += 1;
                            noncritical_local_yield_progress_fallback_uses += 1;
                        }
                    }
                    const bool can_try_local_yield =
                        !huge_instance_task_frontier_gate_enabled() ||
                        requester_critical ||
                        requester_opened_wait_local_yield ||
                        controlled_noncritical_yield ||
                        final_leg_blocked_yield_eligible;
                    if (final_leg_blocked_yield_eligible)
                    {
                        iron_final_leg_blocked_yield_band_budget_remaining -= 1;
                        iron_final_leg_blocked_yield_band_attempts += 1;
                    }
                    int requester_chain_depth =
                        large_instance_requester_corridor_chain_depth_for_state(
                            env,
                            candidate.agent_id,
                            prev_state,
                            blocker_chain_depth);
                    if (final_leg_blocked_yield_eligible)
                    {
                        requester_chain_depth =
                            iron_final_leg_blocked_yield_band_chain_depth;
                    }
                    if (blocker_id >= 0 && !can_try_local_yield)
                        step_yield_stats.noncritical_yield_skips += 1;
                    if (blocker_id >= 0 && requester_critical)
                        step_yield_stats.critical_requester_attempts += 1;
                    const bool displaced =
                        blocker_id >= 0 &&
                        can_try_local_yield &&
                            try_large_instance_displace_blocker_chain(
                            blocker_id,
                            prev_state.location,
                            requester_chain_depth,
                            step,
                            env,
                            plan,
                            simulated_states,
                            next_states,
                            reserved_locations,
                            accepted_edges,
                            occupant_by_location,
                            selected_active,
                            action_assigned,
                            chain_visited,
                            allow_active_blocker_yield,
                            step_yield_stats);
                    if (displaced)
                    {
                        step_yield_stats.chain_successes += 1;
                        if (requester_critical)
                            step_yield_stats.critical_requester_successes += 1;
                        if (final_leg_blocked_yield_eligible)
                            iron_final_leg_blocked_yield_band_successes += 1;
                        const bool record_corridor_for_probe =
                            !requester_info.opened_wait_priority ||
                            large_instance_has_active_requester_corridor(
                                env, candidate.agent_id);
                        record_large_instance_yield_conversion_probe(
                            env,
                            candidate.agent_id,
                            record_corridor_for_probe);
                        total_actionful +=
                            count_large_instance_yield_actions(step_yield_stats);
                        record_two_leg_first_at_next_yield_stats(
                            candidate, step_yield_stats);
                        accumulate_large_instance_yield_stats(
                            total_yield_stats, step_yield_stats);
                        blocked =
                            reserved_locations.find(candidate_next.location) !=
                                reserved_locations.end() ||
                            accepted_edges.find(reverse_edge) != accepted_edges.end();
                    }
                    else if (blocker_id >= 0 && can_try_local_yield)
                    {
                        step_yield_stats.chain_failures += 1;
                        bool final_leg_blocked_yield_rotation_success = false;
                        if (try_large_instance_rotate_blocker_toward_escape(
                                blocker_id,
                                candidate.agent_id,
                                prev_state.location,
                                step,
                                env,
                                plan,
                                simulated_states,
                                next_states,
                                reserved_locations,
                                action_assigned,
                                local_reservation_targets,
                                step_yield_stats))
                        {
                            if (requester_critical)
                                step_yield_stats.critical_requester_successes += 1;
                            final_leg_blocked_yield_rotation_success = true;
                            const bool record_corridor_for_probe =
                                !requester_info.opened_wait_priority ||
                                large_instance_has_active_requester_corridor(
                                    env, candidate.agent_id);
                            record_large_instance_yield_conversion_probe(
                                env,
                                candidate.agent_id,
                                record_corridor_for_probe);
                            record_large_instance_requester_frontier_reservations(
                                candidate.agent_id,
                                candidate_next.location,
                                step + 2,
                                env,
                                simulated_states,
                                local_reservation_targets,
                                step_yield_stats);
                            total_actionful +=
                                count_large_instance_yield_actions(step_yield_stats);
                        }
                        if (final_leg_blocked_yield_eligible)
                        {
                            if (final_leg_blocked_yield_rotation_success)
                                iron_final_leg_blocked_yield_band_successes +=
                                    1;
                            else
                                iron_final_leg_blocked_yield_band_failures += 1;
                        }
                        record_two_leg_first_at_next_yield_stats(
                            candidate, step_yield_stats);
                        accumulate_large_instance_yield_stats(
                            total_yield_stats, step_yield_stats);
                    }
                    else if (blocker_id >= 0)
                    {
                        record_two_leg_first_at_next_yield_stats(
                            candidate, step_yield_stats);
                        accumulate_large_instance_yield_stats(
                            total_yield_stats, step_yield_stats);
                    }
                }
                if (blocked &&
                    moved &&
                    final_close_blocked_turn_retry_enabled &&
                    final_close_blocked_turn_retry_budget_remaining > 0 &&
                    final_close_retry_candidate)
                {
                    const int observed_timestep =
                        env.system_timestep > 0
                            ? env.system_timestep
                            : env.curr_timestep;
                    const bool retry_window_ready =
                        observed_timestep >=
                        final_close_blocked_turn_retry_start_timestep;
                    LargeInstanceTaskFrontierInfo retry_info =
                        large_instance_task_frontier_info(
                            env,
                            candidate.agent_id,
                            prev_state);
                    const bool retry_scope_ready =
                        retry_window_ready &&
                        retry_info.final_leg &&
                        retry_info.distance_to_next <=
                            final_close_blocked_turn_retry_max_distance;
                    if (!retry_window_ready)
                    {
                        final_close_blocked_turn_retry_rejected_window += 1;
                    }
                    else if (!retry_scope_ready)
                    {
                        final_close_blocked_turn_retry_rejected_scope += 1;
                    }
                    if (retry_scope_ready)
                    {
                        final_close_blocked_turn_retry_attempts += 1;
                        final_close_blocked_turn_retry_budget_remaining -= 1;
                        const LargeInstancePreferredStep retry_step =
                            choose_large_instance_guided_step(
                                prev_state,
                                candidate.goal_location,
                                env,
                                true);
                        if (retry_step.has_target &&
                            retry_step.action != Action::W &&
                            retry_step.action != Action::FW)
                        {
                            action = retry_step.action;
                            intended_location = retry_step.target_location;
                            has_intended_location =
                                intended_location != prev_state.location;
                            candidate_next =
                                rollout_next_state_simple(
                                    prev_state, action, env);
                            blocked = false;
                            total_forward -= 1;
                            final_close_blocked_turn_retry_applied += 1;
                            used_opened_wait_guided_step = true;
                        }
                        else
                        {
                            final_close_blocked_turn_retry_no_turn += 1;
                        }
                    }
                }
                if (blocked &&
                    moved &&
                    opened_wait_guided_blocked_retry_enabled &&
                    opened_wait_guided_blocked_retry_budget > 0 &&
                    (opened_wait_guided_follow ||
                     opened_wait_priority ||
                     requester_corridor_blocked_retry_eligible) &&
                    prev_state.location != candidate.goal_location)
                {
                    const int observed_timestep =
                        env.system_timestep > 0
                            ? env.system_timestep
                            : env.curr_timestep;
                    const bool retry_window_ready =
                        observed_timestep >=
                        opened_wait_guided_blocked_retry_start_timestep;
                    bool retry_scope_ready = retry_window_ready;
                    LargeInstanceTaskFrontierInfo retry_info;
                    if (retry_scope_ready &&
                        (opened_wait_guided_blocked_retry_final_leg_only ||
                         opened_wait_guided_blocked_retry_min_distance >= 0))
                    {
                        retry_info =
                            large_instance_task_frontier_info(
                                env,
                                candidate.agent_id,
                                prev_state);
                        if (opened_wait_guided_blocked_retry_final_leg_only &&
                            !retry_info.final_leg)
                        {
                            retry_scope_ready = false;
                            opened_frontier_wait_guided_blocked_retry_rejected_final_leg +=
                                1;
                        }
                        if (retry_scope_ready &&
                            opened_wait_guided_blocked_retry_min_distance >= 0 &&
                            retry_info.distance_to_next <
                                opened_wait_guided_blocked_retry_min_distance)
                        {
                            retry_scope_ready = false;
                            opened_frontier_wait_guided_blocked_retry_rejected_distance +=
                                1;
                        }
                    }
                    if (!retry_window_ready)
                    {
                        opened_frontier_wait_guided_blocked_retry_rejected_window +=
                            1;
                    }
                    if (retry_scope_ready)
                    {
                        opened_frontier_wait_guided_blocked_retry_attempts += 1;
                        if (requester_corridor_blocked_retry_eligible)
                        {
                            opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts +=
                                1;
                            if (active_requester_corridor_eta_ready)
                            {
                                opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts +=
                                    1;
                            }
                        }
                        opened_wait_guided_blocked_retry_budget -= 1;
                        const LargeInstancePreferredStep retry_step =
                            choose_large_instance_guided_step(
                                prev_state, candidate.goal_location, env, true);
                        if (retry_step.has_target &&
                            retry_step.action != Action::W &&
                            retry_step.action != Action::FW)
                        {
                            action = retry_step.action;
                            intended_location = retry_step.target_location;
                            has_intended_location =
                                intended_location != prev_state.location;
                            candidate_next =
                                rollout_next_state_simple(prev_state, action, env);
                            blocked = false;
                            total_forward -= 1;
                            opened_frontier_wait_guided_actions += 1;
                            opened_frontier_wait_guided_blocked_retry_actions += 1;
                            if (requester_corridor_blocked_retry_eligible)
                            {
                                opened_frontier_wait_guided_blocked_retry_requester_corridor_actions +=
                                    1;
                                if (active_requester_corridor_eta_ready)
                                {
                                    opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions +=
                                        1;
                                }
                            }
                            if (opened_wait_guided_follow)
                                opened_frontier_wait_guided_follow_actions += 1;
                            used_opened_wait_guided_step = true;
                        }
                    }
                }
                if (iron_blocked_hotspot_diagnostics.enabled && initial_blocked)
                {
                    const LargeInstanceTaskFrontierInfo requester_info =
                        large_instance_task_frontier_info(
                            env,
                            candidate.agent_id,
                            prev_state);
                    record_iron_blocked_hotspot(
                        env,
                        iron_blocked_hotspot_diagnostics,
                        step,
                        prev_state.location,
                        initial_target_location,
                        blocked,
                        !moved,
                        initial_reserved_blocked,
                        initial_reverse_edge_blocked,
                        initial_occupied,
                        initial_blocker_action_assigned,
                        requester_info);
                }
                if (blocked)
                {
                    iron_final_leg_flow_blocked_forward = true;
                    action = Action::W;
                    candidate_next =
                        rollout_next_state_simple(prev_state, Action::W, env);
                    total_blocked_forward += 1;
                }
                else if (action == Action::FW)
                {
                    reserved_locations.erase(prev_state.location);
                    occupant_by_location.erase(prev_state.location);
                    reserved_locations.insert(candidate_next.location);
                    occupant_by_location[candidate_next.location] = candidate.agent_id;
                    accepted_edges.emplace(prev_state.location, candidate_next.location);
                }
            }

            if (iron_final_leg_flow_candidate)
            {
                record_iron_final_leg_flow_selected(
                    iron_final_leg_flow_diagnostics,
                    iron_final_leg_flow_info,
                    used_batched_guided_step,
                    used_opened_wait_guided_step);
                record_iron_final_leg_flow_action(
                    iron_final_leg_flow_diagnostics,
                    iron_final_leg_flow_info,
                    action,
                    iron_final_leg_flow_blocked_forward);
            }
            if (iron_route_commitment_diagnostics.enabled)
            {
                const LargeInstanceTaskFrontierInfo route_commitment_info =
                    iron_final_leg_flow_candidate
                        ? iron_final_leg_flow_info
                        : large_instance_task_frontier_info(
                              env,
                              candidate.agent_id,
                              prev_state);
                record_iron_bounded_route_commitment(
                    env,
                    iron_route_commitment_diagnostics,
                    step,
                    candidate,
                    route_commitment_info,
                    prev_state,
                    action,
                    has_intended_location,
                    intended_location,
                    reserved_locations,
                    accepted_edges,
                    occupant_by_location);
            }

            if (action != Action::W)
            {
                total_actionful += 1;
                if (candidate.task_frontier_handoff &&
                    candidate.task_frontier_two_leg_first_at_next)
                {
                    task_frontier_two_leg_first_at_next_actionful += 1;
                    if (candidate.task_frontier_origin_bucket ==
                        kFreshHandoffOriginCarryover)
                    {
                        task_frontier_two_leg_first_at_next_origin_carryover_actionful +=
                            1;
                        if (candidate.task_frontier_carryover_age <= 2)
                        {
                            task_frontier_two_leg_first_at_next_origin_carryover_age_le2_actionful +=
                                1;
                            if (candidate.task_frontier_previous_origin_bucket ==
                                kFreshHandoffOriginCarryover)
                            {
                                task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_actionful +=
                                    1;
                            }
                            else if (
                                candidate.task_frontier_previous_origin_bucket ==
                                kFreshHandoffOriginDirectBypass)
                            {
                                task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_actionful +=
                                    1;
                            }
                        }
                    }
                    else if (
                        candidate.task_frontier_origin_bucket ==
                        kFreshHandoffOriginDirectBypass)
                    {
                        task_frontier_two_leg_first_at_next_origin_direct_bypass_actionful +=
                            1;
                    }
                }
                if (candidate.agent_id >= 0 &&
                    candidate.agent_id <
                        static_cast<int>(opened_wait_priority_agent.size()) &&
                    opened_wait_priority_agent[candidate.agent_id])
                {
                    opened_frontier_wait_actions += 1;
                }
                if (candidate.task_frontier_handoff ||
                    (task_frontier_continuation_enabled &&
                     large_instance_candidate_uses_simulated_task_frontier(
                         env, candidate, simulated_task_indices)))
                {
                    task_frontier_continuation_actions += 1;
                }
            }
            else if (candidate.task_frontier_handoff &&
                     candidate.task_frontier_two_leg_first_at_next)
            {
                task_frontier_two_leg_first_at_next_wait += 1;
                if (candidate.task_frontier_origin_bucket ==
                    kFreshHandoffOriginCarryover)
                {
                    task_frontier_two_leg_first_at_next_origin_carryover_wait += 1;
                    if (candidate.task_frontier_carryover_age <= 2)
                    {
                        if (candidate.task_frontier_previous_origin_bucket ==
                            kFreshHandoffOriginCarryover)
                        {
                            task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_wait +=
                                1;
                        }
                        else if (
                            candidate.task_frontier_previous_origin_bucket ==
                            kFreshHandoffOriginDirectBypass)
                        {
                            task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_wait +=
                                1;
                        }
                    }
                }
                else if (candidate.task_frontier_origin_bucket ==
                         kFreshHandoffOriginDirectBypass)
                {
                    task_frontier_two_leg_first_at_next_origin_direct_bypass_wait +=
                        1;
                }
            }
            if (action == Action::FW && candidate.task_frontier_handoff &&
                candidate.task_frontier_two_leg_first_at_next)
            {
                task_frontier_two_leg_first_at_next_forward += 1;
                if (candidate.task_frontier_origin_bucket ==
                    kFreshHandoffOriginCarryover)
                {
                    task_frontier_two_leg_first_at_next_origin_carryover_forward +=
                        1;
                    if (candidate.task_frontier_carryover_age <= 2)
                    {
                        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_forward +=
                            1;
                        if (candidate.task_frontier_previous_origin_bucket ==
                            kFreshHandoffOriginCarryover)
                        {
                            task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_forward +=
                                1;
                        }
                        else if (
                            candidate.task_frontier_previous_origin_bucket ==
                            kFreshHandoffOriginDirectBypass)
                        {
                            task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_forward +=
                                1;
                        }
                    }
                }
                else if (candidate.task_frontier_origin_bucket ==
                         kFreshHandoffOriginDirectBypass)
                {
                    task_frontier_two_leg_first_at_next_origin_direct_bypass_forward +=
                        1;
                }
            }
            else if ((action == Action::CR || action == Action::CCR) &&
                     candidate.task_frontier_handoff &&
                     candidate.task_frontier_two_leg_first_at_next)
            {
                if (action == Action::CR)
                    task_frontier_two_leg_first_at_next_turn_cr += 1;
                else
                    task_frontier_two_leg_first_at_next_turn_ccr += 1;
                if (candidate.task_frontier_origin_bucket ==
                    kFreshHandoffOriginCarryover)
                {
                    if (action == Action::CR)
                        task_frontier_two_leg_first_at_next_origin_carryover_turn_cr +=
                            1;
                    else
                        task_frontier_two_leg_first_at_next_origin_carryover_turn_ccr +=
                            1;
                    if (candidate.task_frontier_carryover_age <= 2)
                    {
                        if (candidate.task_frontier_previous_origin_bucket ==
                            kFreshHandoffOriginCarryover)
                        {
                            if (action == Action::CR)
                            {
                                task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_cr +=
                                    1;
                            }
                            else
                            {
                                task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_ccr +=
                                    1;
                            }
                        }
                        else if (
                            candidate.task_frontier_previous_origin_bucket ==
                            kFreshHandoffOriginDirectBypass)
                        {
                            if (action == Action::CR)
                            {
                                task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_cr +=
                                    1;
                            }
                            else
                            {
                                task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_ccr +=
                                    1;
                            }
                        }
                    }
                }
                else if (candidate.task_frontier_origin_bucket ==
                         kFreshHandoffOriginDirectBypass)
                {
                    if (action == Action::CR)
                        task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_cr +=
                            1;
                    else
                        task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_ccr +=
                            1;
                }
            }
            if (action != Action::W &&
                opened_wait_guided_follow_enabled &&
                candidate.agent_id >= 0 &&
                candidate.agent_id <
                    static_cast<int>(
                        opened_wait_guided_rollout_follow_agent.size()) &&
                used_opened_wait_guided_step)
            {
                opened_wait_guided_rollout_follow_agent[candidate.agent_id] = 1;
                record_large_instance_opened_wait_guided_follow(
                    env, candidate.agent_id, candidate.goal_location);
            }
            emit_large_instance_planner_agent_trace(
                env,
                candidate.agent_id,
                "planned_action",
                step,
                candidate.goal_location,
                &prev_state,
                action);
            plan.actions[candidate.agent_id][step] = action;
            next_states[candidate.agent_id] = candidate_next;
            action_assigned[candidate.agent_id] = 1;
        }

        simulated_states.swap(next_states);
        emit_large_instance_bounded_step_trace(
            env,
            step,
            simulated_states,
            plan.actions,
            action_assigned,
            total_actionful,
            total_forward,
            total_blocked_forward);
    }

    emit_iron_blocked_hotspot_diagnostics_if_due(
        env,
        iron_blocked_hotspot_diagnostics,
        horizon,
        total_selected,
        total_forward,
        total_blocked_forward);
    emit_iron_final_leg_flow_diagnostics_if_due(
        env,
        iron_final_leg_flow_diagnostics,
        horizon,
        total_selected,
        total_forward,
        total_blocked_forward);
    emit_iron_bounded_route_commitment_diagnostics_if_due(
        env,
        iron_route_commitment_diagnostics,
        horizon,
        total_selected,
        total_forward,
        total_blocked_forward);

    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_active_cap", active_cap);
    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_horizon", horizon);
    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_selected", total_selected);
    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_actionful", total_actionful);
    LORR_PROFILE_ADD("combined.planner.huge_instance_bounded_forward", total_forward);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_blocked_forward",
        total_blocked_forward);
    if (iron_completion_yield_select_stats.invocations > 0)
    {
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_invocations",
            iron_completion_yield_select_stats.invocations);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_candidates",
            iron_completion_yield_select_stats.candidates);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_kept",
            iron_completion_yield_select_stats.kept);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_reached",
            iron_completion_yield_select_stats.reached);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_blocked",
            iron_completion_yield_select_stats.blocked);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_clear_forward",
            iron_completion_yield_select_stats.clear_forward);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_turns",
            iron_completion_yield_select_stats.turns);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_waits",
            iron_completion_yield_select_stats.waits);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_final_leg",
            iron_completion_yield_select_stats.final_leg);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_close_to_next",
            iron_completion_yield_select_stats.close_to_next);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_opened_wait",
            iron_completion_yield_select_stats.opened_wait);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_two_leg",
            iron_completion_yield_select_stats.two_leg);
        LORR_PROFILE_ADD(
            "combined.planner.iron_completion_yield_select_progress_sum",
            iron_completion_yield_select_stats.progress_sum);
    }
    if (iron_executable_frontier_select_stats.invocations > 0)
    {
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_invocations",
            iron_executable_frontier_select_stats.invocations);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_candidates",
            iron_executable_frontier_select_stats.candidates);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_kept",
            iron_executable_frontier_select_stats.kept);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_clear_forward",
            iron_executable_frontier_select_stats.clear_forward);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_occupied_forward",
            iron_executable_frontier_select_stats.occupied_forward);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_turn",
            iron_executable_frontier_select_stats.turn);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_wait",
            iron_executable_frontier_select_stats.wait);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_final_leg",
            iron_executable_frontier_select_stats.final_leg);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_close_to_next",
            iron_executable_frontier_select_stats.close_to_next);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_opened_wait",
            iron_executable_frontier_select_stats.opened_wait);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_two_leg",
            iron_executable_frontier_select_stats.two_leg);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_paired_yield_candidates",
            iron_executable_frontier_select_stats.paired_yield_candidates);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_paired_yield_escape_ready",
            iron_executable_frontier_select_stats.paired_yield_escape_ready);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_frontier_select_paired_yield_turn_ready",
            iron_executable_frontier_select_stats.paired_yield_turn_ready);
    }
    if (iron_executable_commit_order_stats.invocations > 0)
    {
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_commit_order_invocations",
            iron_executable_commit_order_stats.invocations);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_commit_order_candidates",
            iron_executable_commit_order_stats.candidates);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_commit_order_clear_forward",
            iron_executable_commit_order_stats.clear_forward);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_commit_order_occupied_forward",
            iron_executable_commit_order_stats.occupied_forward);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_commit_order_reverse_edge_risk",
            iron_executable_commit_order_stats.reverse_edge_risk);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_commit_order_turn",
            iron_executable_commit_order_stats.turn);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_commit_order_wait",
            iron_executable_commit_order_stats.wait);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_commit_order_final_leg",
            iron_executable_commit_order_stats.final_leg);
        LORR_PROFILE_ADD(
            "combined.planner.iron_executable_commit_order_opened_wait",
            iron_executable_commit_order_stats.opened_wait);
    }
    if (iron_blocked_hotspot_diagnostics.enabled)
    {
        LORR_PROFILE_ADD(
            "combined.planner.iron_blocked_hotspot_initial_blocked",
            iron_blocked_hotspot_diagnostics.total);
        LORR_PROFILE_ADD(
            "combined.planner.iron_blocked_hotspot_unresolved",
            iron_blocked_hotspot_diagnostics.unresolved);
        LORR_PROFILE_ADD(
            "combined.planner.iron_blocked_hotspot_resolved_by_repair",
            iron_blocked_hotspot_diagnostics.resolved);
        LORR_PROFILE_ADD(
            "combined.planner.iron_blocked_hotspot_reserved",
            iron_blocked_hotspot_diagnostics.reserved);
        LORR_PROFILE_ADD(
            "combined.planner.iron_blocked_hotspot_reverse_edge",
            iron_blocked_hotspot_diagnostics.reverse_edge);
        LORR_PROFILE_ADD(
            "combined.planner.iron_blocked_hotspot_final_leg",
            iron_blocked_hotspot_diagnostics.final_leg);
        LORR_PROFILE_ADD(
            "combined.planner.iron_blocked_hotspot_opened_wait",
            iron_blocked_hotspot_diagnostics.opened_wait);
    }
    if (iron_final_leg_flow_diagnostics.enabled)
    {
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_flow_le32_selected",
            iron_final_leg_flow_diagnostics.buckets[0].selected);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_flow_le128_selected",
            iron_final_leg_flow_diagnostics.buckets[1].selected);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_flow_le512_selected",
            iron_final_leg_flow_diagnostics.buckets[2].selected);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_flow_gt512_selected",
            iron_final_leg_flow_diagnostics.buckets[3].selected);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_flow_gt512_wait",
            iron_final_leg_flow_diagnostics.buckets[3].wait);
    }
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_idle_pushes",
        total_yield_stats.pushes);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_idle_rotations",
        total_yield_stats.rotations);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_forced_local_moves",
        total_yield_stats.forced_moves);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_active_yields",
        total_yield_stats.active_yields);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_local_reservations",
        total_yield_stats.local_reservations);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_yield_chain_successes",
        total_yield_stats.chain_successes);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_yield_chain_failures",
        total_yield_stats.chain_failures);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_pre_yield_attempts",
        total_yield_stats.pre_yield_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_pre_yield_successes",
        total_yield_stats.pre_yield_successes);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_pre_yield_failures",
        total_yield_stats.pre_yield_failures);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_critical_requester_attempts",
        total_yield_stats.critical_requester_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_critical_requester_successes",
        total_yield_stats.critical_requester_successes);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_noncritical_yield_skips",
        total_yield_stats.noncritical_yield_skips);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_noncritical_progress_gate_rejects",
        noncritical_local_yield_progress_gate_rejects);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_noncritical_progress_fallback_uses",
        noncritical_local_yield_progress_fallback_uses);
    if (iron_final_leg_local_repair_band_enabled)
    {
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_local_repair_band_candidates",
            iron_final_leg_local_repair_band_candidates);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_local_repair_band_attempts",
            iron_final_leg_local_repair_band_attempts);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_local_repair_band_applied",
            iron_final_leg_local_repair_band_applied);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_local_repair_band_blocked_candidates",
            iron_final_leg_local_repair_band_blocked_candidates);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_local_repair_band_budget_exhausted",
            iron_final_leg_local_repair_band_budget_exhausted);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_local_repair_band_rejected_window",
            iron_final_leg_local_repair_band_rejected_window);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_local_repair_band_rejected_cost",
            iron_final_leg_local_repair_band_rejected_cost);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_local_repair_band_rejected_step",
            iron_final_leg_local_repair_band_rejected_step);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_local_repair_band_rejected_not_blocked",
            iron_final_leg_local_repair_band_rejected_not_blocked);
        if (iron_final_leg_local_repair_band_stdout)
        {
            std::cout << "[LORR_IRON_FINAL_LEG_LOCAL_REPAIR_BAND]"
                      << " candidates="
                      << iron_final_leg_local_repair_band_candidates
                      << " attempts="
                      << iron_final_leg_local_repair_band_attempts
                      << " applied="
                      << iron_final_leg_local_repair_band_applied
                      << " blocked_candidates="
                      << iron_final_leg_local_repair_band_blocked_candidates
                      << " budget_exhausted="
                      << iron_final_leg_local_repair_band_budget_exhausted
                      << " rejected_window="
                      << iron_final_leg_local_repair_band_rejected_window
                      << " rejected_cost="
                      << iron_final_leg_local_repair_band_rejected_cost
                      << " rejected_step="
                      << iron_final_leg_local_repair_band_rejected_step
                      << " rejected_not_blocked="
                      << iron_final_leg_local_repair_band_rejected_not_blocked
                      << " budget_per_step="
                      << iron_final_leg_local_repair_band_budget_per_step
                      << " max_total_cost="
                      << iron_final_leg_local_repair_band_max_total_cost
                      << " chain_depth="
                      << iron_final_leg_local_repair_band_chain_depth
                      << std::endl;
        }
    }
    if (iron_final_leg_blocked_yield_band_enabled)
    {
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_blocked_yield_band_candidates",
            iron_final_leg_blocked_yield_band_candidates);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_blocked_yield_band_attempts",
            iron_final_leg_blocked_yield_band_attempts);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_blocked_yield_band_successes",
            iron_final_leg_blocked_yield_band_successes);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_blocked_yield_band_failures",
            iron_final_leg_blocked_yield_band_failures);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_blocked_yield_band_budget_exhausted",
            iron_final_leg_blocked_yield_band_budget_exhausted);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_blocked_yield_band_rejected_window",
            iron_final_leg_blocked_yield_band_rejected_window);
        LORR_PROFILE_ADD(
            "combined.planner.iron_final_leg_blocked_yield_band_rejected_distance",
            iron_final_leg_blocked_yield_band_rejected_distance);
        if (iron_final_leg_blocked_yield_band_stdout)
        {
            std::cout << "[LORR_IRON_FINAL_LEG_BLOCKED_YIELD_BAND]"
                      << " candidates="
                      << iron_final_leg_blocked_yield_band_candidates
                      << " attempts="
                      << iron_final_leg_blocked_yield_band_attempts
                      << " successes="
                      << iron_final_leg_blocked_yield_band_successes
                      << " failures="
                      << iron_final_leg_blocked_yield_band_failures
                      << " budget_exhausted="
                      << iron_final_leg_blocked_yield_band_budget_exhausted
                      << " rejected_window="
                      << iron_final_leg_blocked_yield_band_rejected_window
                      << " rejected_distance="
                      << iron_final_leg_blocked_yield_band_rejected_distance
                      << " budget_per_step="
                      << iron_final_leg_blocked_yield_band_budget_per_step
                      << " max_distance="
                      << iron_final_leg_blocked_yield_band_max_distance
                      << " chain_depth="
                      << iron_final_leg_blocked_yield_band_chain_depth
                      << std::endl;
        }
    }
    if (huge_instance_planner_final_close_filter_distance_override >= 0)
    {
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_distance",
            huge_instance_planner_final_close_filter_distance_override);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_candidates",
            final_close_filter_candidates);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_kept",
            final_close_filter_kept);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_requester_kept",
            final_close_filter_requester_kept);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_neighbor_radius",
            huge_instance_planner_final_close_filter_neighbor_radius_override);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_neighbor_kept",
            final_close_filter_neighbor_kept);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_dependency_depth",
            huge_instance_planner_final_close_filter_dependency_depth_override);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_dependency_kept",
            final_close_filter_dependency_kept);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_max_kept",
            huge_instance_planner_final_close_filter_max_kept_override);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_max_kept_dropped",
            final_close_filter_max_kept_dropped);
        if (huge_instance_planner_final_close_require_blocked_override > 0)
        {
            LORR_PROFILE_ADD(
                "combined.planner.huge_instance_bounded_final_close_filter_require_blocked_candidates",
                final_close_filter_require_blocked_candidates);
            LORR_PROFILE_ADD(
                "combined.planner.huge_instance_bounded_final_close_filter_require_blocked_kept",
                final_close_filter_require_blocked_kept);
            LORR_PROFILE_ADD(
                "combined.planner.huge_instance_bounded_final_close_filter_require_blocked_rejected",
                final_close_filter_require_blocked_rejected);
        }
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_final_close_filter_removed",
            final_close_filter_removed);
        if (total_selected == 0)
        {
            LORR_PROFILE_COUNT(
                "combined.planner.huge_instance_bounded_final_close_filter_rejected_empty");
            return false;
        }
    }
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_agents",
        total_yield_stats.requester_corridor_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_reservations",
        total_yield_stats.requester_corridor_reservations);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_agents",
        total_yield_stats.requester_corridor_contract_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_reservations",
        total_yield_stats.requester_corridor_contract_reservations);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_eta_ready_agents",
        total_yield_stats.requester_corridor_contract_eta_ready_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_deadend_agents",
        total_yield_stats.requester_corridor_contract_deadend_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_requester_corridor_contract_deferred",
        total_yield_stats.requester_corridor_contract_deferred);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_proactive_requester_candidates",
        total_yield_stats.proactive_requester_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_proactive_requester_corridors",
        total_yield_stats.proactive_requester_corridors);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_proactive_requester_active_limit_skips",
        total_yield_stats.proactive_requester_active_limit_skips);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_task_frontier_simulated_advances",
        task_frontier_simulated_advances);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_task_frontier_continuation_actions",
        task_frontier_continuation_actions);
    if (task_frontier_continuation_assignment_guard_stats.enabled)
    {
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_active_assignments",
            task_frontier_continuation_assignment_guard_stats
                .active_assignments);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_final_leg_assignments",
            task_frontier_continuation_assignment_guard_stats
                .final_leg_assignments);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_final_leg_pct",
            task_frontier_continuation_assignment_guard_stats.final_leg_pct);
        LORR_PROFILE_ADD(
            "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_min_active_required",
            task_frontier_continuation_assignment_guard_stats
                .min_active_required);
        if (task_frontier_continuation_assignment_guard_stats
                .disabled_continuation)
        {
            LORR_PROFILE_COUNT(
                "combined.planner.huge_instance_bounded_task_frontier_continuation_guard_disabled");
        }
    }
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_agents",
        opened_wait_summary.agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_ready_agents",
        opened_wait_summary.ready_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_late_final_leg_extended_agents",
        opened_wait_summary.late_final_leg_extended_agents);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_selected",
        opened_frontier_wait_selected);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_actions",
        opened_frontier_wait_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_actions",
        opened_frontier_wait_guided_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_deadend_actions",
        opened_frontier_wait_guided_deadend_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_follow_selected",
        opened_frontier_wait_guided_follow_selected);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_follow_actions",
        opened_frontier_wait_guided_follow_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_attempts",
        opened_frontier_wait_guided_blocked_retry_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_actions",
        opened_frontier_wait_guided_blocked_retry_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts",
        opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_actions",
        opened_frontier_wait_guided_blocked_retry_requester_corridor_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts",
        opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions",
        opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_rejected_window",
        opened_frontier_wait_guided_blocked_retry_rejected_window);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_rejected_final_leg",
        opened_frontier_wait_guided_blocked_retry_rejected_final_leg);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_opened_frontier_wait_guided_blocked_retry_rejected_distance",
        opened_frontier_wait_guided_blocked_retry_rejected_distance);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_dynamic_blocked_final_leg",
        final_close_dynamic_blocked_final_leg);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_dynamic_blocked_reserved",
        final_close_dynamic_blocked_reserved);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_dynamic_blocked_edge",
        final_close_dynamic_blocked_edge);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_dynamic_blocked_occupied",
        final_close_dynamic_blocked_occupied);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_dynamic_blocked_action_assigned",
        final_close_dynamic_blocked_action_assigned);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_blocked_turn_retry_rejected_window",
        final_close_blocked_turn_retry_rejected_window);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_blocked_turn_retry_rejected_scope",
        final_close_blocked_turn_retry_rejected_scope);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_blocked_turn_retry_attempts",
        final_close_blocked_turn_retry_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_blocked_turn_retry_applied",
        final_close_blocked_turn_retry_applied);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_blocked_turn_retry_no_turn",
        final_close_blocked_turn_retry_no_turn);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_blocked_wait_defer_rejected_window",
        final_close_blocked_wait_defer_rejected_window);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_blocked_wait_defer_rejected_scope",
        final_close_blocked_wait_defer_rejected_scope);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_blocked_wait_defer_budget_exhausted",
        final_close_blocked_wait_defer_budget_exhausted);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_final_close_blocked_wait_defer_applied",
        final_close_blocked_wait_defer_applied);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_two_leg_direct_bypass_forward_steer_attempts",
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_two_leg_direct_bypass_forward_steer_applied",
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_applied);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_two_leg_direct_bypass_forward_steer_rejected",
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_two_leg_direct_bypass_forward_steer_rejected_distance",
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_two_leg_direct_bypass_forward_steer_rejected_blocked",
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_blocked);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_two_leg_direct_bypass_forward_steer_rejected_guided",
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_guided);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_two_leg_direct_bypass_u_turn_countersteer_attempts",
        task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_attempts);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_two_leg_direct_bypass_u_turn_countersteer_applied",
        task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_applied);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_two_leg_direct_bypass_u_turn_countersteer_rejected_side",
        task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_rejected_side);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_final_leg_repair_gpu_action_available",
        final_leg_repair_gpu_action_available);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_final_leg_repair_gpu_action_applied",
        final_leg_repair_gpu_action_applied);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_final_leg_repair_gpu_action_budget_exhausted",
        final_leg_repair_gpu_action_budget_exhausted);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_final_leg_repair_gpu_action_rejected_not_blocked",
        final_leg_repair_gpu_action_rejected_not_blocked);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_final_leg_repair_gpu_action_rejected_not_stalled",
        final_leg_repair_gpu_action_rejected_not_stalled);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_final_leg_repair_gpu_action_rejected_invalid",
        final_leg_repair_gpu_action_rejected_invalid);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_final_leg_repair_gpu_action_rejected_blocked",
        final_leg_repair_gpu_action_rejected_blocked);
    external_planner_diagnostics_accumulator.huge_bounded_invocations += 1;
    external_planner_diagnostics_accumulator.huge_bounded_selected += total_selected;
    external_planner_diagnostics_accumulator.huge_bounded_actionful += total_actionful;
    external_planner_diagnostics_accumulator.huge_bounded_forward += total_forward;
    external_planner_diagnostics_accumulator.huge_bounded_blocked_forward +=
        total_blocked_forward;
    external_planner_diagnostics_accumulator.huge_bounded_idle_pushes +=
        total_yield_stats.pushes;
    external_planner_diagnostics_accumulator.huge_bounded_idle_rotations +=
        total_yield_stats.rotations;
    external_planner_diagnostics_accumulator.huge_bounded_forced_local_moves +=
        total_yield_stats.forced_moves;
    external_planner_diagnostics_accumulator.huge_bounded_active_yields +=
        total_yield_stats.active_yields;
    external_planner_diagnostics_accumulator.huge_bounded_local_reservations +=
        total_yield_stats.local_reservations;
    external_planner_diagnostics_accumulator.huge_bounded_yield_chain_successes +=
        total_yield_stats.chain_successes;
    external_planner_diagnostics_accumulator.huge_bounded_yield_chain_failures +=
        total_yield_stats.chain_failures;
    external_planner_diagnostics_accumulator.huge_bounded_pre_yield_attempts +=
        total_yield_stats.pre_yield_attempts;
    external_planner_diagnostics_accumulator.huge_bounded_pre_yield_successes +=
        total_yield_stats.pre_yield_successes;
    external_planner_diagnostics_accumulator.huge_bounded_pre_yield_failures +=
        total_yield_stats.pre_yield_failures;
    external_planner_diagnostics_accumulator.huge_bounded_critical_requester_attempts +=
        total_yield_stats.critical_requester_attempts;
    external_planner_diagnostics_accumulator.huge_bounded_critical_requester_successes +=
        total_yield_stats.critical_requester_successes;
    external_planner_diagnostics_accumulator.huge_bounded_noncritical_yield_skips +=
        total_yield_stats.noncritical_yield_skips;
    external_planner_diagnostics_accumulator
        .huge_bounded_noncritical_progress_gate_rejects +=
        noncritical_local_yield_progress_gate_rejects;
    external_planner_diagnostics_accumulator
        .huge_bounded_noncritical_progress_fallback_uses +=
        noncritical_local_yield_progress_fallback_uses;
    external_planner_diagnostics_accumulator.huge_bounded_requester_corridor_agents +=
        total_yield_stats.requester_corridor_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_reservations +=
        total_yield_stats.requester_corridor_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_agents +=
        total_yield_stats.requester_corridor_contract_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_reservations +=
        total_yield_stats.requester_corridor_contract_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_eta_ready_agents +=
        total_yield_stats.requester_corridor_contract_eta_ready_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_deadend_agents +=
        total_yield_stats.requester_corridor_contract_deadend_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_requester_corridor_contract_deferred +=
        total_yield_stats.requester_corridor_contract_deferred;
    external_planner_diagnostics_accumulator
        .huge_bounded_proactive_requester_candidates +=
        total_yield_stats.proactive_requester_candidates;
    external_planner_diagnostics_accumulator
        .huge_bounded_proactive_requester_corridors +=
        total_yield_stats.proactive_requester_corridors;
    external_planner_diagnostics_accumulator
        .huge_bounded_proactive_requester_active_limit_skips +=
        total_yield_stats.proactive_requester_active_limit_skips;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_simulated_advances +=
        task_frontier_simulated_advances;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_continuation_actions +=
        task_frontier_continuation_actions;
    if (task_frontier_continuation_assignment_guard_stats.enabled)
    {
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_checks += 1;
        if (task_frontier_continuation_assignment_guard_stats
                .disabled_continuation)
        {
            external_planner_diagnostics_accumulator
                .huge_bounded_task_frontier_continuation_guard_disabled += 1;
        }
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_active_assignment_sum +=
            task_frontier_continuation_assignment_guard_stats
                .active_assignments;
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_final_leg_assignment_sum +=
            task_frontier_continuation_assignment_guard_stats
                .final_leg_assignments;
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_final_leg_pct_sum +=
            task_frontier_continuation_assignment_guard_stats.final_leg_pct;
        external_planner_diagnostics_accumulator
            .huge_bounded_task_frontier_continuation_guard_min_active_required_max =
            std::max<std::int64_t>(
                external_planner_diagnostics_accumulator
                    .huge_bounded_task_frontier_continuation_guard_min_active_required_max,
                task_frontier_continuation_assignment_guard_stats
                    .min_active_required);
    }
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_selected +=
        task_frontier_two_leg_first_at_next_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_actionful +=
        task_frontier_two_leg_first_at_next_actionful;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_forward +=
        task_frontier_two_leg_first_at_next_forward;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_selected +=
        task_frontier_two_leg_first_at_next_origin_carryover_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_actionful +=
        task_frontier_two_leg_first_at_next_origin_carryover_actionful;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_forward +=
        task_frontier_two_leg_first_at_next_origin_carryover_forward;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_selected +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_actionful +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_actionful;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_forward +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_forward;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_selected +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_actionful +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_actionful;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_forward +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_forward;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_selected +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_actionful +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_actionful;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_forward +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_forward;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_selected +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_actionful +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_actionful;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_forward +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_forward;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_wait +=
        task_frontier_two_leg_first_at_next_wait;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_turn_cr +=
        task_frontier_two_leg_first_at_next_turn_cr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_turn_ccr +=
        task_frontier_two_leg_first_at_next_turn_ccr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_wait +=
        task_frontier_two_leg_first_at_next_origin_carryover_wait;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_turn_cr +=
        task_frontier_two_leg_first_at_next_origin_carryover_turn_cr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_turn_ccr +=
        task_frontier_two_leg_first_at_next_origin_carryover_turn_ccr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_wait +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_wait;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_cr +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_cr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_ccr +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_turn_ccr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_attempts +=
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_attempts;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_applied +=
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_applied;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected +=
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance +=
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_distance;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_blocked +=
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_blocked;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_guided +=
        task_frontier_two_leg_first_at_next_direct_bypass_forward_steer_rejected_guided;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_attempts +=
        task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_attempts;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_applied +=
        task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_applied;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_rejected_side +=
        task_frontier_two_leg_first_at_next_direct_bypass_u_turn_countersteer_rejected_side;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_wait +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_wait;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_cr +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_cr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_ccr +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_turn_ccr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_wait +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_wait;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_cr +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_cr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_ccr +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_turn_ccr;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_yield_assisted +=
        task_frontier_two_leg_first_at_next_yield_assisted;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_pre_yield_successes +=
        task_frontier_two_leg_first_at_next_pre_yield_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_chain_successes +=
        task_frontier_two_leg_first_at_next_chain_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_local_reservations +=
        task_frontier_two_leg_first_at_next_local_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_requester_corridor_reservations +=
        task_frontier_two_leg_first_at_next_requester_corridor_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_yield_assisted +=
        task_frontier_two_leg_first_at_next_origin_carryover_yield_assisted;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_pre_yield_successes +=
        task_frontier_two_leg_first_at_next_origin_carryover_pre_yield_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_chain_successes +=
        task_frontier_two_leg_first_at_next_origin_carryover_chain_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_local_reservations +=
        task_frontier_two_leg_first_at_next_origin_carryover_local_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_requester_corridor_reservations +=
        task_frontier_two_leg_first_at_next_origin_carryover_requester_corridor_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_yield_assisted +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_yield_assisted;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_pre_yield_successes +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_pre_yield_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_chain_successes +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_chain_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_local_reservations +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_local_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_direct_bypass_requester_corridor_reservations +=
        task_frontier_two_leg_first_at_next_origin_direct_bypass_requester_corridor_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_yield_assisted +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_yield_assisted;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_pre_yield_successes +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_pre_yield_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_chain_successes +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_chain_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_local_reservations +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_local_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_requester_corridor_reservations +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_carryover_requester_corridor_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_yield_assisted +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_yield_assisted;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_pre_yield_successes +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_pre_yield_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_chain_successes +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_chain_successes;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_local_reservations +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_local_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_requester_corridor_reservations +=
        task_frontier_two_leg_first_at_next_origin_carryover_age_le2_prev_origin_direct_bypass_requester_corridor_reservations;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_agents +=
        opened_wait_summary.agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_ready_agents +=
        opened_wait_summary.ready_agents;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_selected +=
        opened_frontier_wait_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_actions +=
        opened_frontier_wait_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_actions +=
        opened_frontier_wait_guided_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_deadend_actions +=
        opened_frontier_wait_guided_deadend_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_follow_selected +=
        opened_frontier_wait_guided_follow_selected;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_follow_actions +=
        opened_frontier_wait_guided_follow_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_attempts +=
        opened_frontier_wait_guided_blocked_retry_attempts;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_actions +=
        opened_frontier_wait_guided_blocked_retry_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts +=
        opened_frontier_wait_guided_blocked_retry_requester_corridor_attempts;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_actions +=
        opened_frontier_wait_guided_blocked_retry_requester_corridor_actions;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts +=
        opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_attempts;
    external_planner_diagnostics_accumulator
        .huge_bounded_opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions +=
        opened_frontier_wait_guided_blocked_retry_requester_corridor_eta_ready_actions;
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_early_final_leg_owner_candidates",
        total_yield_stats.early_final_leg_owner_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_early_final_leg_owner_corridors",
        total_yield_stats.early_final_leg_owner_corridors);
    LORR_PROFILE_ADD(
        "combined.planner.huge_instance_bounded_early_final_leg_owner_active_limit_skips",
        total_yield_stats.early_final_leg_owner_active_limit_skips);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_candidates",
        iron_owner_group_rhpp_total_stats.candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_blocked_candidates",
        iron_owner_group_rhpp_total_stats.blocked_candidates);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_attempted_clusters",
        iron_owner_group_rhpp_total_stats.attempted_clusters);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_solver_failures",
        iron_owner_group_rhpp_total_stats.solver_failures);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_no_gain",
        iron_owner_group_rhpp_total_stats.no_gain);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_applied_clusters",
        iron_owner_group_rhpp_total_stats.applied_clusters);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_applied_agents",
        iron_owner_group_rhpp_total_stats.applied_agents);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_accepted_forward_gain",
        iron_owner_group_rhpp_total_stats.accepted_forward_gain);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_actionful_gain",
        iron_owner_group_rhpp_total_stats.actionful_gain);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_forward_actions",
        iron_owner_group_rhpp_total_stats.forward_actions);
    LORR_PROFILE_ADD(
        "combined.planner.iron_bounded_owner_group_rhpp_skipped_assigned",
        iron_owner_group_rhpp_total_stats.skipped_assigned);
    external_planner_diagnostics_accumulator.huge_bounded_yield_success_pending =
        static_cast<std::int64_t>(large_instance_yield_conversion_probes.size());
    const bool quality_rejected =
        huge_instance_bounded_plan_rejected_by_quality(
            total_selected,
            total_actionful,
            total_forward,
            total_blocked_forward);
    emit_large_instance_bounded_plan_trace(
        env,
        plan.actions,
        total_selected,
        total_actionful,
        total_forward,
        total_blocked_forward,
        quality_rejected);
    if (quality_rejected)
    {
        last_huge_instance_bounded_quality_rejected = true;
        external_planner_diagnostics_accumulator.huge_bounded_quality_rejected += 1;
        LORR_PROFILE_COUNT(
            "combined.planner.huge_instance_bounded_quality_rejected");
        return false;
    }
    return true;
}
