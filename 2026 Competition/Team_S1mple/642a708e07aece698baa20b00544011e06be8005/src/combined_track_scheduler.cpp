#include "combined_track_scheduler.h"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "combined_track_cuda.h"
#include "combined_track_guidance.h"
#include "combined_track_iron_architecture.hpp"
#include "combined_track_profile.h"
#include "const.h"
#include "heuristics.h"
#include "Profile.h"
#include "scheduler.h"

namespace CombinedTrackScheduler {
namespace {

bool is_large_warehouse_instance(const SharedEnvironment& env);
bool is_iron_harvest_profile(const SharedEnvironment& env);
bool scheduler_region_candidate_default_lane_enabled(
    const SharedEnvironment& env);
int task_next_location(const Task& task);
int task_finish_location(const Task& task);
int clamp_cost_sum(int lhs, int rhs);
int estimate_task_remaining_manhattan_cost(
    const SharedEnvironment& env,
    const Task& task);
int room_portal_distance(const SharedEnvironment& env, int location);
int room_portal_component(const SharedEnvironment& env, int location);
int manhattan_distance(const SharedEnvironment& env, int lhs, int rhs);
int scheduler_observed_timestep(const SharedEnvironment& env);

std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

std::uint64_t mix_u64(std::uint64_t hash, std::uint64_t value)
{
    value += 0x9e3779b97f4a7c15ULL;
    value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
    value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
    value ^= value >> 31;
    hash ^= value + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2);
    return hash;
}

int hash_low31(std::uint64_t hash)
{
    return static_cast<int>(hash & 0x7fffffffULL);
}

int hash_high31(std::uint64_t hash)
{
    return static_cast<int>((hash >> 31) & 0x7fffffffULL);
}

struct CandidateEdge
{
    int agent_id = -1;
    int task_id = -1;
    int lower_bound = std::numeric_limits<int>::max();
    int assignment_score = std::numeric_limits<int>::max();
    int congestion_penalty = 0;
    int agent_regret = 0;
    int task_exclusivity = 0;
    int task_popularity = 0;
    int room_portal_edge_adjustment = 0;
    int room_cross_component_edge_penalty = 0;
    int room_task_age_credit = 0;
    int random_task_age_credit = 0;
    int room_portal_popularity_penalty = 0;
    bool room_portal_popularity_eligible = true;
    int random_task_popularity_penalty = 0;
    bool random_task_popularity_eligible = true;
    int room_release_priority_credit = 0;
    int warehouse_handoff_edge_penalty = 0;
};

struct RoomActiveTaskStats
{
    int active = 0;
    int opened = 0;
    int unopened = 0;
    int agent_near_portal = 0;
    int target_near_portal = 0;
    int cross_component = 0;
    int age_ge_50 = 0;
    int age_ge_100 = 0;
    int max_age = 0;
    long long age_sum = 0;
};

struct RoomPortalDistanceCacheEntry
{
    std::string map_name;
    int rows = -1;
    int cols = -1;
    std::size_t map_size = 0;
    std::vector<int> distance_to_portal;
    std::vector<int> nearest_portal;
    std::vector<int> portal_stripped_component;
    int portal_count = 0;
    int component_count = 0;
};

std::unordered_map<const SharedEnvironment*, RoomPortalDistanceCacheEntry>
    room_portal_distance_cache;

struct WarehouseAdaptiveCapState
{
    bool restricted = true;
    bool saturated_seen = false;
};

std::unordered_map<const SharedEnvironment*, WarehouseAdaptiveCapState>
    warehouse_adaptive_cap_state;

std::unordered_map<const SharedEnvironment*, int>
    iron_congestion_diagnostics_last_timestep;

struct IronCompletionStructuralState
{
    int last_diagnostics_timestep = -1;
    int pickup_hot_bin = -1;
    int pickup_hot_streak = 0;
    int finish_hot_bin = -1;
    int finish_hot_streak = 0;
};

std::unordered_map<const SharedEnvironment*, IronCompletionStructuralState>
    iron_completion_structural_state;

struct IronCompletionConversionSample
{
    int task_id = -1;
    int selected_timestep = 0;
    int pickup_cost = 0;
    int remaining_cost = 0;
    int total_cost = 0;
    int total_cost_bucket = 0;
    int next_index = 0;
    int task_size = 0;
};

struct IronCompletionConversionState
{
    int last_emit_timestep = -1;
    std::unordered_map<int, IronCompletionConversionSample> pending;
    long long selected_interval = 0;
    long long completed_interval = 0;
    long long expired_interval = 0;
    std::vector<int> selected_by_total_bucket = std::vector<int>(8, 0);
    std::vector<int> completed_by_total_bucket = std::vector<int>(8, 0);
    std::vector<int> expired_by_total_bucket = std::vector<int>(8, 0);
};

std::unordered_map<const SharedEnvironment*, IronCompletionConversionState>
    iron_completion_conversion_states;

struct IronAssignmentConversionSample
{
    int task_id = -1;
    int assigned_timestep = 0;
    int agent_id = -1;
    int pickup_cost = 0;
    int remaining_cost = 0;
    int total_cost = 0;
    int total_cost_bucket = 0;
    int remaining_cost_bucket = 0;
    int route_direction_bin = 8;
    int next_index = 0;
    int task_size = 0;
};

struct IronAssignmentConversionState
{
    int last_emit_timestep = -1;
    std::unordered_map<int, IronAssignmentConversionSample> pending;
    long long assigned_interval = 0;
    long long completed_interval = 0;
    long long expired_interval = 0;
    std::vector<int> assigned_by_total_bucket = std::vector<int>(8, 0);
    std::vector<int> completed_by_total_bucket = std::vector<int>(8, 0);
    std::vector<int> expired_by_total_bucket = std::vector<int>(8, 0);
    std::vector<int> assigned_by_remaining_bucket = std::vector<int>(8, 0);
    std::vector<int> completed_by_remaining_bucket = std::vector<int>(8, 0);
    std::vector<int> expired_by_remaining_bucket = std::vector<int>(8, 0);
    std::vector<int> assigned_by_direction = std::vector<int>(9, 0);
    std::vector<int> completed_by_direction = std::vector<int>(9, 0);
    std::vector<int> expired_by_direction = std::vector<int>(9, 0);
    std::vector<int> assigned_by_total_bucket_direction =
        std::vector<int>(8 * 9, 0);
    std::vector<int> completed_by_total_bucket_direction =
        std::vector<int>(8 * 9, 0);
    std::vector<int> expired_by_total_bucket_direction =
        std::vector<int>(8 * 9, 0);
};

std::unordered_map<const SharedEnvironment*, IronAssignmentConversionState>
    iron_assignment_conversion_states;

struct IronAgentCoupledCompletionState
{
    int last_emit_timestep = -1;
};

std::unordered_map<const SharedEnvironment*, IronAgentCoupledCompletionState>
    iron_agent_coupled_completion_states;

struct IronTaskHandoffDiagnosticsState
{
    int last_emit_timestep = -1;
    int last_num_task_finished = -1;
    std::vector<int> final_reached_task_by_agent;
    std::vector<int> final_reached_index_by_agent;
    std::vector<int> final_reached_location_by_agent;
    std::vector<int> final_reached_first_timestep_by_agent;
};

std::unordered_map<const SharedEnvironment*, IronTaskHandoffDiagnosticsState>
    iron_task_handoff_diagnostics_states;

struct IronActiveFinalLegLifecycleState
{
    int last_emit_timestep = -1;
    std::vector<int> task_id_by_agent;
    std::vector<int> task_index_by_agent;
    std::vector<int> target_by_agent;
    std::vector<int> first_seen_timestep_by_agent;
    std::vector<int> last_distance_by_agent;
    std::vector<int> min_distance_by_agent;
    std::vector<int> non_improving_ticks_by_agent;
};

std::unordered_map<const SharedEnvironment*, IronActiveFinalLegLifecycleState>
    iron_active_final_leg_lifecycle_states;

struct IronLowYieldActiveAssignmentDiagnosticsState
{
    int last_emit_timestep = -1;
    std::vector<int> task_id_by_agent;
    std::vector<int> task_index_by_agent;
    std::vector<int> target_by_agent;
    std::vector<int> last_distance_by_agent;
    std::vector<int> non_improving_ticks_by_agent;
};

std::unordered_map<
    const SharedEnvironment*,
    IronLowYieldActiveAssignmentDiagnosticsState>
    iron_low_yield_active_assignment_diagnostics_states;

std::unordered_map<const SharedEnvironment*, int>
    iron_assignment_diagnostics_last_timestep;

struct IronLongRunRhythmState
{
    bool initialized = false;
    bool final_interval_emitted = false;
    int next_emit_timestep = 1000;
    int last_finished = 0;
    long long completion_candidate_tasks = 0;
    long long completion_candidate_kept = 0;
    long long assignment_tasks = 0;
    long long assignment_assigned = 0;
    int last_active_task_cap = -1;
    int last_active_assignments = -1;
    int last_assignment_budget = -1;
    int last_task_pool_size = -1;
    int last_new_tasks = -1;
    int last_new_freeagents = -1;
    int last_free_agents_before = -1;
    int last_free_tasks_before = -1;
    int last_free_agents_after = -1;
    int last_free_tasks_after = -1;
};

std::unordered_map<const SharedEnvironment*, IronLongRunRhythmState>
    iron_long_run_rhythm_states;

struct IronActiveCapThroughputState
{
    bool initialized = false;
    int last_timestep = -1;
    int next_eval_timestep = -1;
    int adjustment = 0;
    int last_interval_finished = 0;
    long long interval_finished = 0;
};

std::unordered_map<const SharedEnvironment*, IronActiveCapThroughputState>
    iron_active_cap_throughput_states;

std::unordered_map<const SharedEnvironment*, int>
    iron_phase_split_active_cap_budget_timestep;

struct IronUnopenedStalledReleaseState
{
    std::vector<int> last_task_id_by_agent;
    std::vector<int> last_task_index_by_agent;
    std::vector<int> last_distance_by_agent;
    std::vector<int> stalled_calls_by_agent;
};

std::unordered_map<const SharedEnvironment*, IronUnopenedStalledReleaseState>
    iron_unopened_stalled_release_states;

std::unordered_map<const SharedEnvironment*, IronUnopenedStalledReleaseState>
    iron_final_leg_stalled_release_states;

int env_int_or_default(const char* name, int default_value)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return default_value;
    char* parse_end = nullptr;
    const long parsed = std::strtol(raw, &parse_end, 10);
    if (parse_end == raw)
        return default_value;
    return static_cast<int>(std::max<long>(
        std::numeric_limits<int>::min(),
        std::min<long>(parsed, std::numeric_limits<int>::max())));
}

int scene_agent_env_int_or_default(
    const SharedEnvironment& env,
    const std::string& suffix,
    int default_value)
{
    return CombinedTrackProfile::scene_scoped_env_int_or_default(
        env,
        suffix,
        default_value);
}

int scene_scoped_lorr_env_int_or_default(
    const SharedEnvironment& env,
    const char* global_name,
    const std::string& suffix,
    int default_value)
{
    return scene_agent_env_int_or_default(
        env,
        suffix,
        env_int_or_default(global_name, default_value));
}

bool combined_scheduler_enabled(const SharedEnvironment& env)
{
    if (CombinedTrackProfile::component_enabled(
            env,
            "LORR_COMBINED_SCHEDULER_ENABLE",
            CombinedTrackProfile::Component::Scheduler))
    {
        return true;
    }
    return CombinedTrackIronArchitecture::scheduler_enabled_by_default(env);
}

bool scheduler_benchmark_diag_enabled()
{
    const char* raw = std::getenv("LORR_ENTRY_TIMING_STDOUT");
    return raw != nullptr && raw[0] != '\0' && std::string(raw) != "0";
}

bool is_huge_instance(const SharedEnvironment& env)
{
    return env.num_of_agents >= 5000 && env.map.size() >= 1000000;
}

template <typename Env, typename = void>
struct HasSimulationTimeLimit : std::false_type
{
};

template <typename Env>
struct HasSimulationTimeLimit<
    Env,
    std::void_t<decltype(std::declval<const Env&>().simulation_time_limit)>>
    : std::true_type
{
};

template <typename Env, typename = void>
struct HasNumTaskFinished : std::false_type
{
};

template <typename Env>
struct HasNumTaskFinished<
    Env,
    std::void_t<decltype(std::declval<const Env&>().num_task_finished)>>
    : std::true_type
{
};

int positive_int_or_zero(const std::string& raw)
{
    if (raw.empty())
        return 0;
    char* parse_end = nullptr;
    const long parsed = std::strtol(raw.c_str(), &parse_end, 10);
    if (parse_end == raw.c_str() || parsed <= 0)
        return 0;
    return static_cast<int>(std::min<long>(
        parsed,
        std::numeric_limits<int>::max()));
}

int process_simulation_time_limit_or_zero()
{
    static bool initialized = false;
    static int cached_limit = 0;
    if (initialized)
        return cached_limit;
    initialized = true;

    std::ifstream input("/proc/self/cmdline", std::ios::binary);
    if (!input)
        return cached_limit;

    std::vector<std::string> args;
    std::string arg;
    while (std::getline(input, arg, '\0'))
    {
        if (!arg.empty())
            args.push_back(arg);
    }
    for (std::size_t index = 0; index < args.size(); ++index)
    {
        const std::string& token = args[index];
        if (token == "--simulationTime" || token == "-s")
        {
            if (index + 1 < args.size())
            {
                cached_limit = positive_int_or_zero(args[index + 1]);
                return cached_limit;
            }
            return cached_limit;
        }
        const std::string long_prefix = "--simulationTime=";
        if (token.rfind(long_prefix, 0) == 0)
        {
            cached_limit =
                positive_int_or_zero(token.substr(long_prefix.size()));
            return cached_limit;
        }
        const std::string short_prefix = "-s=";
        if (token.rfind(short_prefix, 0) == 0)
        {
            cached_limit =
                positive_int_or_zero(token.substr(short_prefix.size()));
            return cached_limit;
        }
    }
    return cached_limit;
}

template <typename Env>
int env_simulation_time_limit_or_zero(const Env& env)
{
    if constexpr (HasSimulationTimeLimit<Env>::value)
    {
        const int simulation_time_limit = std::max(0, env.simulation_time_limit);
        if (simulation_time_limit > 0)
            return simulation_time_limit;
        return 0;
    }
    else
    {
        (void)env;
        return 0;
    }
}

int shared_env_simulation_time_limit_or_zero(const SharedEnvironment& env)
{
    const int simulation_time_limit = env_simulation_time_limit_or_zero(env);
    if (simulation_time_limit > 0)
        return simulation_time_limit;
    return process_simulation_time_limit_or_zero();
}

template <typename Env>
int env_num_task_finished_or_negative_one(const Env& env)
{
    if constexpr (HasNumTaskFinished<Env>::value)
    {
        return std::max(0, env.num_task_finished);
    }
    else
    {
        (void)env;
        return -1;
    }
}

bool iron_harvest_short_horizon_default(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env) ||
        !CombinedTrackIronArchitecture::enabled(env))
    {
        return false;
    }
    const int simulation_time_limit =
        shared_env_simulation_time_limit_or_zero(env);
    return simulation_time_limit > 0 && simulation_time_limit <= 1000;
}

bool iron_long_run_rhythm_diagnostics_enabled(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::IronHarvest))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "LONG_RUN_RHYTHM_DIAGNOSTICS_ENABLE",
               env_int_or_default(
                   "LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_ENABLE",
                   0)) != 0;
}

int iron_long_run_rhythm_diagnostics_interval(const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_agent_env_int_or_default(
            env,
            "LONG_RUN_RHYTHM_DIAGNOSTICS_INTERVAL",
            env_int_or_default(
                "LORR_IRON_LONG_RUN_RHYTHM_DIAGNOSTICS_INTERVAL",
                1000)));
}

IronLongRunRhythmState& iron_long_run_rhythm_state(
    const SharedEnvironment& env)
{
    IronLongRunRhythmState& state = iron_long_run_rhythm_states[&env];
    if (!state.initialized)
    {
        const int interval = iron_long_run_rhythm_diagnostics_interval(env);
        state.initialized = true;
        state.next_emit_timestep = interval;
        state.last_finished = 0;
    }
    return state;
}

void reset_iron_long_run_rhythm_interval(IronLongRunRhythmState& state)
{
    state.completion_candidate_tasks = 0;
    state.completion_candidate_kept = 0;
    state.assignment_tasks = 0;
    state.assignment_assigned = 0;
}

void emit_iron_long_run_rhythm_if_due(
    const SharedEnvironment& env,
    const char* phase)
{
    if (!iron_long_run_rhythm_diagnostics_enabled(env))
        return;

    const int timestep =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    const int interval = iron_long_run_rhythm_diagnostics_interval(env);
    IronLongRunRhythmState& state = iron_long_run_rhythm_state(env);
    while (timestep >= state.next_emit_timestep)
    {
        const int interval_end = state.next_emit_timestep;
        const int interval_finished = 0;
        std::cout << "[LORR_IRON_LONG_RUN_RHYTHM]"
                  << " source=scheduler"
                  << " phase=" << phase
                  << " timestep=" << timestep
                  << " interval_start="
                  << (state.next_emit_timestep - interval)
                  << " interval_end=" << interval_end
                  << " cumulative_finished=unavailable"
                  << " interval_finished=" << interval_finished
                  << " active_task_cap=" << state.last_active_task_cap
                  << " active_assignments="
                  << state.last_active_assignments
                  << " assignment_budget="
                  << state.last_assignment_budget
                  << " task_pool_size=" << state.last_task_pool_size
                  << " new_tasks=" << state.last_new_tasks
                  << " new_freeagents=" << state.last_new_freeagents
                  << " free_agents_before="
                  << state.last_free_agents_before
                  << " free_tasks_before=" << state.last_free_tasks_before
                  << " free_agents_after=" << state.last_free_agents_after
                  << " free_tasks_after=" << state.last_free_tasks_after
                  << " completion_candidate_tasks="
                  << state.completion_candidate_tasks
                  << " completion_candidate_kept="
                  << state.completion_candidate_kept
                  << " assignment_tasks=" << state.assignment_tasks
                  << " assignment_assigned=" << state.assignment_assigned
                  << std::endl;
        state.next_emit_timestep += interval;
        reset_iron_long_run_rhythm_interval(state);
    }
}

std::string lower_map_name(const SharedEnvironment& env)
{
    std::string name = env.map_name;
    std::transform(
        name.begin(),
        name.end(),
        name.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return name;
}

bool is_iron_harvest_profile(const SharedEnvironment& env)
{
    return is_huge_instance(env) &&
           CombinedTrackProfile::scene_matches_profile(
               env,
               CombinedTrackProfile::SceneProfile::IronHarvest);
}

bool iron_completion_conversion_diagnostics_enabled(const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           env_int_or_default(
               "LORR_IRON_COMPLETION_CONVERSION_DIAGNOSTICS_ENABLE",
               0) != 0;
}

bool iron_completion_conversion_reserve_enabled(const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           env_int_or_default(
               "LORR_IRON_COMPLETION_CONVERSION_RESERVE_ENABLE",
               0) != 0;
}

int iron_completion_conversion_reserve_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_CONVERSION_RESERVE_START_TIMESTEP",
            "IRON_COMPLETION_CONVERSION_RESERVE_START_TIMESTEP",
            500));
}

int iron_completion_conversion_reserve_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_CONVERSION_RESERVE_END_TIMESTEP",
            "IRON_COMPLETION_CONVERSION_RESERVE_END_TIMESTEP",
            0));
}

int iron_completion_conversion_reserve_pct(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_CONVERSION_RESERVE_PCT",
                "IRON_COMPLETION_CONVERSION_RESERVE_PCT",
                10)));
}

int iron_completion_conversion_reserve_max_bucket(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            7,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_CONVERSION_RESERVE_MAX_BUCKET",
                "IRON_COMPLETION_CONVERSION_RESERVE_MAX_BUCKET",
                1)));
}

bool iron_completion_conversion_reserve_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_completion_conversion_reserve_enabled(env) &&
           env_int_or_default(
               "LORR_IRON_COMPLETION_CONVERSION_RESERVE_STDOUT",
               0) != 0;
}

bool iron_agent_coupled_completion_diagnostics_enabled(
    const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           env_int_or_default(
               "LORR_IRON_AGENT_COUPLED_COMPLETION_DIAGNOSTICS_ENABLE",
               0) != 0;
}

int iron_agent_coupled_completion_emit_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_AGENT_COUPLED_COMPLETION_EMIT_INTERVAL",
            "IRON_AGENT_COUPLED_COMPLETION_EMIT_INTERVAL",
            100));
}

bool iron_task_handoff_diagnostics_enabled(const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           env_int_or_default(
               "LORR_IRON_TASK_HANDOFF_DIAGNOSTICS_ENABLE",
               0) != 0;
}

int iron_task_handoff_diagnostics_interval(const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_TASK_HANDOFF_DIAGNOSTICS_INTERVAL",
            "IRON_TASK_HANDOFF_DIAGNOSTICS_INTERVAL",
            100));
}

bool iron_active_final_leg_lifecycle_diagnostics_enabled(
    const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           env_int_or_default(
               "LORR_IRON_ACTIVE_FINAL_LEG_LIFECYCLE_DIAGNOSTICS_ENABLE",
               0) != 0;
}

int iron_active_final_leg_lifecycle_diagnostics_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_FINAL_LEG_LIFECYCLE_DIAGNOSTICS_INTERVAL",
            "IRON_ACTIVE_FINAL_LEG_LIFECYCLE_DIAGNOSTICS_INTERVAL",
            100));
}

int iron_active_final_leg_lifecycle_stale_ticks(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_FINAL_LEG_LIFECYCLE_STALE_TICKS",
                "IRON_ACTIVE_FINAL_LEG_LIFECYCLE_STALE_TICKS",
                200));
}

bool iron_low_yield_active_assignment_diagnostics_enabled(
    const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           env_int_or_default(
               "LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_DIAGNOSTICS_ENABLE",
               0) != 0;
}

int iron_low_yield_active_assignment_diagnostics_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_DIAGNOSTICS_INTERVAL",
            "IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_DIAGNOSTICS_INTERVAL",
            1000));
}

int iron_low_yield_active_assignment_min_age(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_MIN_AGE",
            "IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_MIN_AGE",
            1000));
}

int iron_low_yield_active_assignment_min_distance(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_MIN_DISTANCE",
            "IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_MIN_DISTANCE",
            128));
}

int iron_low_yield_active_assignment_stale_ticks(const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_STALE_TICKS",
            "IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_STALE_TICKS",
            100));
}

int iron_low_yield_active_assignment_replacement_slack(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_REPLACEMENT_SLACK",
            "IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_REPLACEMENT_SLACK",
            128));
}

int iron_low_yield_active_assignment_replacement_scan_limit(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_REPLACEMENT_SCAN_LIMIT",
            "IRON_LOW_YIELD_ACTIVE_ASSIGNMENT_REPLACEMENT_SCAN_LIMIT",
            4096));
}

bool iron_agent_coupled_finish_shield_enabled(
    const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           env_int_or_default(
               "LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_ENABLE",
               0) != 0;
}

bool iron_agent_coupled_finish_shield_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_agent_coupled_finish_shield_enabled(env) &&
           env_int_or_default(
               "LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_STDOUT",
               0) != 0;
}

int iron_agent_coupled_finish_shield_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_START_TIMESTEP",
            "IRON_AGENT_COUPLED_FINISH_SHIELD_START_TIMESTEP",
            500));
}

int iron_agent_coupled_finish_shield_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_END_TIMESTEP",
            "IRON_AGENT_COUPLED_FINISH_SHIELD_END_TIMESTEP",
            0));
}

int iron_agent_coupled_finish_shield_max_total_cost(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_MAX_TOTAL_COST",
            "IRON_AGENT_COUPLED_FINISH_SHIELD_MAX_TOTAL_COST",
            128));
}

int iron_agent_coupled_finish_shield_min_final_count(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_MIN_FINAL_COUNT",
            "IRON_AGENT_COUPLED_FINISH_SHIELD_MIN_FINAL_COUNT",
            256));
}

int iron_agent_coupled_finish_shield_reserve_pct(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_RESERVE_PCT",
                "IRON_AGENT_COUPLED_FINISH_SHIELD_RESERVE_PCT",
                25)));
}

int iron_agent_coupled_finish_shield_max_reduction(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_MAX_REDUCTION",
            "IRON_AGENT_COUPLED_FINISH_SHIELD_MAX_REDUCTION",
            256));
}

int iron_agent_coupled_finish_shield_min_budget(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_AGENT_COUPLED_FINISH_SHIELD_MIN_BUDGET",
            "IRON_AGENT_COUPLED_FINISH_SHIELD_MIN_BUDGET",
            64));
}

int iron_completion_conversion_window(const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_CONVERSION_WINDOW",
            "IRON_COMPLETION_CONVERSION_WINDOW",
            200));
}

int iron_completion_conversion_emit_interval(const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_CONVERSION_EMIT_INTERVAL",
            "IRON_COMPLETION_CONVERSION_EMIT_INTERVAL",
            100));
}

int iron_completion_conversion_cost_bucket(int cost)
{
    if (cost <= 32)
        return 0;
    if (cost <= 64)
        return 1;
    if (cost <= 128)
        return 2;
    if (cost <= 256)
        return 3;
    if (cost <= 512)
        return 4;
    if (cost <= 1024)
        return 5;
    if (cost <= 2048)
        return 6;
    return 7;
}

void reset_iron_completion_conversion_interval(
    IronCompletionConversionState& state)
{
    state.selected_interval = 0;
    state.completed_interval = 0;
    state.expired_interval = 0;
    std::fill(
        state.selected_by_total_bucket.begin(),
        state.selected_by_total_bucket.end(),
        0);
    std::fill(
        state.completed_by_total_bucket.begin(),
        state.completed_by_total_bucket.end(),
        0);
    std::fill(
        state.expired_by_total_bucket.begin(),
        state.expired_by_total_bucket.end(),
        0);
}

void emit_iron_completion_conversion_if_due(
    const SharedEnvironment& env,
    int now,
    IronCompletionConversionState& state)
{
    const int interval = iron_completion_conversion_emit_interval(env);
    if (state.last_emit_timestep >= 0 && now - state.last_emit_timestep < interval)
        return;
    state.last_emit_timestep = now;

    int best_completed_bucket = -1;
    int best_completed_count = 0;
    int best_expired_bucket = -1;
    int best_expired_count = 0;
    for (int bucket = 0;
         bucket < static_cast<int>(state.completed_by_total_bucket.size());
         ++bucket)
    {
        if (state.completed_by_total_bucket[bucket] > best_completed_count)
        {
            best_completed_count = state.completed_by_total_bucket[bucket];
            best_completed_bucket = bucket;
        }
        if (state.expired_by_total_bucket[bucket] > best_expired_count)
        {
            best_expired_count = state.expired_by_total_bucket[bucket];
            best_expired_bucket = bucket;
        }
    }

    std::cout << "[LORR_IRON_COMPLETION_CONVERSION]"
              << " timestep=" << now
              << " pending=" << static_cast<int>(state.pending.size())
              << " selected_interval=" << state.selected_interval
              << " completed_interval=" << state.completed_interval
              << " expired_interval=" << state.expired_interval
              << " best_completed_bucket=" << best_completed_bucket
              << " best_completed_count=" << best_completed_count
              << " best_expired_bucket=" << best_expired_bucket
              << " best_expired_count=" << best_expired_count
              << " selected_b0=" << state.selected_by_total_bucket[0]
              << " selected_b1=" << state.selected_by_total_bucket[1]
              << " selected_b2=" << state.selected_by_total_bucket[2]
              << " selected_b3=" << state.selected_by_total_bucket[3]
              << " selected_b4=" << state.selected_by_total_bucket[4]
              << " selected_b5=" << state.selected_by_total_bucket[5]
              << " selected_b6=" << state.selected_by_total_bucket[6]
              << " selected_b7=" << state.selected_by_total_bucket[7]
              << " completed_b0=" << state.completed_by_total_bucket[0]
              << " completed_b1=" << state.completed_by_total_bucket[1]
              << " completed_b2=" << state.completed_by_total_bucket[2]
              << " completed_b3=" << state.completed_by_total_bucket[3]
              << " completed_b4=" << state.completed_by_total_bucket[4]
              << " completed_b5=" << state.completed_by_total_bucket[5]
              << " completed_b6=" << state.completed_by_total_bucket[6]
              << " completed_b7=" << state.completed_by_total_bucket[7]
              << " expired_b0=" << state.expired_by_total_bucket[0]
              << " expired_b1=" << state.expired_by_total_bucket[1]
              << " expired_b2=" << state.expired_by_total_bucket[2]
              << " expired_b3=" << state.expired_by_total_bucket[3]
              << " expired_b4=" << state.expired_by_total_bucket[4]
              << " expired_b5=" << state.expired_by_total_bucket[5]
              << " expired_b6=" << state.expired_by_total_bucket[6]
              << " expired_b7=" << state.expired_by_total_bucket[7]
              << std::endl;
    reset_iron_completion_conversion_interval(state);
}

void update_iron_completion_conversion_samples(
    const SharedEnvironment& env,
    int now)
{
    if (!iron_completion_conversion_diagnostics_enabled(env))
        return;
    IronCompletionConversionState& state =
        iron_completion_conversion_states[&env];
    const int window = iron_completion_conversion_window(env);

    for (auto it = state.pending.begin(); it != state.pending.end();)
    {
        const IronCompletionConversionSample& sample = it->second;
        const auto task_it = env.task_pool.find(sample.task_id);
        const bool completed =
            task_it == env.task_pool.end() ||
            task_it->second.idx_next_loc >=
                static_cast<int>(task_it->second.locations.size());
        if (completed)
        {
            state.completed_interval += 1;
            if (sample.total_cost_bucket >= 0 &&
                sample.total_cost_bucket <
                    static_cast<int>(state.completed_by_total_bucket.size()))
            {
                state.completed_by_total_bucket[sample.total_cost_bucket] += 1;
            }
            it = state.pending.erase(it);
            continue;
        }
        if (now - sample.selected_timestep >= window)
        {
            state.expired_interval += 1;
            if (sample.total_cost_bucket >= 0 &&
                sample.total_cost_bucket <
                    static_cast<int>(state.expired_by_total_bucket.size()))
            {
                state.expired_by_total_bucket[sample.total_cost_bucket] += 1;
            }
            it = state.pending.erase(it);
            continue;
        }
        ++it;
    }

    emit_iron_completion_conversion_if_due(env, now, state);
}

void record_iron_completion_conversion_selection(
    const SharedEnvironment& env,
    int now,
    int task_id,
    int pickup_cost,
    int remaining_cost,
    int total_cost)
{
    if (!iron_completion_conversion_diagnostics_enabled(env))
        return;
    const auto task_it = env.task_pool.find(task_id);
    if (task_it == env.task_pool.end())
        return;

    IronCompletionConversionState& state =
        iron_completion_conversion_states[&env];
    if (state.pending.find(task_id) != state.pending.end())
        return;

    IronCompletionConversionSample sample;
    sample.task_id = task_id;
    sample.selected_timestep = now;
    sample.pickup_cost = pickup_cost;
    sample.remaining_cost = remaining_cost;
    sample.total_cost = total_cost;
    sample.total_cost_bucket = iron_completion_conversion_cost_bucket(total_cost);
    sample.next_index = task_it->second.idx_next_loc;
    sample.task_size = static_cast<int>(task_it->second.locations.size());
    state.pending.emplace(task_id, sample);
    state.selected_interval += 1;
    if (sample.total_cost_bucket >= 0 &&
        sample.total_cost_bucket <
            static_cast<int>(state.selected_by_total_bucket.size()))
    {
        state.selected_by_total_bucket[sample.total_cost_bucket] += 1;
    }
}

bool iron_assignment_conversion_sampler_enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_ENABLE",
               "IRON_ASSIGNMENT_CONVERSION_SAMPLER_ENABLE",
               0) != 0;
}

int iron_assignment_conversion_sampler_window(const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_WINDOW",
            "IRON_ASSIGNMENT_CONVERSION_SAMPLER_WINDOW",
            300));
}

int iron_assignment_conversion_sampler_emit_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ASSIGNMENT_CONVERSION_SAMPLER_EMIT_INTERVAL",
            "IRON_ASSIGNMENT_CONVERSION_SAMPLER_EMIT_INTERVAL",
            100));
}

int iron_assignment_route_direction_bin(
    const SharedEnvironment& env,
    int pickup,
    int finish)
{
    if (env.cols <= 0 || pickup < 0 || finish < 0)
        return 8;
    const int pickup_row = pickup / env.cols;
    const int pickup_col = pickup % env.cols;
    const int finish_row = finish / env.cols;
    const int finish_col = finish % env.cols;
    const int dr = finish_row - pickup_row;
    const int dc = finish_col - pickup_col;
    if (dr == 0 && dc == 0)
        return 8;
    const int abs_dr = std::abs(dr);
    const int abs_dc = std::abs(dc);
    if (abs_dr * 2 <= abs_dc)
        return dc > 0 ? 2 : 6;
    if (abs_dc * 2 <= abs_dr)
        return dr > 0 ? 4 : 0;
    if (dr < 0 && dc > 0)
        return 1;
    if (dr > 0 && dc > 0)
        return 3;
    if (dr > 0 && dc < 0)
        return 5;
    return 7;
}

int iron_assignment_conversion_bucket_direction_index(
    int bucket,
    int direction)
{
    if (bucket < 0 || bucket >= 8 || direction < 0 || direction >= 9)
        return -1;
    return bucket * 9 + direction;
}

void reset_iron_assignment_conversion_interval(
    IronAssignmentConversionState& state)
{
    state.assigned_interval = 0;
    state.completed_interval = 0;
    state.expired_interval = 0;
    std::fill(
        state.assigned_by_total_bucket.begin(),
        state.assigned_by_total_bucket.end(),
        0);
    std::fill(
        state.completed_by_total_bucket.begin(),
        state.completed_by_total_bucket.end(),
        0);
    std::fill(
        state.expired_by_total_bucket.begin(),
        state.expired_by_total_bucket.end(),
        0);
    std::fill(
        state.assigned_by_remaining_bucket.begin(),
        state.assigned_by_remaining_bucket.end(),
        0);
    std::fill(
        state.completed_by_remaining_bucket.begin(),
        state.completed_by_remaining_bucket.end(),
        0);
    std::fill(
        state.expired_by_remaining_bucket.begin(),
        state.expired_by_remaining_bucket.end(),
        0);
    std::fill(
        state.assigned_by_direction.begin(),
        state.assigned_by_direction.end(),
        0);
    std::fill(
        state.completed_by_direction.begin(),
        state.completed_by_direction.end(),
        0);
    std::fill(
        state.expired_by_direction.begin(),
        state.expired_by_direction.end(),
        0);
    std::fill(
        state.assigned_by_total_bucket_direction.begin(),
        state.assigned_by_total_bucket_direction.end(),
        0);
    std::fill(
        state.completed_by_total_bucket_direction.begin(),
        state.completed_by_total_bucket_direction.end(),
        0);
    std::fill(
        state.expired_by_total_bucket_direction.begin(),
        state.expired_by_total_bucket_direction.end(),
        0);
}

void emit_iron_assignment_conversion_if_due(
    const SharedEnvironment& env,
    int now,
    IronAssignmentConversionState& state)
{
    const int interval = iron_assignment_conversion_sampler_emit_interval(env);
    if (state.last_emit_timestep >= 0 &&
        now - state.last_emit_timestep < interval)
    {
        return;
    }
    state.last_emit_timestep = now;

    std::cout << "[LORR_IRON_ASSIGNMENT_CONVERSION]"
              << " timestep=" << now
              << " pending=" << static_cast<int>(state.pending.size())
              << " assigned_interval=" << state.assigned_interval
              << " completed_interval=" << state.completed_interval
              << " expired_interval=" << state.expired_interval;
    for (int bucket = 0; bucket < 8; ++bucket)
    {
        std::cout << " total_assigned_b" << bucket << "="
                  << state.assigned_by_total_bucket[bucket]
                  << " total_completed_b" << bucket << "="
                  << state.completed_by_total_bucket[bucket]
                  << " total_expired_b" << bucket << "="
                  << state.expired_by_total_bucket[bucket]
                  << " remaining_assigned_b" << bucket << "="
                  << state.assigned_by_remaining_bucket[bucket]
                  << " remaining_completed_b" << bucket << "="
                  << state.completed_by_remaining_bucket[bucket]
                  << " remaining_expired_b" << bucket << "="
                  << state.expired_by_remaining_bucket[bucket];
    }
    for (int direction = 0; direction < 9; ++direction)
    {
        std::cout << " dir_assigned_" << direction << "="
                  << state.assigned_by_direction[direction]
                  << " dir_completed_" << direction << "="
                  << state.completed_by_direction[direction]
                  << " dir_expired_" << direction << "="
                  << state.expired_by_direction[direction];
    }
    constexpr int focus_bucket = 4;
    for (int direction = 0; direction < 9; ++direction)
    {
        const int index =
            iron_assignment_conversion_bucket_direction_index(
                focus_bucket,
                direction);
        if (index < 0)
            continue;
        std::cout << " b4_dir_assigned_" << direction << "="
                  << state.assigned_by_total_bucket_direction[index]
                  << " b4_dir_completed_" << direction << "="
                  << state.completed_by_total_bucket_direction[index]
                  << " b4_dir_expired_" << direction << "="
                  << state.expired_by_total_bucket_direction[index];
    }
    std::cout << std::endl;
    reset_iron_assignment_conversion_interval(state);
}

void update_iron_assignment_conversion_samples(
    const SharedEnvironment& env,
    int now)
{
    if (!iron_assignment_conversion_sampler_enabled(env))
        return;
    IronAssignmentConversionState& state =
        iron_assignment_conversion_states[&env];
    const int window = iron_assignment_conversion_sampler_window(env);

    for (auto it = state.pending.begin(); it != state.pending.end();)
    {
        const IronAssignmentConversionSample& sample = it->second;
        const auto task_it = env.task_pool.find(sample.task_id);
        const bool completed =
            task_it == env.task_pool.end() ||
            task_it->second.idx_next_loc >=
                static_cast<int>(task_it->second.locations.size());
        if (completed)
        {
            state.completed_interval += 1;
            if (sample.total_cost_bucket >= 0 &&
                sample.total_cost_bucket <
                    static_cast<int>(state.completed_by_total_bucket.size()))
            {
                state.completed_by_total_bucket[sample.total_cost_bucket] += 1;
            }
            if (sample.remaining_cost_bucket >= 0 &&
                sample.remaining_cost_bucket <
                    static_cast<int>(state.completed_by_remaining_bucket.size()))
            {
                state.completed_by_remaining_bucket[
                    sample.remaining_cost_bucket] += 1;
            }
            if (sample.route_direction_bin >= 0 &&
                sample.route_direction_bin <
                    static_cast<int>(state.completed_by_direction.size()))
            {
                state.completed_by_direction[sample.route_direction_bin] += 1;
            }
            const int bucket_direction_index =
                iron_assignment_conversion_bucket_direction_index(
                    sample.total_cost_bucket,
                    sample.route_direction_bin);
            if (bucket_direction_index >= 0)
            {
                state.completed_by_total_bucket_direction
                    [bucket_direction_index] += 1;
            }
            it = state.pending.erase(it);
            continue;
        }
        if (now - sample.assigned_timestep >= window)
        {
            state.expired_interval += 1;
            if (sample.total_cost_bucket >= 0 &&
                sample.total_cost_bucket <
                    static_cast<int>(state.expired_by_total_bucket.size()))
            {
                state.expired_by_total_bucket[sample.total_cost_bucket] += 1;
            }
            if (sample.remaining_cost_bucket >= 0 &&
                sample.remaining_cost_bucket <
                    static_cast<int>(state.expired_by_remaining_bucket.size()))
            {
                state.expired_by_remaining_bucket[
                    sample.remaining_cost_bucket] += 1;
            }
            if (sample.route_direction_bin >= 0 &&
                sample.route_direction_bin <
                    static_cast<int>(state.expired_by_direction.size()))
            {
                state.expired_by_direction[sample.route_direction_bin] += 1;
            }
            const int bucket_direction_index =
                iron_assignment_conversion_bucket_direction_index(
                    sample.total_cost_bucket,
                    sample.route_direction_bin);
            if (bucket_direction_index >= 0)
            {
                state.expired_by_total_bucket_direction
                    [bucket_direction_index] += 1;
            }
            it = state.pending.erase(it);
            continue;
        }
        ++it;
    }

    emit_iron_assignment_conversion_if_due(env, now, state);
}

void record_iron_assignment_conversion_sample(
    const SharedEnvironment& env,
    int now,
    int agent_id,
    int task_id,
    const Task& task,
    int pickup_cost)
{
    if (!iron_assignment_conversion_sampler_enabled(env))
        return;
    IronAssignmentConversionState& state =
        iron_assignment_conversion_states[&env];
    if (state.pending.find(task_id) != state.pending.end())
        return;

    const int remaining_cost = estimate_task_remaining_manhattan_cost(env, task);
    const int total_cost = clamp_cost_sum(pickup_cost, remaining_cost);
    const int pickup = task_next_location(task);
    const int finish = task_finish_location(task);
    IronAssignmentConversionSample sample;
    sample.task_id = task_id;
    sample.assigned_timestep = now;
    sample.agent_id = agent_id;
    sample.pickup_cost = pickup_cost;
    sample.remaining_cost = remaining_cost;
    sample.total_cost = total_cost;
    sample.total_cost_bucket = iron_completion_conversion_cost_bucket(total_cost);
    sample.remaining_cost_bucket =
        iron_completion_conversion_cost_bucket(remaining_cost);
    sample.route_direction_bin =
        iron_assignment_route_direction_bin(env, pickup, finish);
    sample.next_index = task.idx_next_loc;
    sample.task_size = static_cast<int>(task.locations.size());
    state.pending.emplace(task_id, sample);
    state.assigned_interval += 1;
    if (sample.total_cost_bucket >= 0 &&
        sample.total_cost_bucket <
            static_cast<int>(state.assigned_by_total_bucket.size()))
    {
        state.assigned_by_total_bucket[sample.total_cost_bucket] += 1;
    }
    if (sample.remaining_cost_bucket >= 0 &&
        sample.remaining_cost_bucket <
            static_cast<int>(state.assigned_by_remaining_bucket.size()))
    {
        state.assigned_by_remaining_bucket[sample.remaining_cost_bucket] += 1;
    }
    if (sample.route_direction_bin >= 0 &&
        sample.route_direction_bin <
            static_cast<int>(state.assigned_by_direction.size()))
    {
        state.assigned_by_direction[sample.route_direction_bin] += 1;
    }
    const int bucket_direction_index =
        iron_assignment_conversion_bucket_direction_index(
            sample.total_cost_bucket,
            sample.route_direction_bin);
    if (bucket_direction_index >= 0)
    {
        state.assigned_by_total_bucket_direction[bucket_direction_index] += 1;
    }
}

bool is_game_profile(const SharedEnvironment& env)
{
    return CombinedTrackProfile::scene_matches_profile(
        env,
        CombinedTrackProfile::SceneProfile::Game);
}

bool is_city_profile(const SharedEnvironment& env)
{
    return CombinedTrackProfile::scene_matches_profile(
        env,
        CombinedTrackProfile::SceneProfile::City);
}

bool is_large_city_profile(const SharedEnvironment& env)
{
    return is_city_profile(env) && env.map.size() >= 32768;
}

bool env_flag_override(const char* name, bool& value)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return false;
    value = std::string(raw) != "0";
    return true;
}

bool scheduler_cuda_target_costs_enabled(
    const SharedEnvironment& env,
    std::size_t num_agents,
    std::size_t num_targets)
{
    bool forced = false;
    if (env_flag_override("LORR_SCHEDULER_CUDA_TARGET_COSTS_ENABLE", forced))
        return forced;

    (void) num_agents;
    (void) num_targets;
    return true;
}

int huge_instance_active_task_cap(const SharedEnvironment& env)
{
    int default_cap = 512;
    if (is_iron_harvest_profile(env))
    {
        const int observed_timestep =
            env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
        const int simulation_time_limit =
            shared_env_simulation_time_limit_or_zero(env);
        const int run_phase_timestep =
            simulation_time_limit > 0 ? simulation_time_limit
                                      : observed_timestep;
        const int long_run_threshold = std::max(
            1,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_LONG_RUN_THRESHOLD",
                "HUGE_ACTIVE_TASK_CAP_LONG_RUN_THRESHOLD",
                4000));
        const int early_cap = std::max(
            1,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_EARLY",
                "HUGE_ACTIVE_TASK_CAP_EARLY",
                768));
        const int staged_late_cap = std::max(
            1,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_STAGED_LATE",
                "HUGE_ACTIVE_TASK_CAP_STAGED_LATE",
                2048));
        const int long_late_cap = std::max(
            1,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_LATE",
                "HUGE_ACTIVE_TASK_CAP_LATE",
                2304));
        const int very_long_threshold = std::max(
            long_run_threshold,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_VERY_LONG_THRESHOLD",
                "HUGE_ACTIVE_TASK_CAP_VERY_LONG_THRESHOLD",
                5000));
        const int very_long_cap = std::max(
            1,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_VERY_LONG",
                "HUGE_ACTIVE_TASK_CAP_VERY_LONG",
                2048));
        const int very_long_tail_start = std::max(
            0,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL_START_TIMESTEP",
                "HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL_START_TIMESTEP",
                4000));
        const int very_long_tail_cap = std::max(
            1,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL",
                "HUGE_ACTIVE_TASK_CAP_VERY_LONG_TAIL",
                2176));
        const bool second_tail_enabled =
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_SECOND_TAIL_ENABLE",
                "HUGE_ACTIVE_TASK_CAP_SECOND_TAIL_ENABLE",
                0) != 0;
        const int second_tail_threshold = std::max(
            very_long_threshold,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_SECOND_TAIL_THRESHOLD",
                "HUGE_ACTIVE_TASK_CAP_SECOND_TAIL_THRESHOLD",
                10000));
        const int second_tail_start = std::max(
            0,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_SECOND_TAIL_START_TIMESTEP",
                "HUGE_ACTIVE_TASK_CAP_SECOND_TAIL_START_TIMESTEP",
                6000));
        const int second_tail_cap = std::max(
            1,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_SECOND_TAIL",
                "HUGE_ACTIVE_TASK_CAP_SECOND_TAIL",
                2304));
        const int switch_timestep = std::max(
            0,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_HUGE_ACTIVE_TASK_CAP_SWITCH_TIMESTEP",
                "HUGE_ACTIVE_TASK_CAP_SWITCH_TIMESTEP",
                500));
        const bool long_run = run_phase_timestep >= long_run_threshold;
        const bool very_long_run = run_phase_timestep >= very_long_threshold;
        const bool second_tail =
            second_tail_enabled &&
            run_phase_timestep >= second_tail_threshold &&
            observed_timestep >= second_tail_start;
        const bool very_long_tail =
            very_long_run && observed_timestep >= very_long_tail_start;
        const int very_long_default_cap =
            second_tail ? second_tail_cap
                        : (very_long_tail ? very_long_tail_cap
                                          : very_long_cap);
        const int cap_stage =
            long_run ? (very_long_run ? (second_tail ? 4
                                                     : (very_long_tail ? 3 : 2))
                                      : 2)
                     : (observed_timestep < switch_timestep ? 0 : 1);
        default_cap = long_run ? (very_long_run ? very_long_default_cap
                                                : long_late_cap)
                               : (cap_stage == 0 ? early_cap
                                                 : staged_late_cap);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_task_cap_default", default_cap);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_task_cap_stage", cap_stage);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_task_cap_observed_timestep",
            observed_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_task_cap_run_phase_timestep",
            run_phase_timestep);
        if (second_tail)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_active_task_cap_second_tail_active");
        }
    }
    const int cap = scene_agent_env_int_or_default(
        env,
        "ACTIVE_TASK_CAP",
        env_int_or_default("LORR_HUGE_ACTIVE_TASK_CAP", default_cap));
    if (cap <= 0)
        return std::numeric_limits<int>::max();
    return cap;
}

bool iron_active_cap_throughput_controller_enabled(
    const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_ENABLE",
               "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_ENABLE",
               0) != 0;
}

bool iron_active_cap_overflow_enabled(const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_ACTIVE_CAP_OVERFLOW_ENABLE",
               "IRON_ACTIVE_CAP_OVERFLOW_ENABLE",
               0) != 0;
}

int iron_active_cap_overflow_start_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_OVERFLOW_START_TIMESTEP",
            "IRON_ACTIVE_CAP_OVERFLOW_START_TIMESTEP",
            500));
}

int iron_active_cap_overflow_end_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_OVERFLOW_END_TIMESTEP",
            "IRON_ACTIVE_CAP_OVERFLOW_END_TIMESTEP",
            0));
}

int iron_active_cap_overflow_budget(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            256,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_ACTIVE_CAP_OVERFLOW_BUDGET",
                "IRON_ACTIVE_CAP_OVERFLOW_BUDGET",
                16)));
}

int iron_active_cap_overflow_max_over_cap(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            512,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_ACTIVE_CAP_OVERFLOW_MAX_OVER_CAP",
                "IRON_ACTIVE_CAP_OVERFLOW_MAX_OVER_CAP",
                64)));
}

bool iron_phase_split_active_cap_enabled(const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_ENABLE",
               "IRON_PHASE_SPLIT_ACTIVE_CAP_ENABLE",
               0) != 0;
}

int iron_phase_split_active_cap_start_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_START_TIMESTEP",
            "IRON_PHASE_SPLIT_ACTIVE_CAP_START_TIMESTEP",
            500));
}

int iron_phase_split_active_cap_end_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_END_TIMESTEP",
            "IRON_PHASE_SPLIT_ACTIVE_CAP_END_TIMESTEP",
            0));
}

int iron_phase_split_active_cap_min_final_leg_pct(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_MIN_FINAL_LEG_PCT",
                "IRON_PHASE_SPLIT_ACTIVE_CAP_MIN_FINAL_LEG_PCT",
                75)));
}

int iron_phase_split_active_cap_budget(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            256,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_BUDGET",
                "IRON_PHASE_SPLIT_ACTIVE_CAP_BUDGET",
                16)));
}

int iron_phase_split_active_cap_trigger_slack(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            512,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_TRIGGER_SLACK",
                "IRON_PHASE_SPLIT_ACTIVE_CAP_TRIGGER_SLACK",
                64)));
}

int iron_phase_split_active_cap_max_over_cap(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            512,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_MAX_OVER_CAP",
                "IRON_PHASE_SPLIT_ACTIVE_CAP_MAX_OVER_CAP",
                64)));
}

int iron_phase_split_active_cap_long_distance(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_LONG_DISTANCE",
                "IRON_PHASE_SPLIT_ACTIVE_CAP_LONG_DISTANCE",
                64)));
}

bool iron_phase_split_active_cap_stdout_enabled(const SharedEnvironment& env)
{
    return iron_phase_split_active_cap_enabled(env) &&
           env_int_or_default(
               "LORR_IRON_PHASE_SPLIT_ACTIVE_CAP_STDOUT",
               0) != 0;
}

int iron_active_cap_overflow_budget_if_allowed(
    const SharedEnvironment& env,
    int active_task_cap,
    int active_assignments,
    int free_agent_count,
    int free_task_count)
{
    if (!iron_active_cap_overflow_enabled(env) ||
        active_task_cap <= 0 ||
        active_task_cap == std::numeric_limits<int>::max() ||
        active_assignments < active_task_cap ||
        free_agent_count <= 0 ||
        free_task_count <= 0)
    {
        return 0;
    }
    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = iron_active_cap_overflow_start_timestep(env);
    const int end_timestep = iron_active_cap_overflow_end_timestep(env);
    if (timestep < start_timestep ||
        (end_timestep > 0 && timestep >= end_timestep))
    {
        return 0;
    }
    const int current_over_cap =
        std::max(0, active_assignments - active_task_cap);
    const int remaining_overflow_capacity =
        std::max(
            0,
            iron_active_cap_overflow_max_over_cap(env) - current_over_cap);
    const int budget =
        std::min(
            iron_active_cap_overflow_budget(env),
            std::min(
                remaining_overflow_capacity,
                std::min(free_agent_count, free_task_count)));
    if (budget <= 0)
        return 0;

    LORR_PROFILE_COUNT("combined.scheduler.iron_active_cap_overflow_enabled");
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_cap_overflow_budget",
        budget);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_cap_overflow_active_cap",
        active_task_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_cap_overflow_active_assignments",
        active_assignments);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_cap_overflow_current_over_cap",
        current_over_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_cap_overflow_max_over_cap",
        iron_active_cap_overflow_max_over_cap(env));
    return budget;
}

int iron_phase_split_active_cap_budget_if_allowed(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule,
    int active_task_cap,
    int active_assignments,
    int free_agent_count,
    int free_task_count)
{
    if (!iron_phase_split_active_cap_enabled(env) ||
        active_task_cap <= 0 ||
        active_task_cap == std::numeric_limits<int>::max() ||
        free_agent_count <= 0 ||
        free_task_count <= 0)
    {
        return 0;
    }
    const int trigger_slack = iron_phase_split_active_cap_trigger_slack(env);
    const int trigger_threshold = std::max(0, active_task_cap - trigger_slack);
    if (active_assignments < trigger_threshold)
        return 0;
    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = iron_phase_split_active_cap_start_timestep(env);
    const int end_timestep = iron_phase_split_active_cap_end_timestep(env);
    if (timestep < start_timestep ||
        (end_timestep > 0 && timestep >= end_timestep))
    {
        return 0;
    }

    int final_leg = 0;
    int long_final_leg = 0;
    const int long_distance = iron_phase_split_active_cap_long_distance(env);
    const int agent_limit =
        std::min(
            static_cast<int>(proposed_schedule.size()),
            static_cast<int>(env.curr_states.size()));
    for (int agent_id = 0; agent_id < agent_limit; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        if (task.locations.empty() ||
            task.idx_next_loc <= 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()) ||
            task.idx_next_loc + 1 < static_cast<int>(task.locations.size()))
        {
            continue;
        }
        final_leg += 1;
        const int target = task.locations[task.idx_next_loc];
        const int distance =
            manhattan_distance(env, env.curr_states[agent_id].location, target);
        if (distance >= long_distance)
            long_final_leg += 1;
    }

    const int min_final_leg_pct =
        iron_phase_split_active_cap_min_final_leg_pct(env);
    const bool pressure =
        active_assignments > 0 &&
        final_leg * 100 >= active_assignments * min_final_leg_pct;
    if (!pressure)
        return 0;

    const int current_over_cap =
        std::max(0, active_assignments - active_task_cap);
    const int free_regular_capacity =
        std::max(0, active_task_cap - active_assignments);
    const int remaining_overflow_capacity =
        std::max(
            0,
            free_regular_capacity +
                iron_phase_split_active_cap_max_over_cap(env) -
                current_over_cap);
    const int budget =
        std::min(
            iron_phase_split_active_cap_budget(env),
            std::min(
                remaining_overflow_capacity,
                std::min(free_agent_count, free_task_count)));
    if (budget <= 0)
        return 0;

    iron_phase_split_active_cap_budget_timestep[&env] = timestep;

    LORR_PROFILE_COUNT(
        "combined.scheduler.iron_phase_split_active_cap_enabled");
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_phase_split_active_cap_budget",
        budget);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_phase_split_active_cap_active_cap",
        active_task_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_phase_split_active_cap_active_assignments",
        active_assignments);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_phase_split_active_cap_final_leg",
        final_leg);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_phase_split_active_cap_long_final_leg",
        long_final_leg);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_phase_split_active_cap_trigger_slack",
        trigger_slack);
    if (iron_phase_split_active_cap_stdout_enabled(env))
    {
        std::cout << "[LORR_IRON_PHASE_SPLIT_ACTIVE_CAP]"
                  << " timestep=" << timestep
                  << " budget=" << budget
                  << " active_cap=" << active_task_cap
                  << " active=" << active_assignments
                  << " final_leg=" << final_leg
                  << " long_final_leg=" << long_final_leg
                  << " min_final_pct=" << min_final_leg_pct
                  << " long_distance=" << long_distance
                  << " trigger_slack=" << trigger_slack
                  << " current_over_cap=" << current_over_cap
                  << " max_over_cap="
                  << iron_phase_split_active_cap_max_over_cap(env)
                  << std::endl;
    }
    return budget;
}

int iron_active_cap_throughput_controller_min_horizon(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_MIN_HORIZON",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_MIN_HORIZON",
            2000));
}

int iron_active_cap_throughput_controller_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_START_TIMESTEP",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_START_TIMESTEP",
            1000));
}

int iron_active_cap_throughput_controller_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_END_TIMESTEP",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_END_TIMESTEP",
            0));
}

int iron_active_cap_throughput_controller_interval(
    const SharedEnvironment& env)
{
    return std::max(
        10,
        std::min(
            5000,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_INTERVAL",
                "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_INTERVAL",
                500)));
}

int iron_active_cap_throughput_controller_low_target(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_LOW_TARGET",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_LOW_TARGET",
            240));
}

int iron_active_cap_throughput_controller_high_target(
    const SharedEnvironment& env)
{
    return std::max(
        iron_active_cap_throughput_controller_low_target(env),
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_HIGH_TARGET",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_HIGH_TARGET",
            340));
}

int iron_active_cap_throughput_controller_step_up(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_STEP_UP",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_STEP_UP",
            128));
}

int iron_active_cap_throughput_controller_step_down(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_STEP_DOWN",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_STEP_DOWN",
            128));
}

int iron_active_cap_throughput_controller_max_boost(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_MAX_BOOST",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_MAX_BOOST",
            512));
}

int iron_active_cap_throughput_controller_max_reduction(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_MAX_REDUCTION",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_MAX_REDUCTION",
            512));
}

int iron_active_cap_throughput_controller_saturation_slack(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_SATURATION_SLACK",
            "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_SATURATION_SLACK",
            64));
}

bool iron_active_cap_throughput_controller_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_active_cap_throughput_controller_enabled(env) &&
           scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_STDOUT",
               "IRON_ACTIVE_CAP_THROUGHPUT_CONTROLLER_STDOUT",
               0) != 0;
}

int apply_iron_active_cap_throughput_controller(
    const SharedEnvironment& env,
    int active_task_cap,
    int active_assignments)
{
    if (!iron_active_cap_throughput_controller_enabled(env) ||
        active_task_cap == std::numeric_limits<int>::max() ||
        active_task_cap <= 0)
    {
        return active_task_cap;
    }

    const int simulation_time_limit =
        shared_env_simulation_time_limit_or_zero(env);
    const int min_horizon =
        iron_active_cap_throughput_controller_min_horizon(env);
    if (min_horizon > 0 &&
        simulation_time_limit > 0 &&
        simulation_time_limit < min_horizon)
    {
        return active_task_cap;
    }

    const int now = scheduler_observed_timestep(env);
    const int start =
        iron_active_cap_throughput_controller_start_timestep(env);
    const int end = iron_active_cap_throughput_controller_end_timestep(env);
    if (now < start || (end > 0 && now >= end))
        return active_task_cap;

    const int interval =
        iron_active_cap_throughput_controller_interval(env);
    IronActiveCapThroughputState& state =
        iron_active_cap_throughput_states[&env];
    if (!state.initialized)
    {
        state.initialized = true;
        state.last_timestep = now;
        state.next_eval_timestep = start + interval;
        state.adjustment = 0;
        state.interval_finished = 0;
        state.last_interval_finished = 0;
    }

    if (state.last_timestep != now)
    {
        state.last_timestep = now;
        state.interval_finished +=
            static_cast<int>(env.new_freeagents.size());
    }

    const int low_target =
        iron_active_cap_throughput_controller_low_target(env);
    const int high_target =
        iron_active_cap_throughput_controller_high_target(env);
    const int step_up =
        iron_active_cap_throughput_controller_step_up(env);
    const int step_down =
        iron_active_cap_throughput_controller_step_down(env);
    const int max_boost =
        iron_active_cap_throughput_controller_max_boost(env);
    const int max_reduction =
        iron_active_cap_throughput_controller_max_reduction(env);
    const int saturation_slack =
        iron_active_cap_throughput_controller_saturation_slack(env);

    bool evaluated = false;
    while (now >= state.next_eval_timestep)
    {
        evaluated = true;
        state.last_interval_finished =
            static_cast<int>(
                std::min<long long>(
                    state.interval_finished,
                    std::numeric_limits<int>::max()));
        const bool saturated =
            active_assignments >=
            std::max(0, active_task_cap + state.adjustment - saturation_slack);
        if (state.last_interval_finished >= high_target && step_up > 0)
        {
            state.adjustment =
                std::min(max_boost, state.adjustment + step_up);
        }
        else if (
            state.last_interval_finished < low_target &&
            saturated &&
            step_down > 0)
        {
            state.adjustment =
                std::max(-max_reduction, state.adjustment - step_down);
        }
        state.interval_finished = 0;
        state.next_eval_timestep += interval;
    }

    const int adjusted_cap =
        std::max(1, active_task_cap + state.adjustment);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_cap_throughput_base_cap",
        active_task_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_cap_throughput_adjustment",
        state.adjustment);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_cap_throughput_adjusted_cap",
        adjusted_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_cap_throughput_interval_finished",
        state.last_interval_finished);
    if (evaluated)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_active_cap_throughput_evaluated");
    }
    if (state.adjustment != 0)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_active_cap_throughput_applied");
    }
    if (iron_active_cap_throughput_controller_stdout_enabled(env) && evaluated)
    {
        std::cout << "[LORR_IRON_ACTIVE_CAP_THROUGHPUT]"
                  << " timestep=" << now
                  << " base_cap=" << active_task_cap
                  << " adjusted_cap=" << adjusted_cap
                  << " active_assignments=" << active_assignments
                  << " interval_finished="
                  << state.last_interval_finished
                  << " adjustment=" << state.adjustment
                  << " low_target=" << low_target
                  << " high_target=" << high_target
                  << " next_eval=" << state.next_eval_timestep
                  << std::endl;
    }
    return adjusted_cap;
}

int huge_instance_assignment_batch_cap(const SharedEnvironment& env)
{
    return std::max(
        1,
        scene_agent_env_int_or_default(
            env,
            "ASSIGNMENT_BATCH_CAP",
            env_int_or_default("LORR_HUGE_ASSIGNMENT_BATCH_CAP", 512)));
}

bool huge_instance_assignment_region_limited_enabled(
    const SharedEnvironment& env)
{
    return scene_agent_env_int_or_default(
               env,
               "ASSIGNMENT_REGION_LIMITED_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_ASSIGNMENT_REGION_LIMITED_ENABLE",
                   0)) != 0;
}

int huge_instance_assignment_region_limited_max_radius_bins(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            32,
            scene_agent_env_int_or_default(
                env,
                "ASSIGNMENT_REGION_LIMITED_MAX_RADIUS_BINS",
                env_int_or_default(
                    "LORR_HUGE_ASSIGNMENT_REGION_LIMITED_MAX_RADIUS_BINS",
                    2))));
}

bool huge_instance_assignment_region_limited_fallback_enabled(
    const SharedEnvironment& env)
{
    return scene_agent_env_int_or_default(
               env,
               "ASSIGNMENT_REGION_LIMITED_FALLBACK_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_ASSIGNMENT_REGION_LIMITED_FALLBACK_ENABLE",
                   1)) != 0;
}

bool iron_assignment_executable_slot_gate_enabled(
    const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           scene_agent_env_int_or_default(
               env,
               "ASSIGNMENT_EXECUTABLE_SLOT_GATE_ENABLE",
               env_int_or_default(
                   "LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_ENABLE",
                   0)) != 0;
}

int iron_assignment_executable_slot_gate_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_START_TIMESTEP",
            "ASSIGNMENT_EXECUTABLE_SLOT_GATE_START_TIMESTEP",
            500));
}

int iron_assignment_executable_slot_gate_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_END_TIMESTEP",
            "ASSIGNMENT_EXECUTABLE_SLOT_GATE_END_TIMESTEP",
            0));
}

int iron_assignment_executable_slot_gate_blocked_penalty(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_BLOCKED_PENALTY",
                "ASSIGNMENT_EXECUTABLE_SLOT_GATE_BLOCKED_PENALTY",
                128)));
}

int iron_assignment_executable_slot_gate_turn_penalty(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_TURN_PENALTY",
                "ASSIGNMENT_EXECUTABLE_SLOT_GATE_TURN_PENALTY",
                16)));
}

int iron_assignment_executable_slot_gate_uturn_penalty(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_UTURN_PENALTY",
                "ASSIGNMENT_EXECUTABLE_SLOT_GATE_UTURN_PENALTY",
                48)));
}

int iron_assignment_executable_slot_gate_no_progress_penalty(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_NO_PROGRESS_PENALTY",
                "ASSIGNMENT_EXECUTABLE_SLOT_GATE_NO_PROGRESS_PENALTY",
                256)));
}

int iron_assignment_executable_slot_gate_forward_credit(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_ASSIGNMENT_EXECUTABLE_SLOT_GATE_FORWARD_CREDIT",
                "ASSIGNMENT_EXECUTABLE_SLOT_GATE_FORWARD_CREDIT",
                16)));
}

bool iron_completion_executable_pickup_score_enabled(
    const SharedEnvironment& env)
{
    return is_iron_harvest_profile(env) &&
           scene_agent_env_int_or_default(
               env,
               "COMPLETION_EXECUTABLE_PICKUP_SCORE_ENABLE",
               env_int_or_default(
                   "LORR_IRON_COMPLETION_EXECUTABLE_PICKUP_SCORE_ENABLE",
                   0)) != 0;
}

int iron_completion_executable_pickup_score_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_EXECUTABLE_PICKUP_SCORE_START_TIMESTEP",
            "COMPLETION_EXECUTABLE_PICKUP_SCORE_START_TIMESTEP",
            0));
}

int iron_completion_executable_pickup_score_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_EXECUTABLE_PICKUP_SCORE_END_TIMESTEP",
            "COMPLETION_EXECUTABLE_PICKUP_SCORE_END_TIMESTEP",
            0));
}

int scheduler_orientation_delta(const SharedEnvironment& env, int orientation)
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

int scheduler_desired_progress_orientation(
    const SharedEnvironment& env,
    const State& state,
    int target)
{
    if (env.cols <= 0 || state.location < 0 || target < 0)
        return -1;
    const int row = state.location / env.cols;
    const int col = state.location % env.cols;
    const int target_row = target / env.cols;
    const int target_col = target % env.cols;
    const int row_delta = target_row - row;
    const int col_delta = target_col - col;
    std::vector<int> orientations;
    orientations.reserve(4);
    const auto push_unique = [&](int orientation) {
        if (orientation < 0)
            return;
        if (std::find(orientations.begin(), orientations.end(), orientation) ==
            orientations.end())
        {
            orientations.push_back(orientation);
        }
    };
    const int horizontal = col_delta > 0 ? 0 : (col_delta < 0 ? 2 : -1);
    const int vertical = row_delta > 0 ? 1 : (row_delta < 0 ? 3 : -1);
    if (std::abs(col_delta) >= std::abs(row_delta))
    {
        push_unique(horizontal);
        push_unique(vertical);
    }
    else
    {
        push_unique(vertical);
        push_unique(horizontal);
    }
    push_unique(state.orientation);
    push_unique(0);
    push_unique(1);
    push_unique(2);
    push_unique(3);

    const int current_distance = manhattan_distance(env, state.location, target);
    for (int orientation : orientations)
    {
        const int next = state.location + scheduler_orientation_delta(env, orientation);
        if (next < 0 ||
            next >= static_cast<int>(env.map.size()) ||
            !DefaultPlanner::validateMove(state.location, next, &env))
        {
            continue;
        }
        if (manhattan_distance(env, next, target) < current_distance)
            return orientation;
    }
    return -1;
}

struct IronAssignmentExecutableSlotStats
{
    long long evaluated = 0;
    long long adjustment_sum = 0;
    int forward_ready = 0;
    int turn_needed = 0;
    int uturn_needed = 0;
    int blocked = 0;
    int no_progress = 0;
};

int iron_assignment_executable_slot_adjustment(
    const SharedEnvironment& env,
    const std::unordered_set<int>& occupied_locations,
    int agent_id,
    int target,
    int blocked_penalty,
    int turn_penalty,
    int uturn_penalty,
    int no_progress_penalty,
    int forward_credit,
    IronAssignmentExecutableSlotStats& stats)
{
    stats.evaluated += 1;
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(env.curr_states.size()) ||
        target < 0)
    {
        stats.no_progress += 1;
        stats.adjustment_sum += no_progress_penalty;
        return no_progress_penalty;
    }
    const State& state = env.curr_states[agent_id];
    const int desired =
        scheduler_desired_progress_orientation(env, state, target);
    if (desired < 0)
    {
        stats.no_progress += 1;
        stats.adjustment_sum += no_progress_penalty;
        return no_progress_penalty;
    }

    int adjustment = 0;
    const int next = state.location + scheduler_orientation_delta(env, desired);
    const bool occupied =
        occupied_locations.find(next) != occupied_locations.end() &&
        next != state.location;
    if (occupied)
    {
        adjustment += blocked_penalty;
        stats.blocked += 1;
    }
    if (state.orientation == desired)
    {
        adjustment -= forward_credit;
        stats.forward_ready += 1;
    }
    else if ((state.orientation + 1) % 4 == desired ||
             (state.orientation + 3) % 4 == desired)
    {
        adjustment += turn_penalty;
        stats.turn_needed += 1;
    }
    else
    {
        adjustment += uturn_penalty;
        stats.uturn_needed += 1;
    }
    stats.adjustment_sum += adjustment;
    return adjustment;
}

bool huge_instance_completion_candidate_selection_enabled(
    const SharedEnvironment& env)
{
    return scene_agent_env_int_or_default(
               env,
               "COMPLETION_CANDIDATE_SELECTION_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_CANDIDATE_SELECTION_ENABLE",
                   1)) != 0;
}

int huge_instance_completion_candidate_bin_size(const SharedEnvironment& env)
{
    return std::max(
        8,
        scene_agent_env_int_or_default(
            env,
            "COMPLETION_CANDIDATE_BIN_SIZE",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_CANDIDATE_BIN_SIZE",
                32)));
}

bool huge_instance_completion_congestion_aware_enabled(const SharedEnvironment& env)
{
    const int default_disable_until_timestep =
        iron_harvest_short_horizon_default(env) ? 1000 : 0;
    const bool requested =
        scene_agent_env_int_or_default(
            env,
            "COMPLETION_CONGESTION_AWARE_ENABLE",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_CONGESTION_AWARE_ENABLE",
                is_iron_harvest_profile(env) ? 1 : 0)) != 0;
    if (!requested)
        return false;
    const int now =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    const int disable_until_timestep =
        std::max(0,
                 scene_agent_env_int_or_default(
                     env,
                     "COMPLETION_CONGESTION_AWARE_DISABLE_UNTIL_TIMESTEP",
                     env_int_or_default(
                         "LORR_HUGE_COMPLETION_CONGESTION_AWARE_DISABLE_UNTIL_TIMESTEP",
                         default_disable_until_timestep)));
    if (now < disable_until_timestep)
        return false;
    if (CombinedTrackIronArchitecture::enabled(env))
    {
        if (now <
            CombinedTrackIronArchitecture::completion_congestion_start_timestep(env))
        {
            return false;
        }
    }
    return true;
}

bool city_completion_congestion_aware_enabled(const SharedEnvironment& env)
{
    return scene_agent_env_int_or_default(
               env,
               "COMPLETION_CONGESTION_AWARE_ENABLE",
               env_int_or_default(
                   "LORR_CITY_COMPLETION_CONGESTION_AWARE_ENABLE",
                   is_large_city_profile(env) ? 1 : 0)) != 0;
}

int city_completion_congestion_bin_size(const SharedEnvironment& env)
{
    return std::max(
        8,
        std::min(
            128,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_CONGESTION_BIN_SIZE",
                env_int_or_default(
                    "LORR_CITY_COMPLETION_CONGESTION_BIN_SIZE",
                    32))));
}

int city_completion_congestion_penalty_weight(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            32,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_CONGESTION_PENALTY_WEIGHT",
                env_int_or_default(
                    "LORR_CITY_COMPLETION_CONGESTION_PENALTY_WEIGHT",
                    1))));
}

int city_completion_congestion_penalty_divisor(const SharedEnvironment& env)
{
    const int default_divisor =
        CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::City) &&
                CombinedTrackProfile::scene_matches_agent_scale(
                    env,
                    CombinedTrackProfile::AgentScale::Medium)
            ? 2
            : 1;
    return std::max(
        1,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_CONGESTION_PENALTY_DIVISOR",
                env_int_or_default(
                    "LORR_CITY_COMPLETION_CONGESTION_PENALTY_DIVISOR",
                    default_divisor))));
}

int city_completion_congestion_max_penalty(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_CONGESTION_MAX_PENALTY",
                env_int_or_default(
                    "LORR_CITY_COMPLETION_CONGESTION_MAX_PENALTY",
                    0))));
}

bool scheduler_assignment_congestion_aware_enabled(const SharedEnvironment& env)
{
    return scene_agent_env_int_or_default(
               env,
               "ASSIGNMENT_CONGESTION_AWARE_ENABLE",
               env_int_or_default(
                   "LORR_SCHEDULER_ASSIGNMENT_CONGESTION_AWARE_ENABLE",
                   (scheduler_region_candidate_default_lane_enabled(env) ||
                    CombinedTrackIronArchitecture::enabled(env)) ? 1 : 0)) != 0;
}

int scheduler_assignment_congestion_bin_size(const SharedEnvironment& env)
{
    return std::max(
        8,
        std::min(
            128,
            scene_agent_env_int_or_default(
                env,
                "ASSIGNMENT_CONGESTION_BIN_SIZE",
                env_int_or_default(
                    "LORR_SCHEDULER_ASSIGNMENT_CONGESTION_BIN_SIZE",
                    32))));
}

int scheduler_assignment_congestion_task_weight(const SharedEnvironment& env)
{
    const int default_weight =
        CombinedTrackIronArchitecture::enabled(env)
            ? CombinedTrackIronArchitecture::assignment_congestion_weight(env)
            : 1;
    return std::max(
        0,
        std::min(
            32,
            scene_agent_env_int_or_default(
                env,
                "ASSIGNMENT_CONGESTION_TASK_WEIGHT",
                env_int_or_default(
                    "LORR_SCHEDULER_ASSIGNMENT_CONGESTION_TASK_WEIGHT",
                    default_weight))));
}

int scheduler_assignment_congestion_agent_weight(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            32,
            scene_agent_env_int_or_default(
                env,
                "ASSIGNMENT_CONGESTION_AGENT_WEIGHT",
                env_int_or_default(
                    "LORR_SCHEDULER_ASSIGNMENT_CONGESTION_AGENT_WEIGHT",
                    0))));
}

int scheduler_assignment_congestion_penalty_divisor(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "ASSIGNMENT_CONGESTION_PENALTY_DIVISOR",
                env_int_or_default(
                    "LORR_SCHEDULER_ASSIGNMENT_CONGESTION_PENALTY_DIVISOR",
                    16))));
}

int scheduler_assignment_congestion_max_penalty(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "ASSIGNMENT_CONGESTION_MAX_PENALTY",
                env_int_or_default(
                   "LORR_SCHEDULER_ASSIGNMENT_CONGESTION_MAX_PENALTY",
                   128))));
}

int warehouse_completion_turnover_penalty_weight(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return 0;
    return std::max(
        0,
        std::min(
            32,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_TURNOVER_PENALTY_WEIGHT",
                env_int_or_default(
                    "LORR_WAREHOUSE_COMPLETION_TURNOVER_PENALTY_WEIGHT",
                    0))));
}

int warehouse_completion_turnover_penalty_divisor(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_TURNOVER_PENALTY_DIVISOR",
                env_int_or_default(
                   "LORR_WAREHOUSE_COMPLETION_TURNOVER_PENALTY_DIVISOR",
                   32))));
}

int warehouse_completion_turnover_pickup_credit_weight(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return 0;
    return std::max(
        0,
        std::min(
            32,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_TURNOVER_PICKUP_CREDIT_WEIGHT",
                env_int_or_default(
                    "LORR_WAREHOUSE_COMPLETION_TURNOVER_PICKUP_CREDIT_WEIGHT",
                    0))));
}

int warehouse_completion_turnover_max_penalty(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_TURNOVER_MAX_PENALTY",
                env_int_or_default(
                    "LORR_WAREHOUSE_COMPLETION_TURNOVER_MAX_PENALTY",
                    128))));
}

int warehouse_completion_turnover_bin_size(const SharedEnvironment& env)
{
    return std::max(
        8,
        std::min(
            128,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_TURNOVER_BIN_SIZE",
                env_int_or_default(
                   "LORR_WAREHOUSE_COMPLETION_TURNOVER_BIN_SIZE",
                   32))));
}

int warehouse_completion_turnover_boundary_row_margin(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return 0;
    return std::max(
        0,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_TURNOVER_BOUNDARY_ROW_MARGIN",
                env_int_or_default(
                    "LORR_WAREHOUSE_COMPLETION_TURNOVER_BOUNDARY_ROW_MARGIN",
                    0))));
}

int warehouse_completion_turnover_max_finish_degree(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return -1;
    return std::max(
        -1,
        std::min(
            4,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_TURNOVER_MAX_FINISH_DEGREE",
                env_int_or_default(
                    "LORR_WAREHOUSE_COMPLETION_TURNOVER_MAX_FINISH_DEGREE",
                    -1))));
}

int warehouse_completion_turnover_start_timestep(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return 0;
    return std::max(
        0,
        std::min(
            100000,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_TURNOVER_START_TIMESTEP",
                env_int_or_default(
                    "LORR_WAREHOUSE_COMPLETION_TURNOVER_START_TIMESTEP",
                    0))));
}

int warehouse_completion_turnover_end_timestep(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return 0;
    return std::max(
        0,
        std::min(
            100000,
            scene_agent_env_int_or_default(
                env,
                "COMPLETION_TURNOVER_END_TIMESTEP",
                env_int_or_default(
                    "LORR_WAREHOUSE_COMPLETION_TURNOVER_END_TIMESTEP",
                    0))));
}

int warehouse_handoff_edge_penalty_weight(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return 0;
    return std::max(
        0,
        std::min(
            256,
            scene_agent_env_int_or_default(
                env,
                "HANDOFF_EDGE_PENALTY_WEIGHT",
                env_int_or_default(
                    "LORR_WAREHOUSE_HANDOFF_EDGE_PENALTY_WEIGHT",
                    0))));
}

int warehouse_handoff_edge_boundary_margin(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return 0;
    return std::max(
        1,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "HANDOFF_EDGE_BOUNDARY_MARGIN",
                env_int_or_default(
                    "LORR_WAREHOUSE_HANDOFF_EDGE_BOUNDARY_MARGIN",
                    8))));
}

bool scheduler_region_limited_candidate_extraction_enabled(
    const SharedEnvironment& env)
{
    return scene_agent_env_int_or_default(
               env,
               "SCHEDULER_REGION_LIMITED_CANDIDATE_EXTRACTION_ENABLE",
               env_int_or_default(
                   "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_EXTRACTION_ENABLE",
                   scheduler_region_candidate_default_lane_enabled(env) ? 1 : 0)) != 0;
}

int scheduler_region_limited_candidate_task_multiplier(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            16,
            scene_agent_env_int_or_default(
                env,
                "SCHEDULER_REGION_LIMITED_CANDIDATE_TASK_MULTIPLIER",
                env_int_or_default(
                    "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_TASK_MULTIPLIER",
                    2))));
}

int scheduler_region_limited_candidate_min_tasks(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            8192,
            scene_agent_env_int_or_default(
                env,
                "SCHEDULER_REGION_LIMITED_CANDIDATE_MIN_TASKS",
                env_int_or_default(
                    "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_MIN_TASKS",
                    128))));
}

int scheduler_region_limited_candidate_max_tasks(const SharedEnvironment& env)
{
    int cap = env_int_or_default(
        "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS",
        scheduler_region_candidate_default_lane_enabled(env) ? 256 : 2048);
    cap = scene_agent_env_int_or_default(
        env,
        "SCHEDULER_REGION_LIMITED_CANDIDATE_MAX_TASKS",
        cap);
    if (cap <= 0)
        return std::numeric_limits<int>::max();
    return std::max(1, cap);
}

int scheduler_region_limited_candidate_active_cap_min_tasks(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            8192,
            scene_agent_env_int_or_default(
                env,
                "SCHEDULER_REGION_LIMITED_CANDIDATE_ACTIVE_CAP_MIN_TASKS",
                env_int_or_default(
                    "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_ACTIVE_CAP_MIN_TASKS",
                    scheduler_region_candidate_default_lane_enabled(env) ? 256 : 0))));
}

int scheduler_region_limited_candidate_age_credit_divisor(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "SCHEDULER_REGION_LIMITED_CANDIDATE_AGE_CREDIT_DIVISOR",
                env_int_or_default(
                    "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_AGE_CREDIT_DIVISOR",
                    6))));
}

bool scheduler_region_limited_candidate_balanced_enabled(
    const SharedEnvironment& env)
{
    return scene_agent_env_int_or_default(
               env,
               "SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_ENABLE",
               env_int_or_default(
                   "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_ENABLE",
                   0)) != 0;
}

int scheduler_region_limited_candidate_balanced_min_per_bin(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            128,
            scene_agent_env_int_or_default(
                env,
                "SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_MIN_PER_BIN",
                env_int_or_default(
                    "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_MIN_PER_BIN",
                    4))));
}

int scheduler_region_limited_candidate_balanced_reserve_pct(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_agent_env_int_or_default(
                env,
                "SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_RESERVE_PCT",
                env_int_or_default(
                    "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_RESERVE_PCT",
                    100))));
}

int scheduler_region_limited_candidate_balanced_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_START_TIMESTEP",
            env_int_or_default(
                "LORR_SCHEDULER_REGION_LIMITED_CANDIDATE_BALANCED_START_TIMESTEP",
                0)));
}

int huge_instance_completion_congestion_penalty_weight(const SharedEnvironment& env)
{
    const int default_weight = is_iron_harvest_profile(env) ? 1 : 0;
    return std::max(
        0,
        std::min(
            32,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_CONGESTION_PENALTY_WEIGHT",
                default_weight)));
}

int huge_instance_completion_age_credit_divisor()
{
    return std::max(
        1,
        std::min(
            64,
            env_int_or_default("LORR_HUGE_COMPLETION_AGE_CREDIT_DIVISOR", 6)));
}

bool huge_instance_completion_late_age_credit_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_LATE_AGE_CREDIT_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_ENABLE",
                   0)) != 0;
}

bool huge_instance_completion_late_old_long_penalty_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_ENABLE",
                   0)) != 0;
}

int huge_instance_completion_late_old_long_penalty_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_START_TIMESTEP",
                5000)));
}

int huge_instance_completion_late_old_long_penalty_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_END_TIMESTEP",
                0)));
}

int huge_instance_completion_late_old_long_penalty_min_age(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_MIN_AGE",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_MIN_AGE",
                    4000))));
}

int huge_instance_completion_late_old_long_penalty_min_remaining(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_MIN_REMAINING",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_MIN_REMAINING",
                    800))));
}

int huge_instance_completion_late_old_long_penalty_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            1024,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_WEIGHT",
                    128))));
}

int huge_instance_completion_late_old_long_penalty_max(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_MAX",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_LATE_OLD_LONG_PENALTY_MAX",
                    512))));
}

bool iron_completion_active_set_turnover_score_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_ENABLE",
               env_int_or_default(
                   "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_ENABLE",
                   0)) != 0;
}

int iron_completion_active_set_turnover_score_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_START_TIMESTEP",
            env_int_or_default(
                "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_START_TIMESTEP",
                500)));
}

int iron_completion_active_set_turnover_score_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_END_TIMESTEP",
            env_int_or_default(
                "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_END_TIMESTEP",
                0)));
}

int iron_completion_active_set_turnover_score_min_active(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MIN_ACTIVE",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MIN_ACTIVE",
                    1500))));
}

int iron_completion_active_set_turnover_score_min_final_leg_pct(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MIN_FINAL_LEG_PCT",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MIN_FINAL_LEG_PCT",
                    75))));
}

int iron_completion_active_set_turnover_score_min_remaining(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MIN_REMAINING",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MIN_REMAINING",
                    384))));
}

int iron_completion_active_set_turnover_score_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            2048,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_WEIGHT",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_WEIGHT",
                    2))));
}

int iron_completion_active_set_turnover_score_divisor(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_DIVISOR",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_DIVISOR",
                    16))));
}

int iron_completion_active_set_turnover_score_max_penalty(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MAX_PENALTY",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_MAX_PENALTY",
                    256))));
}

bool iron_completion_active_set_turnover_score_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_completion_active_set_turnover_score_enabled(env) &&
           env_int_or_default(
               "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_STDOUT",
               0) != 0;
}

int iron_completion_active_set_turnover_score_stdout_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            10000,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_STDOUT_INTERVAL",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER_SCORE_STDOUT_INTERVAL",
                    100))));
}

bool huge_instance_completion_finishability_penalty_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_FINISHABILITY_PENALTY_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_FINISHABILITY_PENALTY_ENABLE",
                   0)) != 0;
}

int huge_instance_completion_finishability_penalty_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_FINISHABILITY_PENALTY_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_FINISHABILITY_PENALTY_START_TIMESTEP",
                3000)));
}

int huge_instance_completion_finishability_penalty_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_FINISHABILITY_PENALTY_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_FINISHABILITY_PENALTY_END_TIMESTEP",
                0)));
}

int huge_instance_completion_finishability_penalty_slack(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_FINISHABILITY_PENALTY_SLACK",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_FINISHABILITY_PENALTY_SLACK",
                    256))));
}

int huge_instance_completion_finishability_penalty_divisor(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_FINISHABILITY_PENALTY_DIVISOR",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_FINISHABILITY_PENALTY_DIVISOR",
                    64))));
}

int huge_instance_completion_finishability_penalty_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_FINISHABILITY_PENALTY_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_FINISHABILITY_PENALTY_WEIGHT",
                    8))));
}

int huge_instance_completion_finishability_penalty_max(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_FINISHABILITY_PENALTY_MAX",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_FINISHABILITY_PENALTY_MAX",
                    2048))));
}

bool huge_instance_completion_committed_pressure_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_COMMITTED_PRESSURE_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_ENABLE",
                   0)) != 0;
}

int huge_instance_completion_committed_pressure_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_COMMITTED_PRESSURE_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_START_TIMESTEP",
                2500)));
}

int huge_instance_completion_committed_pressure_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_COMMITTED_PRESSURE_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_END_TIMESTEP",
                0)));
}

int huge_instance_completion_committed_pressure_bin_size(
    const SharedEnvironment& env)
{
    return std::max(
        4,
        std::min(
            256,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_COMMITTED_PRESSURE_BIN_SIZE",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_BIN_SIZE",
                    64))));
}

int huge_instance_completion_committed_pressure_pickup_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_COMMITTED_PRESSURE_PICKUP_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_PICKUP_WEIGHT",
                    1))));
}

int huge_instance_completion_committed_pressure_finish_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_COMMITTED_PRESSURE_FINISH_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_FINISH_WEIGHT",
                    1))));
}

int huge_instance_completion_committed_pressure_agent_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_COMMITTED_PRESSURE_AGENT_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_AGENT_WEIGHT",
                    0))));
}

int huge_instance_completion_committed_pressure_divisor(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_COMMITTED_PRESSURE_DIVISOR",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_DIVISOR",
                    4096))));
}

int huge_instance_completion_committed_pressure_max_penalty(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_COMMITTED_PRESSURE_MAX_PENALTY",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_COMMITTED_PRESSURE_MAX_PENALTY",
                    64))));
}

bool iron_completion_final_leg_finish_pressure_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_ENABLE",
               env_int_or_default(
                   "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_ENABLE",
                   0)) != 0;
}

int iron_completion_final_leg_finish_pressure_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_START_TIMESTEP",
            env_int_or_default(
                "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_START_TIMESTEP",
                500)));
}

int iron_completion_final_leg_finish_pressure_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_END_TIMESTEP",
            env_int_or_default(
                "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_END_TIMESTEP",
                0)));
}

int iron_completion_final_leg_finish_pressure_min_active(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_MIN_ACTIVE",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_MIN_ACTIVE",
                    512))));
}

int iron_completion_final_leg_finish_pressure_min_remaining(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_MIN_REMAINING",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_MIN_REMAINING",
                    128))));
}

int iron_completion_final_leg_finish_pressure_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_WEIGHT",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_WEIGHT",
                    8))));
}

int iron_completion_final_leg_finish_pressure_divisor(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_DIVISOR",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_DIVISOR",
                    16))));
}

int iron_completion_final_leg_finish_pressure_max_penalty(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_MAX_PENALTY",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_MAX_PENALTY",
                    256))));
}

bool iron_completion_final_leg_finish_pressure_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_completion_final_leg_finish_pressure_enabled(env) &&
           env_int_or_default(
               "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_STDOUT",
               0) != 0;
}

int iron_completion_final_leg_finish_pressure_stdout_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            10000,
            scene_agent_env_int_or_default(
                env,
                "IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_STDOUT_INTERVAL",
                env_int_or_default(
                    "LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE_STDOUT_INTERVAL",
                    100))));
}

int huge_instance_completion_late_age_credit_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_LATE_AGE_CREDIT_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_START_TIMESTEP",
                2000)));
}

int huge_instance_completion_late_age_credit_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_LATE_AGE_CREDIT_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_END_TIMESTEP",
                0)));
}

int huge_instance_completion_late_age_credit_divisor(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            256,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_LATE_AGE_CREDIT_DIVISOR",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_DIVISOR",
                    24))));
}

int huge_instance_completion_late_age_credit_max(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_LATE_AGE_CREDIT_MAX",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_LATE_AGE_CREDIT_MAX",
                    64))));
}

bool huge_instance_completion_late_selection_diagnostics_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_ENABLE",
                   0)) != 0;
}

int huge_instance_completion_late_selection_diagnostics_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_START_TIMESTEP",
                2000)));
}

int huge_instance_completion_late_selection_diagnostics_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_END_TIMESTEP",
                0)));
}

int huge_instance_completion_late_selection_diagnostics_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            1000,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_INTERVAL",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_LATE_SELECTION_DIAGNOSTICS_INTERVAL",
                    100))));
}

int huge_instance_completion_pickup_cost_weight()
{
    return std::max(
        0,
        std::min(
            8,
            env_int_or_default("LORR_HUGE_COMPLETION_PICKUP_COST_WEIGHT", 1)));
}

int huge_instance_completion_remaining_cost_weight()
{
    return std::max(
        0,
        std::min(
            8,
            env_int_or_default("LORR_HUGE_COMPLETION_REMAINING_COST_WEIGHT", 1)));
}

bool iron_completion_weighted_score_enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    const bool requested =
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_WEIGHTED_SCORE_ENABLE",
            "IRON_COMPLETION_WEIGHTED_SCORE_ENABLE",
            0) != 0;
    if (!requested)
        return false;
    const int now =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    const int start = std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_WEIGHTED_SCORE_START_TIMESTEP",
            "IRON_COMPLETION_WEIGHTED_SCORE_START_TIMESTEP",
            0));
    const int end = std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_WEIGHTED_SCORE_END_TIMESTEP",
            "IRON_COMPLETION_WEIGHTED_SCORE_END_TIMESTEP",
            0));
    return now >= start && (end <= 0 || now < end);
}

bool iron_completion_route_direction_reserve_requested(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_ENABLE",
               "IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_ENABLE",
               0) != 0;
}

int iron_completion_route_direction_reserve_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_START_TIMESTEP",
            "IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_START_TIMESTEP",
            500));
}

int iron_completion_route_direction_reserve_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_END_TIMESTEP",
            "IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_END_TIMESTEP",
            0));
}

int iron_completion_route_direction_reserve_pct(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_PCT",
                "IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_PCT",
                25)));
}

int iron_completion_route_direction_reserve_max_per_bin(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            512,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_MAX_PER_BIN",
                "IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_MAX_PER_BIN",
                2)));
}

int iron_completion_route_direction_reserve_min_remaining(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_MIN_REMAINING",
                "IRON_COMPLETION_ROUTE_DIRECTION_RESERVE_MIN_REMAINING",
                128)));
}

bool iron_completion_assignment_bucket_gate_requested(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_ENABLE",
               "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_ENABLE",
               0) != 0;
}

bool iron_completion_phase_quota_requested(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_COMPLETION_PHASE_QUOTA_ENABLE",
               "IRON_COMPLETION_PHASE_QUOTA_ENABLE",
               0) != 0;
}

bool iron_completion_phase_quota_fill_requested(
    const SharedEnvironment& env,
    bool phase_split_active_cap_requested)
{
    const int default_value = phase_split_active_cap_requested ? 0 : 1;
    return scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_COMPLETION_PHASE_QUOTA_FILL_ENABLE",
               "IRON_COMPLETION_PHASE_QUOTA_FILL_ENABLE",
               default_value) != 0;
}

int iron_completion_phase_quota_start_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_PHASE_QUOTA_START_TIMESTEP",
            "IRON_COMPLETION_PHASE_QUOTA_START_TIMESTEP",
            500));
}

int iron_completion_phase_quota_end_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_PHASE_QUOTA_END_TIMESTEP",
            "IRON_COMPLETION_PHASE_QUOTA_END_TIMESTEP",
            0));
}

int iron_completion_phase_quota_min_active(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_PHASE_QUOTA_MIN_ACTIVE",
                "IRON_COMPLETION_PHASE_QUOTA_MIN_ACTIVE",
                1500)));
}

int iron_completion_phase_quota_min_final_leg_pct(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_PHASE_QUOTA_MIN_FINAL_LEG_PCT",
                "IRON_COMPLETION_PHASE_QUOTA_MIN_FINAL_LEG_PCT",
                75)));
}

int iron_completion_phase_quota_near_max_total_bucket(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            7,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_PHASE_QUOTA_NEAR_MAX_TOTAL_BUCKET",
                "IRON_COMPLETION_PHASE_QUOTA_NEAR_MAX_TOTAL_BUCKET",
                4)));
}

int iron_completion_phase_quota_near_max_remaining_bucket(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            7,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_PHASE_QUOTA_NEAR_MAX_REMAINING_BUCKET",
                "IRON_COMPLETION_PHASE_QUOTA_NEAR_MAX_REMAINING_BUCKET",
                4)));
}

int iron_completion_phase_quota_near_pct(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_PHASE_QUOTA_NEAR_PCT",
                "IRON_COMPLETION_PHASE_QUOTA_NEAR_PCT",
                90)));
}

bool iron_completion_phase_quota_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_completion_phase_quota_requested(env) &&
           env_int_or_default(
               "LORR_IRON_COMPLETION_PHASE_QUOTA_STDOUT",
               0) != 0;
}

int iron_completion_assignment_bucket_gate_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_START_TIMESTEP",
            "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_START_TIMESTEP",
            500));
}

int iron_completion_assignment_bucket_gate_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_END_TIMESTEP",
            "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_END_TIMESTEP",
            0));
}

int iron_completion_assignment_bucket_gate_max_total_bucket(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            7,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_TOTAL_BUCKET",
                "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_TOTAL_BUCKET",
                4)));
}

int iron_completion_assignment_bucket_gate_max_remaining_bucket(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            7,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_REMAINING_BUCKET",
                "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MAX_REMAINING_BUCKET",
                4)));
}

int iron_completion_assignment_bucket_gate_long_reserve_pct(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_LONG_RESERVE_PCT",
                "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_LONG_RESERVE_PCT",
                10)));
}

int iron_completion_assignment_bucket_gate_min_long_kept(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MIN_LONG_KEPT",
                "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_MIN_LONG_KEPT",
                16)));
}

bool iron_completion_assignment_bucket_gate_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_completion_assignment_bucket_gate_requested(env) &&
           env_int_or_default(
               "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_STDOUT",
               0) != 0;
}

int iron_completion_assignment_bucket_gate_bucket4_reject_direction_mask(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            255,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_REJECT_DIRECTION_MASK",
                "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_REJECT_DIRECTION_MASK",
                0)));
}

int iron_completion_assignment_bucket_gate_bucket4_max_total_cost(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_MAX_TOTAL_COST",
                "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_MAX_TOTAL_COST",
                0)));
}

int iron_completion_assignment_bucket_gate_bucket4_max_remaining_cost(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_MAX_REMAINING_COST",
                "IRON_COMPLETION_ASSIGNMENT_BUCKET_GATE_BUCKET4_MAX_REMAINING_COST",
                0)));
}

bool iron_completion_bucket4_raw_score_requested(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_ENABLE",
               "IRON_COMPLETION_BUCKET4_RAW_SCORE_ENABLE",
               0) != 0;
}

int iron_completion_bucket4_raw_score_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_START_TIMESTEP",
            "IRON_COMPLETION_BUCKET4_RAW_SCORE_START_TIMESTEP",
            0));
}

int iron_completion_bucket4_raw_score_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_END_TIMESTEP",
            "IRON_COMPLETION_BUCKET4_RAW_SCORE_END_TIMESTEP",
            0));
}

int iron_completion_bucket4_raw_score_max_total_cost(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_TOTAL_COST",
                "IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_TOTAL_COST",
                448)));
}

int iron_completion_bucket4_raw_score_max_remaining_cost(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_REMAINING_COST",
                "IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_REMAINING_COST",
                448)));
}

int iron_completion_bucket4_raw_score_weight(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            256,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_WEIGHT",
                "IRON_COMPLETION_BUCKET4_RAW_SCORE_WEIGHT",
                1)));
}

int iron_completion_bucket4_raw_score_divisor(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            1024,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_DIVISOR",
                "IRON_COMPLETION_BUCKET4_RAW_SCORE_DIVISOR",
                16)));
}

int iron_completion_bucket4_raw_score_max_penalty(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_PENALTY",
                "IRON_COMPLETION_BUCKET4_RAW_SCORE_MAX_PENALTY",
                64)));
}

bool iron_completion_horizon_fit_reserve_requested(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_scoped_lorr_env_int_or_default(
               env,
               "LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_ENABLE",
               "IRON_COMPLETION_HORIZON_FIT_RESERVE_ENABLE",
               0) != 0;
}

int iron_completion_horizon_fit_reserve_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_START_TIMESTEP",
            "IRON_COMPLETION_HORIZON_FIT_RESERVE_START_TIMESTEP",
            500));
}

int iron_completion_horizon_fit_reserve_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_scoped_lorr_env_int_or_default(
            env,
            "LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_END_TIMESTEP",
            "IRON_COMPLETION_HORIZON_FIT_RESERVE_END_TIMESTEP",
            0));
}

int iron_completion_horizon_fit_reserve_pct(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_PCT",
                "IRON_COMPLETION_HORIZON_FIT_RESERVE_PCT",
                25)));
}

int iron_completion_horizon_fit_reserve_slack(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            5000,
            scene_scoped_lorr_env_int_or_default(
                env,
                "LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_SLACK",
                "IRON_COMPLETION_HORIZON_FIT_RESERVE_SLACK",
                100)));
}

bool iron_completion_horizon_fit_reserve_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_completion_horizon_fit_reserve_requested(env) &&
           env_int_or_default(
               "LORR_IRON_COMPLETION_HORIZON_FIT_RESERVE_STDOUT",
               0) != 0;
}

int iron_completion_route_direction_bin(
    const SharedEnvironment& env,
    int pickup_location,
    int finish_location)
{
    if (env.cols <= 0 ||
        pickup_location < 0 ||
        finish_location < 0 ||
        pickup_location >= static_cast<int>(env.map.size()) ||
        finish_location >= static_cast<int>(env.map.size()) ||
        pickup_location == finish_location)
    {
        return -1;
    }

    const int pickup_row = pickup_location / env.cols;
    const int pickup_col = pickup_location % env.cols;
    const int finish_row = finish_location / env.cols;
    const int finish_col = finish_location % env.cols;
    const int row_delta = finish_row - pickup_row;
    const int col_delta = finish_col - pickup_col;
    const int abs_row = std::abs(row_delta);
    const int abs_col = std::abs(col_delta);
    if (abs_row == 0 && abs_col == 0)
        return -1;

    if (abs_row * 2 <= abs_col)
        return col_delta > 0 ? 0 : 4;
    if (abs_col * 2 <= abs_row)
        return row_delta > 0 ? 2 : 6;
    if (row_delta > 0 && col_delta > 0)
        return 1;
    if (row_delta > 0 && col_delta < 0)
        return 3;
    if (row_delta < 0 && col_delta < 0)
        return 5;
    if (row_delta < 0 && col_delta > 0)
        return 7;
    return -1;
}

bool huge_instance_completion_finish_diversity_enabled()
{
    return env_int_or_default(
               "LORR_HUGE_COMPLETION_FINISH_DIVERSITY_ENABLE", 0) != 0;
}

int huge_instance_completion_finish_diversity_reserve_pct()
{
    return std::max(
        0,
        std::min(
            75,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_FINISH_DIVERSITY_RESERVE_PCT", 20)));
}

int huge_instance_completion_finish_diversity_max_per_bin()
{
    return std::max(
        1,
        std::min(
            64,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_FINISH_DIVERSITY_MAX_PER_BIN", 4)));
}

bool huge_instance_completion_pairing_credit_enabled()
{
    return env_int_or_default(
               "LORR_HUGE_COMPLETION_PAIRING_CREDIT_ENABLE", 0) != 0;
}

int huge_instance_completion_pairing_credit_slack()
{
    return std::max(
        0,
        std::min(
            256,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_PAIRING_CREDIT_SLACK", 16)));
}

int huge_instance_completion_pairing_credit_max_agents()
{
    return std::max(
        1,
        std::min(
            64,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_PAIRING_CREDIT_MAX_AGENTS", 8)));
}

int huge_instance_completion_pairing_credit_weight()
{
    return std::max(
        0,
        std::min(
            64,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_PAIRING_CREDIT_WEIGHT", 4)));
}

int huge_instance_completion_pickup_density_penalty_weight(
    const SharedEnvironment& env)
{
    const int default_weight = is_iron_harvest_profile(env) ? 2 : 0;
    return std::max(
        0,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_PICKUP_DENSITY_PENALTY_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_PICKUP_DENSITY_PENALTY_WEIGHT",
                    default_weight))));
}

int huge_instance_completion_pickup_density_credit_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_PICKUP_DENSITY_CREDIT_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_PICKUP_DENSITY_CREDIT_WEIGHT",
                    0))));
}

int huge_instance_completion_pickup_density_penalty_free_count(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            256,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_PICKUP_DENSITY_PENALTY_FREE_COUNT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_PICKUP_DENSITY_PENALTY_FREE_COUNT",
                    2))));
}

int huge_instance_completion_pickup_density_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_PICKUP_DENSITY_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_PICKUP_DENSITY_START_TIMESTEP",
                0)));
}

int huge_instance_completion_pickup_density_end_timestep(
    const SharedEnvironment& env)
{
    const int default_timestep = is_iron_harvest_profile(env) ? 2000 : 0;
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_PICKUP_DENSITY_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_PICKUP_DENSITY_END_TIMESTEP",
                default_timestep)));
}

bool huge_instance_iron_congestion_task_score_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    const int default_enabled =
        CombinedTrackIronArchitecture::enabled(env) ? 1 : 0;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_IRON_CONGESTION_TASK_SCORE_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_IRON_CONGESTION_TASK_SCORE_ENABLE",
                   default_enabled)) != 0;
}

int huge_instance_iron_congestion_pickup_agent_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_IRON_CONGESTION_PICKUP_AGENT_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_IRON_CONGESTION_PICKUP_AGENT_WEIGHT",
                    1))));
}

int huge_instance_iron_congestion_pickup_task_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_IRON_CONGESTION_PICKUP_TASK_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_IRON_CONGESTION_PICKUP_TASK_WEIGHT",
                    2))));
}

int huge_instance_iron_congestion_finish_agent_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_IRON_CONGESTION_FINISH_AGENT_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_IRON_CONGESTION_FINISH_AGENT_WEIGHT",
                    0))));
}

int huge_instance_iron_congestion_free_agent_credit_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_IRON_CONGESTION_FREE_AGENT_CREDIT_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_IRON_CONGESTION_FREE_AGENT_CREDIT_WEIGHT",
                    1))));
}

int huge_instance_iron_congestion_escape_credit_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_IRON_CONGESTION_ESCAPE_CREDIT_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_IRON_CONGESTION_ESCAPE_CREDIT_WEIGHT",
                    0))));
}

int huge_instance_iron_congestion_divisor(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_IRON_CONGESTION_DIVISOR",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_IRON_CONGESTION_DIVISOR",
                    16))));
}

int huge_instance_iron_congestion_max_adjustment(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_IRON_CONGESTION_MAX_ADJUSTMENT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_IRON_CONGESTION_MAX_ADJUSTMENT",
                    256))));
}

int huge_instance_iron_congestion_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_IRON_CONGESTION_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_IRON_CONGESTION_START_TIMESTEP",
                0)));
}

int huge_instance_iron_congestion_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_IRON_CONGESTION_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_IRON_CONGESTION_END_TIMESTEP",
                2000)));
}

bool huge_instance_iron_congestion_diagnostics_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_IRON_CONGESTION_DIAGNOSTICS_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_IRON_CONGESTION_DIAGNOSTICS_ENABLE",
                   0)) != 0;
}

int huge_instance_iron_congestion_diagnostics_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            1000,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_IRON_CONGESTION_DIAGNOSTICS_INTERVAL",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_IRON_CONGESTION_DIAGNOSTICS_INTERVAL",
                    50))));
}

bool huge_instance_completion_structural_diagnostics_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_STRUCTURAL_DIAGNOSTICS_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_STRUCTURAL_DIAGNOSTICS_ENABLE",
                   0)) != 0;
}

int huge_instance_completion_structural_diagnostics_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            1000,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_STRUCTURAL_DIAGNOSTICS_INTERVAL",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_STRUCTURAL_DIAGNOSTICS_INTERVAL",
                    50))));
}

bool huge_instance_completion_structural_filter_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_STRUCTURAL_FILTER_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_STRUCTURAL_FILTER_ENABLE",
                   0)) != 0;
}

bool huge_instance_completion_structural_pickup_filter_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    const int default_value =
        huge_instance_completion_structural_filter_enabled(env) ? 1 : 0;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_STRUCTURAL_PICKUP_FILTER_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_STRUCTURAL_PICKUP_FILTER_ENABLE",
                   default_value)) != 0;
}

bool huge_instance_completion_structural_finish_filter_enabled(
    const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    const int default_value =
        huge_instance_completion_structural_filter_enabled(env) ? 1 : 0;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_COMPLETION_STRUCTURAL_FINISH_FILTER_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_COMPLETION_STRUCTURAL_FINISH_FILTER_ENABLE",
                   default_value)) != 0;
}

int huge_instance_completion_structural_filter_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_STRUCTURAL_FILTER_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_STRUCTURAL_FILTER_START_TIMESTEP",
                0)));
}

int huge_instance_completion_structural_filter_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_STRUCTURAL_FILTER_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_STRUCTURAL_FILTER_END_TIMESTEP",
                0)));
}

int huge_instance_completion_structural_filter_streak_threshold(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            20,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_STRUCTURAL_FILTER_STREAK_THRESHOLD",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_STRUCTURAL_FILTER_STREAK_THRESHOLD",
                    3))));
}

int huge_instance_completion_structural_hot_min_selected(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_STRUCTURAL_HOT_MIN_SELECTED",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_STRUCTURAL_HOT_MIN_SELECTED",
                    3))));
}

int huge_instance_completion_structural_hot_min_pct(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            100,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_STRUCTURAL_HOT_MIN_PCT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_STRUCTURAL_HOT_MIN_PCT",
                    35))));
}

int huge_instance_completion_structural_pickup_penalty_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_STRUCTURAL_PICKUP_PENALTY_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_STRUCTURAL_PICKUP_PENALTY_WEIGHT",
                    16))));
}

int huge_instance_completion_structural_finish_penalty_weight(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_STRUCTURAL_FINISH_PENALTY_WEIGHT",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_STRUCTURAL_FINISH_PENALTY_WEIGHT",
                    8))));
}

int huge_instance_completion_structural_max_penalty(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_agent_env_int_or_default(
                env,
                "HUGE_COMPLETION_STRUCTURAL_MAX_PENALTY",
                env_int_or_default(
                    "LORR_HUGE_COMPLETION_STRUCTURAL_MAX_PENALTY",
                    256))));
}

bool huge_instance_assignment_diagnostics_enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "HUGE_ASSIGNMENT_DIAGNOSTICS_ENABLE",
               env_int_or_default(
                   "LORR_HUGE_ASSIGNMENT_DIAGNOSTICS_ENABLE", 0)) != 0;
}

int huge_instance_assignment_diagnostics_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            1000,
            scene_agent_env_int_or_default(
                env,
                "HUGE_ASSIGNMENT_DIAGNOSTICS_INTERVAL",
                env_int_or_default(
                    "LORR_HUGE_ASSIGNMENT_DIAGNOSTICS_INTERVAL", 100))));
}

int huge_instance_assignment_diagnostics_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_ASSIGNMENT_DIAGNOSTICS_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_ASSIGNMENT_DIAGNOSTICS_START_TIMESTEP", 0)));
}

int huge_instance_assignment_diagnostics_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_ASSIGNMENT_DIAGNOSTICS_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_ASSIGNMENT_DIAGNOSTICS_END_TIMESTEP", 0)));
}

bool huge_instance_assignment_diagnostics_in_window(
    const SharedEnvironment& env,
    int timestep)
{
    const int start_timestep =
        huge_instance_assignment_diagnostics_start_timestep(env);
    const int end_timestep =
        huge_instance_assignment_diagnostics_end_timestep(env);
    return timestep >= start_timestep &&
           (end_timestep <= 0 || timestep <= end_timestep);
}

bool huge_instance_completion_guided_refine_enabled(const SharedEnvironment& env)
{
    (void) env;
    return env_int_or_default(
               "LORR_HUGE_COMPLETION_GUIDED_REFINE_ENABLE",
               0) != 0;
}

int huge_instance_completion_guided_refine_multiplier()
{
    return std::max(
        1,
        std::min(
            8,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_GUIDED_REFINE_MULTIPLIER", 2)));
}

int huge_instance_completion_guided_refine_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_GUIDED_REFINE_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_GUIDED_REFINE_START_TIMESTEP",
                0)));
}

int huge_instance_completion_guided_refine_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_GUIDED_REFINE_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_GUIDED_REFINE_END_TIMESTEP",
                0)));
}

bool huge_instance_completion_guided_reject_enabled(const SharedEnvironment& env)
{
    (void) env;
    return env_int_or_default(
               "LORR_HUGE_COMPLETION_GUIDED_REJECT_ENABLE",
               0) != 0;
}

int huge_instance_completion_guided_reject_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_GUIDED_REJECT_START_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_GUIDED_REJECT_START_TIMESTEP",
                0)));
}

int huge_instance_completion_guided_reject_end_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "HUGE_COMPLETION_GUIDED_REJECT_END_TIMESTEP",
            env_int_or_default(
                "LORR_HUGE_COMPLETION_GUIDED_REJECT_END_TIMESTEP",
                0)));
}

int huge_instance_completion_guided_reject_abs_delta()
{
    return std::max(
        0,
        std::min(
            512,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_GUIDED_REJECT_ABS_DELTA", 64)));
}

int huge_instance_completion_guided_reject_ratio_pct()
{
    return std::max(
        100,
        std::min(
            1000,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_GUIDED_REJECT_RATIO_PCT", 175)));
}

int huge_instance_completion_guided_probe_max_agents()
{
    const int cap =
        env_int_or_default("LORR_HUGE_COMPLETION_GUIDED_PROBE_MAX_AGENTS", 256);
    if (cap <= 0)
        return std::numeric_limits<int>::max();
    return std::max(1, std::min(8192, cap));
}

int huge_instance_completion_guided_probe_radius_bins()
{
    return std::max(
        0,
        std::min(
            8,
            env_int_or_default(
                "LORR_HUGE_COMPLETION_GUIDED_PROBE_RADIUS_BINS", 1)));
}

bool scheduler_guided_task_suffix_enabled(const SharedEnvironment& env)
{
    bool forced = false;
    if (env_flag_override("LORR_SCHEDULER_GUIDED_TASK_SUFFIX_ENABLE", forced))
        return forced;
    if (is_large_city_profile(env))
        return false;
    return true;
}

int scheduler_task_suffix_weight_pct()
{
    return std::max(
        0,
        std::min(
            400,
            env_int_or_default("LORR_SCHEDULER_TASK_SUFFIX_WEIGHT_PCT", 100)));
}

int scheduler_refined_task_top_k(const SharedEnvironment& env)
{
    const int default_top_k = 8;
    int top_k = default_top_k;
    top_k = env_int_or_default("LORR_SCHEDULER_REFINED_TASK_TOP_K", top_k);
    top_k = scene_agent_env_int_or_default(env, "REFINED_TASK_TOP_K", top_k);
    return std::max(1, std::min(64, top_k));
}

int random_task_popularity_penalty_weight(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Random))
    {
        return 0;
    }
    return std::max(
        0,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "TASK_POPULARITY_PENALTY_WEIGHT",
                env_int_or_default(
                    "LORR_RANDOM_TASK_POPULARITY_PENALTY_WEIGHT",
                    0))));
}

int random_task_popularity_penalty_max(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            1024,
            scene_agent_env_int_or_default(
                env,
                "TASK_POPULARITY_MAX_PENALTY",
                env_int_or_default(
                    "LORR_RANDOM_TASK_POPULARITY_MAX_PENALTY",
                    128))));
}

int random_task_popularity_penalty_near_tie_delta(const SharedEnvironment& env)
{
    return std::max(
        -1,
        std::min(
            256,
            scene_agent_env_int_or_default(
                env,
                "TASK_POPULARITY_NEAR_TIE_DELTA",
                env_int_or_default(
                    "LORR_RANDOM_TASK_POPULARITY_NEAR_TIE_DELTA",
                    -1))));
}

int random_task_popularity_start_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "TASK_POPULARITY_START_TIMESTEP",
            env_int_or_default(
                "LORR_RANDOM_TASK_POPULARITY_START_TIMESTEP",
                0)));
}

int random_task_popularity_end_timestep(const SharedEnvironment& env)
{
    return std::max(
        -1,
        scene_agent_env_int_or_default(
            env,
            "TASK_POPULARITY_END_TIMESTEP",
            env_int_or_default(
                "LORR_RANDOM_TASK_POPULARITY_END_TIMESTEP",
                -1)));
}

bool random_task_popularity_fallback_enabled(const SharedEnvironment& env)
{
    return scene_agent_env_int_or_default(
               env,
               "TASK_POPULARITY_FALLBACK_ENABLE",
               env_int_or_default(
                   "LORR_RANDOM_TASK_POPULARITY_FALLBACK_ENABLE",
                   1)) != 0;
}

int random_task_age_credit_divisor(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Random))
    {
        return 0;
    }
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "TASK_AGE_CREDIT_DIVISOR",
            env_int_or_default(
                "LORR_RANDOM_TASK_AGE_CREDIT_DIVISOR",
                0)));
}

int random_task_age_credit_max(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            256,
            scene_agent_env_int_or_default(
                env,
                "TASK_AGE_CREDIT_MAX",
                env_int_or_default(
                    "LORR_RANDOM_TASK_AGE_CREDIT_MAX",
                    0))));
}

int random_task_age_credit_start_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "TASK_AGE_CREDIT_START_TIMESTEP",
            env_int_or_default(
                "LORR_RANDOM_TASK_AGE_CREDIT_START_TIMESTEP",
                0)));
}

int random_task_age_credit_end_timestep(const SharedEnvironment& env)
{
    return std::max(
        -1,
        scene_agent_env_int_or_default(
            env,
            "TASK_AGE_CREDIT_END_TIMESTEP",
            env_int_or_default(
                "LORR_RANDOM_TASK_AGE_CREDIT_END_TIMESTEP",
                -1)));
}

int room_portal_task_adjustment(const SharedEnvironment& env)
{
    const int default_adjustment =
        CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room)
            ? 16
            : 0;
    return std::max(
        -512,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_TASK_ADJUSTMENT",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_TASK_ADJUSTMENT",
                    default_adjustment))));
}

int room_portal_task_radius(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            16,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_TASK_RADIUS",
                env_int_or_default("LORR_ROOM_PORTAL_TASK_RADIUS", 2))));
}

int room_portal_task_min_distance(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            16,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_TASK_MIN_DISTANCE",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_TASK_MIN_DISTANCE",
                    0))));
}

int room_portal_task_early_radius(
    const SharedEnvironment& env,
    int fallback_radius)
{
    return std::max(
        0,
        std::min(
            16,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_TASK_EARLY_RADIUS",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_TASK_EARLY_RADIUS",
                    fallback_radius))));
}

int room_portal_task_start_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100000,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_TASK_START_TIMESTEP",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_TASK_START_TIMESTEP",
                    0))));
}

int room_portal_task_early_end_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100000,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_TASK_EARLY_END_TIMESTEP",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_TASK_EARLY_END_TIMESTEP",
                    0))));
}

int room_portal_task_component_mode(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            2,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_TASK_COMPONENT_MODE",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_TASK_COMPONENT_MODE",
                    0))));
}

int room_portal_task_structure_mode(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            3,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_TASK_STRUCTURE_MODE",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_TASK_STRUCTURE_MODE",
                    0))));
}

int room_portal_edge_adjustment(const SharedEnvironment& env)
{
    return std::max(
        -512,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_EDGE_ADJUSTMENT",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_EDGE_ADJUSTMENT",
                    0))));
}

int room_portal_edge_component_mode(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            2,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_EDGE_COMPONENT_MODE",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_EDGE_COMPONENT_MODE",
                    0))));
}

int room_portal_edge_end_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100000,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_EDGE_END_TIMESTEP",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_EDGE_END_TIMESTEP",
                    100000))));
}

int room_portal_edge_approach_mode(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            2,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_EDGE_APPROACH_MODE",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_EDGE_APPROACH_MODE",
                    0))));
}

int room_portal_edge_max_agent_portal_distance(const SharedEnvironment& env)
{
    return std::max(
        -1,
        std::min(
            64,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_EDGE_MAX_AGENT_PORTAL_DISTANCE",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_EDGE_MAX_AGENT_PORTAL_DISTANCE",
                    -1))));
}

int room_task_age_credit_divisor(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return 0;
    }
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "TASK_AGE_CREDIT_DIVISOR",
            env_int_or_default("LORR_ROOM_TASK_AGE_CREDIT_DIVISOR", 0)));
}

int room_task_age_credit_max(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return 0;
    }
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "TASK_AGE_CREDIT_MAX",
            env_int_or_default("LORR_ROOM_TASK_AGE_CREDIT_MAX", 16)));
}

int room_task_age_credit_start_timestep(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return 0;
    }
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "TASK_AGE_CREDIT_START_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_TASK_AGE_CREDIT_START_TIMESTEP",
                0)));
}

int room_task_age_credit_end_timestep(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return std::max(
        -1,
        scene_agent_env_int_or_default(
            env,
            "TASK_AGE_CREDIT_END_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_TASK_AGE_CREDIT_END_TIMESTEP",
                -1)));
}

int room_portal_popularity_penalty_weight(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return 0;
    }
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "PORTAL_POPULARITY_PENALTY_WEIGHT",
            env_int_or_default(
                "LORR_ROOM_PORTAL_POPULARITY_PENALTY_WEIGHT",
                0)));
}

int room_portal_popularity_penalty_max(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return 0;
    }
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "PORTAL_POPULARITY_PENALTY_MAX",
            env_int_or_default(
                "LORR_ROOM_PORTAL_POPULARITY_PENALTY_MAX",
                8)));
}

int room_portal_popularity_penalty_radius(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return std::max(
        -1,
        scene_agent_env_int_or_default(
            env,
            "PORTAL_POPULARITY_PENALTY_RADIUS",
            env_int_or_default(
                "LORR_ROOM_PORTAL_POPULARITY_PENALTY_RADIUS",
                2)));
}

int room_portal_popularity_penalty_near_tie_delta(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return std::max(
        -1,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "PORTAL_POPULARITY_PENALTY_NEAR_TIE_DELTA",
                env_int_or_default(
                    "LORR_ROOM_PORTAL_POPULARITY_PENALTY_NEAR_TIE_DELTA",
                    -1))));
}

int room_portal_repair_max_delta(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return scene_agent_env_int_or_default(
        env,
        "PORTAL_REPAIR_MAX_DELTA",
        env_int_or_default("LORR_ROOM_PORTAL_REPAIR_MAX_DELTA", -1));
}

int room_portal_repair_max_swaps(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return 0;
    }
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "PORTAL_REPAIR_MAX_SWAPS",
            env_int_or_default("LORR_ROOM_PORTAL_REPAIR_MAX_SWAPS", 8)));
}

int room_portal_repair_radius(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return std::max(
        -1,
        scene_agent_env_int_or_default(
            env,
            "PORTAL_REPAIR_RADIUS",
            env_int_or_default("LORR_ROOM_PORTAL_REPAIR_RADIUS", 2)));
}

bool is_large_warehouse_instance(const SharedEnvironment& env)
{
    return env.num_of_agents >= 1000 &&
           CombinedTrackProfile::scene_matches_profile(
               env,
               CombinedTrackProfile::SceneProfile::Warehouse);
}

int scheduler_observed_timestep(const SharedEnvironment& env)
{
    return env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
}

bool scheduler_region_candidate_default_lane_enabled(const SharedEnvironment& env)
{
    if (is_large_warehouse_instance(env))
        return true;

    return CombinedTrackProfile::scene_matches_profile(
               env,
               CombinedTrackProfile::SceneProfile::Random) &&
           env.num_of_agents >= 400;
}

int warehouse_active_task_cap(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return std::numeric_limits<int>::max();

    // Large warehouse instances gridlock when all revealed tasks enter the
    // second-leg flow at once. Keep enough active tasks to sustain throughput
    // while leaving corridor capacity for completed-task turnover.
    const int cap =
        scene_agent_env_int_or_default(env, "ACTIVE_TASK_CAP", 496);
    if (cap <= 0)
        return std::numeric_limits<int>::max();

    int effective_cap = cap;
    const int early_end_timestep = scene_agent_env_int_or_default(
        env,
        "ACTIVE_TASK_EARLY_END_TIMESTEP",
        env_int_or_default("LORR_WAREHOUSE_ACTIVE_TASK_EARLY_END_TIMESTEP", 0));
    if (early_end_timestep > 0 &&
        scheduler_observed_timestep(env) < early_end_timestep)
    {
        const int early_cap = scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_EARLY_CAP",
            env_int_or_default("LORR_WAREHOUSE_ACTIVE_TASK_EARLY_CAP", 384));
        if (early_cap > 0)
            effective_cap = early_cap;
    }

    return std::max(1, std::min(effective_cap, std::max(1, env.num_of_agents)));
}

int warehouse_active_task_pressure_adjustment(
    const SharedEnvironment& env,
    int active_task_cap,
    int active_assignments,
    int free_agent_count,
    int free_task_count)
{
    if (!is_large_warehouse_instance(env))
        return active_task_cap;

    const int delta = scene_agent_env_int_or_default(
        env,
        "ACTIVE_TASK_PRESSURE_DELTA",
        env_int_or_default("LORR_WAREHOUSE_ACTIVE_TASK_PRESSURE_DELTA", 0));
    if (delta == 0)
        return active_task_cap;

    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_START_TIMESTEP",
            env_int_or_default(
                "LORR_WAREHOUSE_ACTIVE_TASK_PRESSURE_START_TIMESTEP",
                0)));
    const int end_timestep = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_END_TIMESTEP",
            env_int_or_default(
                "LORR_WAREHOUSE_ACTIVE_TASK_PRESSURE_END_TIMESTEP",
                0)));
    if (timestep < start_timestep ||
        (end_timestep > 0 && timestep >= end_timestep))
    {
        return active_task_cap;
    }

    const int max_budget = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_MAX_BUDGET",
            env_int_or_default(
                "LORR_WAREHOUSE_ACTIVE_TASK_PRESSURE_MAX_BUDGET",
                0)));
    const int current_budget = std::max(0, active_task_cap - active_assignments);
    if (current_budget > max_budget)
        return active_task_cap;

    const int min_free_agents = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_MIN_FREE_AGENTS",
            env_int_or_default(
                "LORR_WAREHOUSE_ACTIVE_TASK_PRESSURE_MIN_FREE_AGENTS",
                0)));
    if (free_agent_count < min_free_agents)
        return active_task_cap;

    const int min_free_tasks = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_MIN_FREE_TASKS",
            env_int_or_default(
                "LORR_WAREHOUSE_ACTIVE_TASK_PRESSURE_MIN_FREE_TASKS",
                0)));
    if (free_task_count < min_free_tasks)
        return active_task_cap;

    const int adjusted_cap = std::max(
        1,
        std::min(
            active_task_cap + delta,
            std::max(1, env.num_of_agents)));
    if (adjusted_cap == active_task_cap)
        return active_task_cap;

    LORR_PROFILE_COUNT(
        "combined.scheduler.warehouse_active_task_pressure_applied");
    LORR_PROFILE_ADD(
        "combined.scheduler.warehouse_active_task_pressure_delta",
        adjusted_cap - active_task_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.warehouse_active_task_pressure_base_cap",
        active_task_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.warehouse_active_task_pressure_budget",
        current_budget);
    LORR_PROFILE_ADD(
        "combined.scheduler.warehouse_active_task_pressure_free_agents",
        free_agent_count);
    LORR_PROFILE_ADD(
        "combined.scheduler.warehouse_active_task_pressure_free_tasks",
        free_task_count);
    return adjusted_cap;
}

int warehouse_active_task_adaptive_adjustment(
    const SharedEnvironment& env,
    int active_task_cap,
    int active_assignments,
    int free_agent_count,
    int free_task_count)
{
    if (!is_large_warehouse_instance(env))
        return active_task_cap;

    const int enabled = scene_agent_env_int_or_default(
        env,
        "ACTIVE_TASK_ADAPTIVE_ENABLE",
        env_int_or_default("LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_ENABLE", 0));
    if (enabled == 0)
        return active_task_cap;

    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_ADAPTIVE_START_TIMESTEP",
            env_int_or_default(
                "LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_START_TIMESTEP",
                0)));
    const int end_timestep = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_ADAPTIVE_END_TIMESTEP",
            env_int_or_default(
                "LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_END_TIMESTEP",
                0)));
    if (timestep < start_timestep ||
        (end_timestep > 0 && timestep >= end_timestep))
    {
        return active_task_cap;
    }

    const int low_cap = std::max(
        1,
        std::min(
            scene_agent_env_int_or_default(
                env,
                "ACTIVE_TASK_ADAPTIVE_LOW_CAP",
                env_int_or_default(
                    "LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_LOW_CAP",
                    active_task_cap)),
            active_task_cap));
    if (low_cap >= active_task_cap)
        return active_task_cap;

    const int saturated_min = std::max(
        1,
        std::min(
            scene_agent_env_int_or_default(
                env,
                "ACTIVE_TASK_ADAPTIVE_SATURATED_MIN",
                env_int_or_default(
                    "LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_SATURATED_MIN",
                    low_cap)),
            active_task_cap));
    const int restore_active_max = std::max(
        0,
        std::min(
            scene_agent_env_int_or_default(
                env,
                "ACTIVE_TASK_ADAPTIVE_RESTORE_ACTIVE_MAX",
                env_int_or_default(
                    "LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_RESTORE_ACTIVE_MAX",
                    std::max(0, low_cap - 32))),
            active_task_cap));
    const int min_free_agents = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_ADAPTIVE_MIN_FREE_AGENTS",
            env_int_or_default(
                "LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_MIN_FREE_AGENTS",
                0)));
    const int min_free_tasks = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_ADAPTIVE_MIN_FREE_TASKS",
            env_int_or_default(
                "LORR_WAREHOUSE_ACTIVE_TASK_ADAPTIVE_MIN_FREE_TASKS",
                0)));

    WarehouseAdaptiveCapState& state = warehouse_adaptive_cap_state[&env];
    if (active_assignments >= saturated_min)
        state.saturated_seen = true;
    if (state.restricted &&
        state.saturated_seen &&
        active_assignments <= restore_active_max &&
        free_agent_count >= min_free_agents &&
        free_task_count >= min_free_tasks)
    {
        state.restricted = false;
        LORR_PROFILE_COUNT(
            "combined.scheduler.warehouse_active_task_adaptive_restored");
    }

    const int adjusted_cap = state.restricted ? low_cap : active_task_cap;
    if (adjusted_cap != active_task_cap)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.warehouse_active_task_adaptive_restricted");
    }
    LORR_PROFILE_ADD(
        "combined.scheduler.warehouse_active_task_adaptive_cap",
        adjusted_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.warehouse_active_task_adaptive_active",
        active_assignments);
    LORR_PROFILE_ADD(
        "combined.scheduler.warehouse_active_task_adaptive_restricted_state",
        state.restricted ? 1 : 0);
    LORR_PROFILE_ADD(
        "combined.scheduler.warehouse_active_task_adaptive_saturated_seen",
        state.saturated_seen ? 1 : 0);
    return adjusted_cap;
}

int room_active_task_cap(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return std::numeric_limits<int>::max();
    }

    const int cap = scene_agent_env_int_or_default(env, "ACTIVE_TASK_CAP", 105);
    if (cap <= 0)
        return std::numeric_limits<int>::max();

    int effective_cap = cap;
    const int early_end_timestep = scene_agent_env_int_or_default(
        env,
        "ACTIVE_TASK_EARLY_END_TIMESTEP",
        env_int_or_default("LORR_ROOM_ACTIVE_TASK_EARLY_END_TIMESTEP", 0));
    if (early_end_timestep > 0 &&
        scheduler_observed_timestep(env) < early_end_timestep)
    {
        const int early_cap = scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_EARLY_CAP",
            env_int_or_default("LORR_ROOM_ACTIVE_TASK_EARLY_CAP", 0));
        if (early_cap > 0)
            effective_cap = early_cap;
    }

    return std::max(1, std::min(effective_cap, std::max(1, env.num_of_agents)));
}

int room_active_task_pressure_adjustment(
    const SharedEnvironment& env,
    int active_task_cap,
    int active_assignments,
    int free_agent_count,
    int free_task_count)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return active_task_cap;
    }

    const int delta = scene_agent_env_int_or_default(
        env,
        "ACTIVE_TASK_PRESSURE_DELTA",
        env_int_or_default("LORR_ROOM_ACTIVE_TASK_PRESSURE_DELTA", 0));
    if (delta == 0)
        return active_task_cap;

    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_START_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_PRESSURE_START_TIMESTEP",
                0)));
    const int end_timestep = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_END_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_PRESSURE_END_TIMESTEP",
                0)));
    if (timestep < start_timestep ||
        (end_timestep > 0 && timestep >= end_timestep))
    {
        return active_task_cap;
    }

    const int max_budget = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_MAX_BUDGET",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_PRESSURE_MAX_BUDGET",
                0)));
    const int current_budget = std::max(0, active_task_cap - active_assignments);
    if (current_budget > max_budget)
        return active_task_cap;

    const int min_free_agents = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_MIN_FREE_AGENTS",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_PRESSURE_MIN_FREE_AGENTS",
                0)));
    if (free_agent_count < min_free_agents)
        return active_task_cap;

    const int min_free_tasks = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_PRESSURE_MIN_FREE_TASKS",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_PRESSURE_MIN_FREE_TASKS",
                0)));
    if (free_task_count < min_free_tasks)
        return active_task_cap;

    const int adjusted_cap = std::max(
        1,
        std::min(
            active_task_cap + delta,
            std::max(1, env.num_of_agents)));
    if (adjusted_cap == active_task_cap)
        return active_task_cap;

    LORR_PROFILE_COUNT("combined.scheduler.room_active_task_pressure_applied");
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_pressure_delta",
        adjusted_cap - active_task_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_pressure_base_cap",
        active_task_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_pressure_budget",
        current_budget);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_pressure_free_agents",
        free_agent_count);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_pressure_free_tasks",
        free_task_count);
    return adjusted_cap;
}

bool room_active_task_diag_enabled(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return false;
    }
    return scene_agent_env_int_or_default(
               env,
               "ACTIVE_TASK_DIAG_ENABLE",
               env_int_or_default("LORR_ROOM_ACTIVE_TASK_DIAG_ENABLE", 0)) != 0;
}

int room_active_task_diag_portal_radius(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            16,
            scene_agent_env_int_or_default(
                env,
                "ACTIVE_TASK_DIAG_PORTAL_RADIUS",
                env_int_or_default(
                    "LORR_ROOM_ACTIVE_TASK_DIAG_PORTAL_RADIUS",
                    2))));
}

RoomActiveTaskStats collect_room_active_task_stats(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule,
    int portal_radius)
{
    const int timestep = scheduler_observed_timestep(env);
    RoomActiveTaskStats stats;

    for (int agent_id = 0; agent_id < static_cast<int>(proposed_schedule.size()); ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;

        const Task& task = task_it->second;
        stats.active += 1;
        if (task.idx_next_loc > 0)
            stats.opened += 1;
        else
            stats.unopened += 1;

        const int age = std::max(0, timestep - task.t_revealed);
        stats.age_sum += age;
        stats.max_age = std::max(stats.max_age, age);
        if (age >= 50)
            stats.age_ge_50 += 1;
        if (age >= 100)
            stats.age_ge_100 += 1;

        const int target = task_next_location(task);
        const int target_portal_distance = room_portal_distance(env, target);
        if (target_portal_distance >= 0 &&
            target_portal_distance <= portal_radius)
        {
            stats.target_near_portal += 1;
        }

        if (agent_id < static_cast<int>(env.curr_states.size()))
        {
            const int location = env.curr_states[agent_id].location;
            const int agent_portal_distance =
                room_portal_distance(env, location);
            if (agent_portal_distance >= 0 &&
                agent_portal_distance <= portal_radius)
            {
                stats.agent_near_portal += 1;
            }

            const int agent_component = room_portal_component(env, location);
            const int target_component = room_portal_component(env, target);
            if (agent_component >= 0 &&
                target_component >= 0 &&
                agent_component != target_component)
            {
                stats.cross_component += 1;
            }
        }
    }
    return stats;
}

void emit_room_active_task_diagnostics(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule)
{
    if (!room_active_task_diag_enabled(env))
        return;

    const int portal_radius = room_active_task_diag_portal_radius(env);
    const int timestep = scheduler_observed_timestep(env);
    const RoomActiveTaskStats stats =
        collect_room_active_task_stats(env, proposed_schedule, portal_radius);

    LORR_PROFILE_COUNT("combined.scheduler.room_active_task_diag_enabled");
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_active",
        stats.active);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_opened",
        stats.opened);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_unopened",
        stats.unopened);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_agent_near_portal",
        stats.agent_near_portal);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_target_near_portal",
        stats.target_near_portal);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_cross_component",
        stats.cross_component);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_age_sum",
        stats.age_sum);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_max_age",
        stats.max_age);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_age_ge_50",
        stats.age_ge_50);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_diag_age_ge_100",
        stats.age_ge_100);

    if (scheduler_benchmark_diag_enabled())
    {
        std::cout
            << "[LORR_ROOM_ACTIVE_TASK_DIAG]"
            << " timestep=" << timestep
            << " active=" << stats.active
            << " opened=" << stats.opened
            << " unopened=" << stats.unopened
            << " agent_near_portal=" << stats.agent_near_portal
            << " target_near_portal=" << stats.target_near_portal
            << " cross_component=" << stats.cross_component
            << " age_sum=" << stats.age_sum
            << " max_age=" << stats.max_age
            << " age_ge_50=" << stats.age_ge_50
            << " age_ge_100=" << stats.age_ge_100
            << std::endl;
    }
}

int room_active_task_carryover_adjustment(
    const SharedEnvironment& env,
    int active_task_cap,
    int active_assignments,
    const std::vector<int>& proposed_schedule)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return active_task_cap;
    }

    const int delta = scene_agent_env_int_or_default(
        env,
        "ACTIVE_TASK_CARRYOVER_DELTA",
        env_int_or_default(
            "LORR_ROOM_ACTIVE_TASK_CARRYOVER_DELTA",
            0));
    if (delta == 0)
        return active_task_cap;

    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_CARRYOVER_START_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_CARRYOVER_START_TIMESTEP",
                0)));
    const int end_timestep = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_CARRYOVER_END_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_CARRYOVER_END_TIMESTEP",
                0)));
    if (timestep < start_timestep ||
        (end_timestep > 0 && timestep >= end_timestep))
    {
        return active_task_cap;
    }

    const int max_budget = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_CARRYOVER_MAX_BUDGET",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_CARRYOVER_MAX_BUDGET",
                0)));
    const int current_budget = std::max(0, active_task_cap - active_assignments);
    if (current_budget > max_budget)
        return active_task_cap;

    const int portal_radius = std::max(
        0,
        std::min(
            16,
            scene_agent_env_int_or_default(
                env,
                "ACTIVE_TASK_CARRYOVER_PORTAL_RADIUS",
                env_int_or_default(
                    "LORR_ROOM_ACTIVE_TASK_CARRYOVER_PORTAL_RADIUS",
                    2))));
    const RoomActiveTaskStats stats =
        collect_room_active_task_stats(env, proposed_schedule, portal_radius);

    const int min_opened = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_CARRYOVER_MIN_OPENED",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_CARRYOVER_MIN_OPENED",
                1)));
    if (stats.opened < min_opened)
        return active_task_cap;

    const int min_cross_component = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_CARRYOVER_MIN_CROSS_COMPONENT",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_CARRYOVER_MIN_CROSS_COMPONENT",
                0)));
    if (stats.cross_component < min_cross_component)
        return active_task_cap;

    const int min_age_ge_100 = std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_TASK_CARRYOVER_MIN_AGE_GE_100",
            env_int_or_default(
                "LORR_ROOM_ACTIVE_TASK_CARRYOVER_MIN_AGE_GE_100",
                0)));
    if (stats.age_ge_100 < min_age_ge_100)
        return active_task_cap;

    const int adjusted_cap = std::max(
        1,
        std::min(
            active_task_cap + delta,
            std::max(1, env.num_of_agents)));
    if (adjusted_cap == active_task_cap)
        return active_task_cap;

    LORR_PROFILE_COUNT("combined.scheduler.room_active_task_carryover_applied");
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_carryover_delta",
        adjusted_cap - active_task_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_carryover_base_cap",
        active_task_cap);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_carryover_budget",
        current_budget);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_carryover_opened",
        stats.opened);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_carryover_cross_component",
        stats.cross_component);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_active_task_carryover_age_ge_100",
        stats.age_ge_100);
    return adjusted_cap;
}

int room_release_priority_credit(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return 0;
    }
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "RELEASE_PRIORITY_CREDIT",
            env_int_or_default("LORR_ROOM_RELEASE_PRIORITY_CREDIT", 0)));
}

int room_release_priority_max_budget(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return std::max(
        -1,
        scene_agent_env_int_or_default(
            env,
            "RELEASE_PRIORITY_MAX_BUDGET",
            env_int_or_default("LORR_ROOM_RELEASE_PRIORITY_MAX_BUDGET", 2)));
}

int room_release_priority_radius(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return std::max(
        -1,
        scene_agent_env_int_or_default(
            env,
            "RELEASE_PRIORITY_RADIUS",
            env_int_or_default("LORR_ROOM_RELEASE_PRIORITY_RADIUS", 2)));
}

int room_release_priority_active_portal_limit(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return std::max(
        -1,
        scene_agent_env_int_or_default(
            env,
            "RELEASE_PRIORITY_ACTIVE_PORTAL_LIMIT",
            env_int_or_default(
                "LORR_ROOM_RELEASE_PRIORITY_ACTIVE_PORTAL_LIMIT",
                0)));
}

int room_release_priority_near_tie_delta(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return std::max(
        -1,
        std::min(
            256,
            scene_agent_env_int_or_default(
                env,
                "RELEASE_PRIORITY_NEAR_TIE_DELTA",
                env_int_or_default(
                    "LORR_ROOM_RELEASE_PRIORITY_NEAR_TIE_DELTA",
                    -1))));
}

int room_release_priority_start_timestep(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return 0;
    }
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "RELEASE_PRIORITY_START_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_RELEASE_PRIORITY_START_TIMESTEP",
                0)));
}

int room_release_priority_end_timestep(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    return std::max(
        -1,
        scene_agent_env_int_or_default(
            env,
            "RELEASE_PRIORITY_END_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_RELEASE_PRIORITY_END_TIMESTEP",
                -1)));
}

bool large_warehouse_experimental_scheduler_enabled(const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return true;
    return scene_agent_env_int_or_default(
               env,
               "EXPERIMENTAL_SCHEDULER_ENABLE",
               0) != 0;
}

int large_warehouse_experimental_scheduler_end_timestep(
    const SharedEnvironment& env)
{
    if (!is_large_warehouse_instance(env))
        return 0;
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "EXPERIMENTAL_SCHEDULER_END_TIMESTEP",
            0));
}

bool large_warehouse_experimental_scheduler_plan_enabled(
    const SharedEnvironment& env)
{
    if (!large_warehouse_experimental_scheduler_enabled(env))
        return false;
    const int end_timestep =
        large_warehouse_experimental_scheduler_end_timestep(env);
    return end_timestep <= 0 || scheduler_observed_timestep(env) < end_timestep;
}

bool iron_harvest_experimental_scheduler_enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return true;
    if (CombinedTrackIronArchitecture::scheduler_enabled_by_default(env))
        return true;
    return scene_agent_env_int_or_default(
               env,
               "EXPERIMENTAL_SCHEDULER_ENABLE",
               0) != 0;
}

bool game_experimental_scheduler_enabled(const SharedEnvironment& env)
{
    if (!is_game_profile(env))
        return true;
    return scene_agent_env_int_or_default(
               env,
               "EXPERIMENTAL_SCHEDULER_ENABLE",
               0) != 0;
}

int count_active_assignments(const std::vector<int>& proposed_schedule)
{
    int active = 0;
    for (int task_id : proposed_schedule)
    {
        if (task_id >= 0)
            active += 1;
    }
    return active;
}

bool iron_unopened_stalled_release_enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "UNOPENED_STALLED_RELEASE_ENABLE",
               env_int_or_default(
                   "LORR_IRON_UNOPENED_STALLED_RELEASE_ENABLE",
                   0)) != 0;
}

bool iron_final_leg_stalled_release_enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "FINAL_LEG_STALLED_RELEASE_ENABLE",
               env_int_or_default(
                   "LORR_IRON_FINAL_LEG_STALLED_RELEASE_ENABLE",
                   0)) != 0;
}

bool iron_active_pressure_unopened_release_enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    return scene_agent_env_int_or_default(
               env,
               "ACTIVE_PRESSURE_UNOPENED_RELEASE_ENABLE",
               env_int_or_default(
                   "LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_ENABLE",
                   0)) != 0;
}

bool iron_active_pressure_final_leg_release_enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest_profile(env))
        return false;
    const bool requested =
        scene_agent_env_int_or_default(
            env,
            "ACTIVE_PRESSURE_FINAL_LEG_RELEASE_ENABLE",
            env_int_or_default(
                "LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_ENABLE",
                0)) != 0;
    if (!requested)
        return false;
    return env_int_or_default(
               "LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_UNSAFE_ALLOW",
               0) != 0;
}

bool iron_active_pressure_unopened_release_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_active_pressure_unopened_release_enabled(env) &&
           env_int_or_default(
               "LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_STDOUT",
               0) != 0;
}

bool iron_active_pressure_final_leg_release_stdout_enabled(
    const SharedEnvironment& env)
{
    return iron_active_pressure_final_leg_release_enabled(env) &&
           env_int_or_default(
               "LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_STDOUT",
               0) != 0;
}

int bounded_scene_agent_env_int(
    const SharedEnvironment& env,
    const std::string& suffix,
    const char* global_name,
    int default_value,
    int minimum,
    int maximum)
{
    return std::max(
        minimum,
        std::min(
            maximum,
            scene_agent_env_int_or_default(
                env,
                suffix,
                env_int_or_default(global_name, default_value))));
}

int release_stalled_iron_unopened_assignments(
    const SharedEnvironment& env,
    std::vector<int>& proposed_schedule)
{
    if (!iron_unopened_stalled_release_enabled(env))
        return 0;

    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = bounded_scene_agent_env_int(
        env,
        "UNOPENED_STALLED_RELEASE_START_TIMESTEP",
        "LORR_IRON_UNOPENED_STALLED_RELEASE_START_TIMESTEP",
        1000,
        0,
        1000000);
    if (timestep < start_timestep)
        return 0;

    const int min_stalled_calls = bounded_scene_agent_env_int(
        env,
        "UNOPENED_STALLED_RELEASE_MIN_STALLED_CALLS",
        "LORR_IRON_UNOPENED_STALLED_RELEASE_MIN_STALLED_CALLS",
        20,
        1,
        1000);
    const int min_distance = bounded_scene_agent_env_int(
        env,
        "UNOPENED_STALLED_RELEASE_MIN_DISTANCE",
        "LORR_IRON_UNOPENED_STALLED_RELEASE_MIN_DISTANCE",
        128,
        0,
        1000000);
    const int min_age = bounded_scene_agent_env_int(
        env,
        "UNOPENED_STALLED_RELEASE_MIN_AGE",
        "LORR_IRON_UNOPENED_STALLED_RELEASE_MIN_AGE",
        200,
        0,
        1000000);
    const int budget_per_call = bounded_scene_agent_env_int(
        env,
        "UNOPENED_STALLED_RELEASE_BUDGET_PER_CALL",
        "LORR_IRON_UNOPENED_STALLED_RELEASE_BUDGET_PER_CALL",
        16,
        0,
        1024);
    if (budget_per_call <= 0)
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(proposed_schedule.size()),
            static_cast<int>(env.curr_states.size()));
    IronUnopenedStalledReleaseState& state =
        iron_unopened_stalled_release_states[&env];
    if (static_cast<int>(state.last_task_id_by_agent.size()) != agent_count)
    {
        state.last_task_id_by_agent.assign(agent_count, -1);
        state.last_distance_by_agent.assign(agent_count, -1);
        state.stalled_calls_by_agent.assign(agent_count, 0);
    }

    int released = 0;
    int candidates = 0;
    int stalled_candidates = 0;
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
        {
            state.last_task_id_by_agent[agent_id] = -1;
            state.last_distance_by_agent[agent_id] = -1;
            state.stalled_calls_by_agent[agent_id] = 0;
            continue;
        }

        const Task& task = task_it->second;
        if (task.idx_next_loc != 0 || task.locations.empty())
        {
            state.last_task_id_by_agent[agent_id] = -1;
            state.last_distance_by_agent[agent_id] = -1;
            state.stalled_calls_by_agent[agent_id] = 0;
            continue;
        }

        candidates += 1;
        const int distance =
            manhattan_distance(
                env,
                env.curr_states[agent_id].location,
                task.locations[0]);
        const bool same_task =
            state.last_task_id_by_agent[agent_id] == task_id &&
            state.last_distance_by_agent[agent_id] >= 0;
        if (same_task && distance >= state.last_distance_by_agent[agent_id])
            state.stalled_calls_by_agent[agent_id] += 1;
        else
            state.stalled_calls_by_agent[agent_id] = 0;

        const int task_age =
            task.t_revealed >= 0 ? std::max(0, timestep - task.t_revealed) : 0;
        if (state.stalled_calls_by_agent[agent_id] >= min_stalled_calls)
            stalled_candidates += 1;
        if (released < budget_per_call &&
            state.stalled_calls_by_agent[agent_id] >= min_stalled_calls &&
            distance >= min_distance &&
            task_age >= min_age)
        {
            proposed_schedule[agent_id] = -1;
            free_agents.insert(agent_id);
            free_tasks.insert(task_id);
            state.last_task_id_by_agent[agent_id] = -1;
            state.last_distance_by_agent[agent_id] = -1;
            state.stalled_calls_by_agent[agent_id] = 0;
            released += 1;
            continue;
        }

        state.last_task_id_by_agent[agent_id] = task_id;
        state.last_distance_by_agent[agent_id] = distance;
    }

    LORR_PROFILE_ADD(
        "combined.scheduler.iron_unopened_stalled_release_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_unopened_stalled_release_stalled_candidates",
        stalled_candidates);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_unopened_stalled_release_released",
        released);
    return released;
}

int release_iron_active_pressure_unopened_assignments(
    const SharedEnvironment& env,
    std::vector<int>& proposed_schedule)
{
    if (!iron_active_pressure_unopened_release_enabled(env))
        return 0;

    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_UNOPENED_RELEASE_START_TIMESTEP",
        "LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_START_TIMESTEP",
        500,
        0,
        1000000);
    if (timestep < start_timestep)
        return 0;

    const int min_active = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_ACTIVE",
        "LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_ACTIVE",
        1500,
        0,
        1000000);
    const int min_final_leg_pct = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_FINAL_LEG_PCT",
        "LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_FINAL_LEG_PCT",
        80,
        0,
        100);
    const int min_distance = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_DISTANCE",
        "LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_DISTANCE",
        128,
        0,
        1000000);
    const int min_age = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_AGE",
        "LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_MIN_AGE",
        100,
        0,
        1000000);
    const int budget_per_call = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_UNOPENED_RELEASE_BUDGET_PER_CALL",
        "LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE_BUDGET_PER_CALL",
        16,
        0,
        1024);
    if (budget_per_call <= 0)
        return 0;

    struct ReleaseCandidate
    {
        int agent_id = -1;
        int task_id = -1;
        int distance = 0;
        int task_age = 0;
    };

    const int agent_count =
        std::min(
            static_cast<int>(proposed_schedule.size()),
            static_cast<int>(env.curr_states.size()));
    int active = 0;
    int opened = 0;
    int final_leg = 0;
    int unopened = 0;
    int eligible = 0;
    std::vector<ReleaseCandidate> release_candidates;
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        if (task.locations.empty() ||
            task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            continue;
        }

        active += 1;
        const bool is_opened = task.idx_next_loc > 0;
        const bool is_final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (is_opened)
            opened += 1;
        if (is_final_leg)
            final_leg += 1;
        if (is_opened)
            continue;
        unopened += 1;

        const int target = task.locations[task.idx_next_loc];
        const int distance =
            manhattan_distance(
                env,
                env.curr_states[agent_id].location,
                target);
        const int task_age =
            task.t_revealed >= 0 ? std::max(0, timestep - task.t_revealed) : 0;
        if (distance < min_distance || task_age < min_age)
            continue;
        eligible += 1;
        release_candidates.push_back(
            ReleaseCandidate{agent_id, task_id, distance, task_age});
    }

    const bool pressure =
        active >= min_active &&
        active > 0 &&
        final_leg * 100 >= active * min_final_leg_pct;
    if (!pressure)
    {
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_pressure_unopened_release_active",
            active);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_pressure_unopened_release_final_leg",
            final_leg);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_pressure_unopened_release_unopened",
            unopened);
        return 0;
    }

    std::sort(
        release_candidates.begin(),
        release_candidates.end(),
        [](const ReleaseCandidate& lhs, const ReleaseCandidate& rhs) {
            if (lhs.distance != rhs.distance)
                return lhs.distance > rhs.distance;
            if (lhs.task_age != rhs.task_age)
                return lhs.task_age > rhs.task_age;
            return lhs.agent_id < rhs.agent_id;
        });

    int released = 0;
    long long released_distance_sum = 0;
    for (const ReleaseCandidate& candidate : release_candidates)
    {
        if (released >= budget_per_call)
            break;
        if (candidate.agent_id < 0 ||
            candidate.agent_id >= agent_count ||
            proposed_schedule[candidate.agent_id] != candidate.task_id)
        {
            continue;
        }
        proposed_schedule[candidate.agent_id] = -1;
        free_agents.insert(candidate.agent_id);
        free_tasks.insert(candidate.task_id);
        released += 1;
        released_distance_sum += candidate.distance;
    }

    LORR_PROFILE_COUNT(
        "combined.scheduler.iron_active_pressure_unopened_release_checked");
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_unopened_release_active",
        active);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_unopened_release_opened",
        opened);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_unopened_release_final_leg",
        final_leg);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_unopened_release_unopened",
        unopened);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_unopened_release_eligible",
        eligible);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_unopened_release_released",
        released);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_unopened_release_distance_sum",
        static_cast<int>(std::min<long long>(
            released_distance_sum,
            std::numeric_limits<int>::max())));
    if (iron_active_pressure_unopened_release_stdout_enabled(env) &&
        released > 0)
    {
        std::cout << "[LORR_IRON_ACTIVE_PRESSURE_UNOPENED_RELEASE]"
                  << " timestep=" << timestep
                  << " active=" << active
                  << " opened=" << opened
                  << " final_leg=" << final_leg
                  << " unopened=" << unopened
                  << " eligible=" << eligible
                  << " released=" << released
                  << " budget=" << budget_per_call
                  << " min_active=" << min_active
                  << " min_final_pct=" << min_final_leg_pct
                  << " min_distance=" << min_distance
                  << " min_age=" << min_age
                  << " released_distance_sum="
                  << released_distance_sum
                  << std::endl;
    }
    return released;
}

int release_iron_active_pressure_final_leg_assignments(
    const SharedEnvironment& env,
    std::vector<int>& proposed_schedule)
{
    if (!iron_active_pressure_final_leg_release_enabled(env))
        return 0;

    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_FINAL_LEG_RELEASE_START_TIMESTEP",
        "LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_START_TIMESTEP",
        500,
        0,
        1000000);
    if (timestep < start_timestep)
        return 0;

    const int min_active = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_FINAL_LEG_RELEASE_MIN_ACTIVE",
        "LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_MIN_ACTIVE",
        1500,
        0,
        1000000);
    const int min_final_leg_pct = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_FINAL_LEG_RELEASE_MIN_FINAL_LEG_PCT",
        "LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_MIN_FINAL_LEG_PCT",
        80,
        0,
        100);
    const int min_distance = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_FINAL_LEG_RELEASE_MIN_DISTANCE",
        "LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_MIN_DISTANCE",
        256,
        0,
        1000000);
    const int min_age = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_FINAL_LEG_RELEASE_MIN_AGE",
        "LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_MIN_AGE",
        100,
        0,
        1000000);
    const int budget_per_call = bounded_scene_agent_env_int(
        env,
        "ACTIVE_PRESSURE_FINAL_LEG_RELEASE_BUDGET_PER_CALL",
        "LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE_BUDGET_PER_CALL",
        16,
        0,
        1024);
    if (budget_per_call <= 0)
        return 0;

    struct ReleaseCandidate
    {
        int agent_id = -1;
        int task_id = -1;
        int distance = 0;
        int task_age = 0;
    };

    const int agent_count =
        std::min(
            static_cast<int>(proposed_schedule.size()),
            static_cast<int>(env.curr_states.size()));
    int active = 0;
    int opened = 0;
    int final_leg = 0;
    int final_leg_far = 0;
    int eligible = 0;
    std::vector<ReleaseCandidate> release_candidates;
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        if (task.locations.empty() ||
            task.idx_next_loc < 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            continue;
        }

        active += 1;
        const bool is_opened = task.idx_next_loc > 0;
        const bool is_final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (is_opened)
            opened += 1;
        if (!is_final_leg)
            continue;
        final_leg += 1;

        const int target = task.locations[task.idx_next_loc];
        const int distance =
            manhattan_distance(
                env,
                env.curr_states[agent_id].location,
                target);
        if (distance >= min_distance)
            final_leg_far += 1;
        const int task_age =
            task.t_revealed >= 0 ? std::max(0, timestep - task.t_revealed) : 0;
        if (distance < min_distance || task_age < min_age)
            continue;
        eligible += 1;
        release_candidates.push_back(
            ReleaseCandidate{agent_id, task_id, distance, task_age});
    }

    const bool pressure =
        active >= min_active &&
        active > 0 &&
        final_leg * 100 >= active * min_final_leg_pct;
    if (!pressure)
    {
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_pressure_final_leg_release_active",
            active);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_pressure_final_leg_release_final_leg",
            final_leg);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_active_pressure_final_leg_release_far",
            final_leg_far);
        return 0;
    }

    std::sort(
        release_candidates.begin(),
        release_candidates.end(),
        [](const ReleaseCandidate& lhs, const ReleaseCandidate& rhs) {
            if (lhs.distance != rhs.distance)
                return lhs.distance > rhs.distance;
            if (lhs.task_age != rhs.task_age)
                return lhs.task_age > rhs.task_age;
            return lhs.agent_id < rhs.agent_id;
        });

    int released = 0;
    long long released_distance_sum = 0;
    for (const ReleaseCandidate& candidate : release_candidates)
    {
        if (released >= budget_per_call)
            break;
        if (candidate.agent_id < 0 ||
            candidate.agent_id >= agent_count ||
            proposed_schedule[candidate.agent_id] != candidate.task_id)
        {
            continue;
        }
        proposed_schedule[candidate.agent_id] = -1;
        free_agents.insert(candidate.agent_id);
        free_tasks.insert(candidate.task_id);
        released += 1;
        released_distance_sum += candidate.distance;
    }

    LORR_PROFILE_COUNT(
        "combined.scheduler.iron_active_pressure_final_leg_release_checked");
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_final_leg_release_active",
        active);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_final_leg_release_opened",
        opened);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_final_leg_release_final_leg",
        final_leg);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_final_leg_release_far",
        final_leg_far);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_final_leg_release_eligible",
        eligible);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_final_leg_release_released",
        released);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_pressure_final_leg_release_distance_sum",
        static_cast<int>(std::min<long long>(
            released_distance_sum,
            std::numeric_limits<int>::max())));
    if (iron_active_pressure_final_leg_release_stdout_enabled(env) &&
        released > 0)
    {
        std::cout << "[LORR_IRON_ACTIVE_PRESSURE_FINAL_LEG_RELEASE]"
                  << " timestep=" << timestep
                  << " active=" << active
                  << " opened=" << opened
                  << " final_leg=" << final_leg
                  << " final_leg_far=" << final_leg_far
                  << " eligible=" << eligible
                  << " released=" << released
                  << " budget=" << budget_per_call
                  << " min_active=" << min_active
                  << " min_final_pct=" << min_final_leg_pct
                  << " min_distance=" << min_distance
                  << " min_age=" << min_age
                  << " released_distance_sum="
                  << released_distance_sum
                  << std::endl;
    }
    return released;
}

int release_stalled_iron_final_leg_assignments(
    const SharedEnvironment& env,
    std::vector<int>& proposed_schedule)
{
    if (!iron_final_leg_stalled_release_enabled(env))
        return 0;

    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = bounded_scene_agent_env_int(
        env,
        "FINAL_LEG_STALLED_RELEASE_START_TIMESTEP",
        "LORR_IRON_FINAL_LEG_STALLED_RELEASE_START_TIMESTEP",
        500,
        0,
        1000000);
    if (timestep < start_timestep)
        return 0;

    const int min_stalled_calls = bounded_scene_agent_env_int(
        env,
        "FINAL_LEG_STALLED_RELEASE_MIN_STALLED_CALLS",
        "LORR_IRON_FINAL_LEG_STALLED_RELEASE_MIN_STALLED_CALLS",
        30,
        1,
        1000);
    const int min_distance = bounded_scene_agent_env_int(
        env,
        "FINAL_LEG_STALLED_RELEASE_MIN_DISTANCE",
        "LORR_IRON_FINAL_LEG_STALLED_RELEASE_MIN_DISTANCE",
        256,
        0,
        1000000);
    const int min_age = bounded_scene_agent_env_int(
        env,
        "FINAL_LEG_STALLED_RELEASE_MIN_AGE",
        "LORR_IRON_FINAL_LEG_STALLED_RELEASE_MIN_AGE",
        300,
        0,
        1000000);
    const int budget_per_call = bounded_scene_agent_env_int(
        env,
        "FINAL_LEG_STALLED_RELEASE_BUDGET_PER_CALL",
        "LORR_IRON_FINAL_LEG_STALLED_RELEASE_BUDGET_PER_CALL",
        4,
        0,
        256);
    if (budget_per_call <= 0)
        return 0;

    const int agent_count =
        std::min(
            static_cast<int>(proposed_schedule.size()),
            static_cast<int>(env.curr_states.size()));
    IronUnopenedStalledReleaseState& state =
        iron_final_leg_stalled_release_states[&env];
    if (static_cast<int>(state.last_task_id_by_agent.size()) != agent_count)
    {
        state.last_task_id_by_agent.assign(agent_count, -1);
        state.last_task_index_by_agent.assign(agent_count, -1);
        state.last_distance_by_agent.assign(agent_count, -1);
        state.stalled_calls_by_agent.assign(agent_count, 0);
    }

    struct ReleaseCandidate
    {
        int agent_id = -1;
        int task_id = -1;
        int distance = 0;
        int stalled_calls = 0;
        int task_age = 0;
    };

    std::vector<ReleaseCandidate> release_candidates;
    int candidates = 0;
    int stalled_candidates = 0;
    int long_stalled_candidates = 0;
    for (int agent_id = 0; agent_id < agent_count; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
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

        candidates += 1;
        const int target = task.locations[task.idx_next_loc];
        const int distance =
            manhattan_distance(
                env,
                env.curr_states[agent_id].location,
                target);
        const bool same_frontier =
            state.last_task_id_by_agent[agent_id] == task_id &&
            state.last_task_index_by_agent[agent_id] == task.idx_next_loc &&
            state.last_distance_by_agent[agent_id] >= 0;
        if (same_frontier && distance >= state.last_distance_by_agent[agent_id])
            state.stalled_calls_by_agent[agent_id] += 1;
        else
            state.stalled_calls_by_agent[agent_id] = 0;

        const int task_age =
            task.t_revealed >= 0 ? std::max(0, timestep - task.t_revealed) : 0;
        if (state.stalled_calls_by_agent[agent_id] >= min_stalled_calls)
            stalled_candidates += 1;
        if (state.stalled_calls_by_agent[agent_id] >= min_stalled_calls &&
            distance >= min_distance &&
            task_age >= min_age)
        {
            long_stalled_candidates += 1;
            release_candidates.push_back(
                ReleaseCandidate{
                    agent_id,
                    task_id,
                    distance,
                    state.stalled_calls_by_agent[agent_id],
                    task_age});
        }

        state.last_task_id_by_agent[agent_id] = task_id;
        state.last_task_index_by_agent[agent_id] = task.idx_next_loc;
        state.last_distance_by_agent[agent_id] = distance;
    }

    std::sort(
        release_candidates.begin(),
        release_candidates.end(),
        [](const ReleaseCandidate& lhs, const ReleaseCandidate& rhs) {
            if (lhs.stalled_calls != rhs.stalled_calls)
                return lhs.stalled_calls > rhs.stalled_calls;
            if (lhs.distance != rhs.distance)
                return lhs.distance > rhs.distance;
            if (lhs.task_age != rhs.task_age)
                return lhs.task_age > rhs.task_age;
            return lhs.agent_id < rhs.agent_id;
        });

    int released = 0;
    for (const ReleaseCandidate& candidate : release_candidates)
    {
        if (released >= budget_per_call)
            break;
        if (candidate.agent_id < 0 ||
            candidate.agent_id >= agent_count ||
            proposed_schedule[candidate.agent_id] != candidate.task_id)
        {
            continue;
        }
        proposed_schedule[candidate.agent_id] = -1;
        free_agents.insert(candidate.agent_id);
        free_tasks.insert(candidate.task_id);
        state.last_task_id_by_agent[candidate.agent_id] = -1;
        state.last_task_index_by_agent[candidate.agent_id] = -1;
        state.last_distance_by_agent[candidate.agent_id] = -1;
        state.stalled_calls_by_agent[candidate.agent_id] = 0;
        released += 1;
    }

    LORR_PROFILE_ADD(
        "combined.scheduler.iron_final_leg_stalled_release_candidates",
        candidates);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_final_leg_stalled_release_stalled_candidates",
        stalled_candidates);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_final_leg_stalled_release_long_stalled_candidates",
        long_stalled_candidates);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_final_leg_stalled_release_released",
        released);
    return released;
}

int min_cap(int lhs, int rhs)
{
    if (lhs == std::numeric_limits<int>::max())
        return rhs;
    if (rhs == std::numeric_limits<int>::max())
        return lhs;
    return std::min(lhs, rhs);
}

bool room_budget_agent_selection_enabled(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return false;
    }
    return scene_agent_env_int_or_default(
               env,
               "AGENT_BUDGET_SELECTION_ENABLE",
               env_int_or_default(
                   "LORR_ROOM_AGENT_BUDGET_SELECTION_ENABLE",
                   0)) != 0;
}

int room_budget_agent_selection_start_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "AGENT_BUDGET_SELECTION_START_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_AGENT_BUDGET_SELECTION_START_TIMESTEP",
                0)));
}

int room_budget_agent_selection_end_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        scene_agent_env_int_or_default(
            env,
            "AGENT_BUDGET_SELECTION_END_TIMESTEP",
            env_int_or_default(
                "LORR_ROOM_AGENT_BUDGET_SELECTION_END_TIMESTEP",
                0)));
}

bool room_budget_agent_selection_active(const SharedEnvironment& env)
{
    if (!room_budget_agent_selection_enabled(env))
        return false;
    const int timestep = scheduler_observed_timestep(env);
    const int start_timestep = room_budget_agent_selection_start_timestep(env);
    const int end_timestep = room_budget_agent_selection_end_timestep(env);
    if (timestep < start_timestep)
        return false;
    return end_timestep <= 0 || timestep < end_timestep;
}

int room_budget_agent_selection_task_limit(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            256,
            scene_agent_env_int_or_default(
                env,
                "AGENT_BUDGET_SELECTION_TASK_LIMIT",
                env_int_or_default(
                    "LORR_ROOM_AGENT_BUDGET_SELECTION_TASK_LIMIT",
                    64))));
}

int room_cross_component_edge_penalty(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return 0;
    }
    return std::max(
        0,
        std::min(
            512,
            scene_agent_env_int_or_default(
                env,
                "CROSS_COMPONENT_EDGE_PENALTY",
                env_int_or_default(
                    "LORR_ROOM_CROSS_COMPONENT_EDGE_PENALTY",
                    0))));
}

int room_cross_component_edge_max_budget(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100000,
            scene_agent_env_int_or_default(
                env,
                "CROSS_COMPONENT_EDGE_MAX_BUDGET",
                env_int_or_default(
                    "LORR_ROOM_CROSS_COMPONENT_EDGE_MAX_BUDGET",
                    0))));
}

int room_cross_component_edge_start_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100000,
            scene_agent_env_int_or_default(
                env,
                "CROSS_COMPONENT_EDGE_START_TIMESTEP",
                env_int_or_default(
                    "LORR_ROOM_CROSS_COMPONENT_EDGE_START_TIMESTEP",
                    0))));
}

int room_cross_component_edge_end_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            100000,
            scene_agent_env_int_or_default(
                env,
                "CROSS_COMPONENT_EDGE_END_TIMESTEP",
                env_int_or_default(
                    "LORR_ROOM_CROSS_COMPONENT_EDGE_END_TIMESTEP",
                    0))));
}

int room_cross_component_edge_penalty_for(
    const SharedEnvironment& env,
    int agent_location,
    const Task& task,
    int penalty)
{
    if (penalty <= 0 || task.locations.empty())
        return 0;

    const int task_location = task_next_location(task);
    const int agent_component = room_portal_component(env, agent_location);
    const int task_component = room_portal_component(env, task_location);
    if (agent_component < 0 ||
        task_component < 0 ||
        agent_component == task_component)
    {
        return 0;
    }
    return penalty;
}

int manhattan_distance(const SharedEnvironment& env, int lhs, int rhs)
{
    if (env.cols <= 0 || lhs < 0 || rhs < 0 ||
        lhs >= static_cast<int>(env.map.size()) ||
        rhs >= static_cast<int>(env.map.size()))
    {
        return std::numeric_limits<int>::max() / 4;
    }
    const int lhs_row = lhs / env.cols;
    const int lhs_col = lhs % env.cols;
    const int rhs_row = rhs / env.cols;
    const int rhs_col = rhs % env.cols;
    return std::abs(lhs_row - rhs_row) + std::abs(lhs_col - rhs_col);
}

void select_room_budget_agents(
    const SharedEnvironment& env,
    std::vector<int>& free_agent_ids,
    const std::vector<int>& free_task_ids,
    int assignment_budget)
{
    if (!room_budget_agent_selection_active(env) ||
        assignment_budget <= 0 ||
        static_cast<int>(free_agent_ids.size()) <= assignment_budget ||
        free_task_ids.empty())
    {
        if (static_cast<int>(free_agent_ids.size()) > assignment_budget)
            free_agent_ids.resize(assignment_budget);
        return;
    }

    const int task_limit = room_budget_agent_selection_task_limit(env);
    std::vector<int> task_targets;
    task_targets.reserve(
        std::min<int>(task_limit, static_cast<int>(free_task_ids.size())));
    for (int task_id : free_task_ids)
    {
        const auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end())
            continue;
        const int target = task_next_location(task_it->second);
        if (target >= 0)
            task_targets.push_back(target);
        if (static_cast<int>(task_targets.size()) >= task_limit)
        {
            break;
        }
    }
    if (task_targets.empty())
    {
        free_agent_ids.resize(assignment_budget);
        return;
    }

    struct AgentRank
    {
        int agent_id = -1;
        int nearest_task_distance = std::numeric_limits<int>::max() / 4;
        int portal_distance = std::numeric_limits<int>::max() / 4;
    };

    std::vector<AgentRank> ranked_agents;
    ranked_agents.reserve(free_agent_ids.size());
    for (int agent_id : free_agent_ids)
    {
        AgentRank rank;
        rank.agent_id = agent_id;
        if (agent_id >= 0 && agent_id < static_cast<int>(env.curr_states.size()))
        {
            const int location = env.curr_states[agent_id].location;
            for (int target : task_targets)
            {
                rank.nearest_task_distance =
                    std::min(
                        rank.nearest_task_distance,
                        manhattan_distance(env, location, target));
            }
            const int portal_distance = room_portal_distance(env, location);
            if (portal_distance >= 0)
                rank.portal_distance = portal_distance;
        }
        ranked_agents.push_back(rank);
    }

    std::sort(
        ranked_agents.begin(),
        ranked_agents.end(),
        [](const AgentRank& lhs, const AgentRank& rhs) {
            if (lhs.nearest_task_distance != rhs.nearest_task_distance)
                return lhs.nearest_task_distance < rhs.nearest_task_distance;
            if (lhs.portal_distance != rhs.portal_distance)
                return lhs.portal_distance < rhs.portal_distance;
            return lhs.agent_id < rhs.agent_id;
        });

    free_agent_ids.clear();
    free_agent_ids.reserve(assignment_budget);
    int distance_sum = 0;
    for (int index = 0;
         index < assignment_budget &&
         index < static_cast<int>(ranked_agents.size());
         ++index)
    {
        free_agent_ids.push_back(ranked_agents[index].agent_id);
        distance_sum += ranked_agents[index].nearest_task_distance;
    }
    std::sort(free_agent_ids.begin(), free_agent_ids.end());

    LORR_PROFILE_COUNT("combined.scheduler.room_budget_agent_selection_enabled");
    LORR_PROFILE_ADD(
        "combined.scheduler.room_budget_agent_selection_budget",
        assignment_budget);
    LORR_PROFILE_ADD(
        "combined.scheduler.room_budget_agent_selection_candidates",
        static_cast<int>(ranked_agents.size()));
    LORR_PROFILE_ADD(
        "combined.scheduler.room_budget_agent_selection_task_targets",
        static_cast<int>(task_targets.size()));
    LORR_PROFILE_ADD(
        "combined.scheduler.room_budget_agent_selection_distance_sum",
        distance_sum);
}

void fill_manhattan_agent_target_costs(
    const SharedEnvironment& env,
    const std::vector<int>& agent_locations,
    const std::vector<int>& target_locations,
    std::vector<int>& costs)
{
    LORR_PROFILE_COUNT("combined.scheduler.manhattan_agent_target_costs_used");
    costs.assign(
        agent_locations.size() * target_locations.size(),
        std::numeric_limits<int>::max() / 4);
    for (std::size_t agent_index = 0; agent_index < agent_locations.size(); ++agent_index)
    {
        for (std::size_t target_index = 0; target_index < target_locations.size(); ++target_index)
        {
            costs[agent_index * target_locations.size() + target_index] =
                manhattan_distance(
                    env,
                    agent_locations[agent_index],
                    target_locations[target_index]);
        }
    }
}

int task_next_location(const Task& task)
{
    if (task.locations.empty())
        return -1;
    const int index = std::max(
        0,
        std::min<int>(task.idx_next_loc, static_cast<int>(task.locations.size()) - 1));
    return task.locations[index];
}

int clamp_cost_sum(int lhs, int rhs)
{
    constexpr int kMaxCost = std::numeric_limits<int>::max() / 4;
    if (lhs >= kMaxCost || rhs >= kMaxCost)
        return kMaxCost;
    const long long total = static_cast<long long>(lhs) + static_cast<long long>(rhs);
    return static_cast<int>(std::min<long long>(total, kMaxCost));
}

int clamp_score(long long value)
{
    return static_cast<int>(std::max<long long>(
        std::numeric_limits<int>::min() / 4,
        std::min<long long>(
            value,
            std::numeric_limits<int>::max() / 4)));
}

int estimate_task_remaining_manhattan_cost(const SharedEnvironment& env, const Task& task)
{
    if (task.locations.size() <= 1)
        return 0;

    const int start_index = std::max(
        0,
        std::min<int>(task.idx_next_loc, static_cast<int>(task.locations.size()) - 1));
    int total = 0;
    for (std::size_t index = static_cast<std::size_t>(start_index);
         index + 1 < task.locations.size();
         ++index)
    {
        total = clamp_cost_sum(
            total,
            manhattan_distance(env, task.locations[index], task.locations[index + 1]));
    }
    return total;
}

void emit_iron_agent_coupled_completion_diagnostics(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule)
{
    if (!iron_agent_coupled_completion_diagnostics_enabled(env))
        return;

    const int now = scheduler_observed_timestep(env);
    IronAgentCoupledCompletionState& state =
        iron_agent_coupled_completion_states[&env];
    const int interval = iron_agent_coupled_completion_emit_interval(env);
    if (state.last_emit_timestep >= 0 &&
        now - state.last_emit_timestep < interval)
    {
        return;
    }
    state.last_emit_timestep = now;

    std::vector<int> active_total_buckets(8, 0);
    std::vector<int> opened_total_buckets(8, 0);
    std::vector<int> final_leg_total_buckets(8, 0);
    std::vector<int> free_remaining_buckets(8, 0);

    int active = 0;
    int opened = 0;
    int near_final = 0;
    int final_leg = 0;
    int target_reached = 0;
    int final_target_reached = 0;
    int total_le_32 = 0;
    int total_le_64 = 0;
    int total_le_128 = 0;
    int total_le_256 = 0;
    int opened_total_le_128 = 0;
    int final_total_le_128 = 0;
    int final_total_le_256 = 0;
    int pickup_le_16 = 0;
    int pickup_le_32 = 0;
    long long total_cost_sum = 0;
    long long opened_total_cost_sum = 0;
    long long final_total_cost_sum = 0;
    int max_total_cost = 0;
    int max_final_total_cost = 0;

    const int agent_limit =
        std::min(
            static_cast<int>(proposed_schedule.size()),
            static_cast<int>(env.curr_states.size()));
    for (int agent_id = 0; agent_id < agent_limit; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;

        const Task& task = task_it->second;
        if (task.locations.empty() ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()))
        {
            continue;
        }

        const int target = task_next_location(task);
        const int pickup_cost =
            manhattan_distance(env, env.curr_states[agent_id].location, target);
        const int remaining_cost =
            estimate_task_remaining_manhattan_cost(env, task);
        const int total_cost = clamp_cost_sum(pickup_cost, remaining_cost);
        const int bucket = iron_completion_conversion_cost_bucket(total_cost);
        const bool is_opened = task.idx_next_loc > 0;
        const bool is_near_final =
            task.idx_next_loc + 2 >= static_cast<int>(task.locations.size());
        const bool is_final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());

        active += 1;
        active_total_buckets[bucket] += 1;
        total_cost_sum += total_cost;
        max_total_cost = std::max(max_total_cost, total_cost);
        if (pickup_cost <= 16)
            pickup_le_16 += 1;
        if (pickup_cost <= 32)
            pickup_le_32 += 1;
        if (pickup_cost == 0)
            target_reached += 1;
        if (total_cost <= 32)
            total_le_32 += 1;
        if (total_cost <= 64)
            total_le_64 += 1;
        if (total_cost <= 128)
            total_le_128 += 1;
        if (total_cost <= 256)
            total_le_256 += 1;

        if (is_opened)
        {
            opened += 1;
            opened_total_buckets[bucket] += 1;
            opened_total_cost_sum += total_cost;
            if (total_cost <= 128)
                opened_total_le_128 += 1;
        }
        if (is_near_final)
            near_final += 1;
        if (is_final_leg)
        {
            final_leg += 1;
            final_leg_total_buckets[bucket] += 1;
            final_total_cost_sum += total_cost;
            max_final_total_cost = std::max(max_final_total_cost, total_cost);
            if (pickup_cost == 0)
                final_target_reached += 1;
            if (total_cost <= 128)
                final_total_le_128 += 1;
            if (total_cost <= 256)
                final_total_le_256 += 1;
        }
    }

    for (int task_id : free_tasks)
    {
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const int remaining_cost =
            estimate_task_remaining_manhattan_cost(env, task_it->second);
        const int bucket =
            iron_completion_conversion_cost_bucket(remaining_cost);
        free_remaining_buckets[bucket] += 1;
    }

    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_completion_active",
        active);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_completion_opened",
        opened);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_completion_final_leg",
        final_leg);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_completion_total_le_128",
        total_le_128);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_completion_final_total_le_128",
        final_total_le_128);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_completion_free_tasks",
        static_cast<int>(free_tasks.size()));

    std::cout << "[LORR_IRON_AGENT_COUPLED_COMPLETION]"
              << " timestep=" << now
              << " active=" << active
              << " opened=" << opened
              << " near_final=" << near_final
              << " final_leg=" << final_leg
              << " target_reached=" << target_reached
              << " final_target_reached=" << final_target_reached
              << " pickup_le_16=" << pickup_le_16
              << " pickup_le_32=" << pickup_le_32
              << " total_le_32=" << total_le_32
              << " total_le_64=" << total_le_64
              << " total_le_128=" << total_le_128
              << " total_le_256=" << total_le_256
              << " opened_total_le_128=" << opened_total_le_128
              << " final_total_le_128=" << final_total_le_128
              << " final_total_le_256=" << final_total_le_256
              << " avg_total_cost="
              << (active == 0 ? 0 : static_cast<int>(total_cost_sum / active))
              << " avg_opened_total_cost="
              << (opened == 0
                      ? 0
                      : static_cast<int>(opened_total_cost_sum / opened))
              << " avg_final_total_cost="
              << (final_leg == 0
                      ? 0
                      : static_cast<int>(final_total_cost_sum / final_leg))
              << " max_total_cost=" << max_total_cost
              << " max_final_total_cost=" << max_final_total_cost
              << " free_tasks=" << static_cast<int>(free_tasks.size())
              << " active_b0=" << active_total_buckets[0]
              << " active_b1=" << active_total_buckets[1]
              << " active_b2=" << active_total_buckets[2]
              << " active_b3=" << active_total_buckets[3]
              << " active_b4=" << active_total_buckets[4]
              << " active_b5=" << active_total_buckets[5]
              << " active_b6=" << active_total_buckets[6]
              << " active_b7=" << active_total_buckets[7]
              << " opened_b0=" << opened_total_buckets[0]
              << " opened_b1=" << opened_total_buckets[1]
              << " opened_b2=" << opened_total_buckets[2]
              << " opened_b3=" << opened_total_buckets[3]
              << " opened_b4=" << opened_total_buckets[4]
              << " opened_b5=" << opened_total_buckets[5]
              << " opened_b6=" << opened_total_buckets[6]
              << " opened_b7=" << opened_total_buckets[7]
              << " final_b0=" << final_leg_total_buckets[0]
              << " final_b1=" << final_leg_total_buckets[1]
              << " final_b2=" << final_leg_total_buckets[2]
              << " final_b3=" << final_leg_total_buckets[3]
              << " final_b4=" << final_leg_total_buckets[4]
              << " final_b5=" << final_leg_total_buckets[5]
              << " final_b6=" << final_leg_total_buckets[6]
              << " final_b7=" << final_leg_total_buckets[7]
              << " free_remaining_b0=" << free_remaining_buckets[0]
              << " free_remaining_b1=" << free_remaining_buckets[1]
              << " free_remaining_b2=" << free_remaining_buckets[2]
              << " free_remaining_b3=" << free_remaining_buckets[3]
              << " free_remaining_b4=" << free_remaining_buckets[4]
              << " free_remaining_b5=" << free_remaining_buckets[5]
              << " free_remaining_b6=" << free_remaining_buckets[6]
              << " free_remaining_b7=" << free_remaining_buckets[7]
              << std::endl;
}

void emit_iron_task_handoff_diagnostics(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule)
{
    if (!iron_task_handoff_diagnostics_enabled(env))
        return;

    const int now = scheduler_observed_timestep(env);
    IronTaskHandoffDiagnosticsState& state =
        iron_task_handoff_diagnostics_states[&env];
    const int agent_count = static_cast<int>(env.curr_states.size());
    if (static_cast<int>(state.final_reached_task_by_agent.size()) !=
        agent_count)
    {
        state.final_reached_task_by_agent.assign(agent_count, -1);
        state.final_reached_index_by_agent.assign(agent_count, -1);
        state.final_reached_location_by_agent.assign(agent_count, -1);
        state.final_reached_first_timestep_by_agent.assign(agent_count, -1);
    }

    int active = 0;
    int opened = 0;
    int unopened = 0;
    int final_leg = 0;
    int at_next_target = 0;
    int opened_at_next_target = 0;
    int unopened_at_next_target = 0;
    int final_target_reached = 0;
    int final_reached_age_ge_1 = 0;
    int final_reached_age_ge_2 = 0;
    int final_reached_age_ge_5 = 0;
    int final_reached_age_ge_10 = 0;
    int final_reached_age_max = 0;
    long long final_reached_age_sum = 0;
    int active_curr_schedule_dropped = 0;
    int invalid_scheduled_tasks = 0;

    const int agent_limit =
        std::min(agent_count, static_cast<int>(proposed_schedule.size()));
    for (int agent_id = 0; agent_id < agent_limit; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const bool had_current_assignment =
            agent_id < static_cast<int>(env.curr_task_schedule.size()) &&
            env.curr_task_schedule[agent_id] >= 0;
        if (task_id < 0)
        {
            if (had_current_assignment)
                active_curr_schedule_dropped += 1;
            state.final_reached_task_by_agent[agent_id] = -1;
            state.final_reached_index_by_agent[agent_id] = -1;
            state.final_reached_location_by_agent[agent_id] = -1;
            state.final_reached_first_timestep_by_agent[agent_id] = -1;
            continue;
        }

        const auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end() ||
            task_it->second.locations.empty() ||
            task_it->second.idx_next_loc < 0 ||
            task_it->second.idx_next_loc >=
                static_cast<int>(task_it->second.locations.size()))
        {
            invalid_scheduled_tasks += 1;
            state.final_reached_task_by_agent[agent_id] = -1;
            state.final_reached_index_by_agent[agent_id] = -1;
            state.final_reached_location_by_agent[agent_id] = -1;
            state.final_reached_first_timestep_by_agent[agent_id] = -1;
            continue;
        }

        const Task& task = task_it->second;
        const bool is_opened = task.idx_next_loc > 0;
        const bool is_final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        const int target = task.locations[task.idx_next_loc];
        const bool reached = env.curr_states[agent_id].location == target;

        active += 1;
        if (is_opened)
            opened += 1;
        else
            unopened += 1;
        if (reached)
        {
            at_next_target += 1;
            if (is_opened)
                opened_at_next_target += 1;
            else
                unopened_at_next_target += 1;
        }

        if (is_final_leg)
        {
            final_leg += 1;
            if (reached)
            {
                final_target_reached += 1;
                const bool same_reached_target =
                    state.final_reached_task_by_agent[agent_id] == task_id &&
                    state.final_reached_index_by_agent[agent_id] ==
                        task.idx_next_loc &&
                    state.final_reached_location_by_agent[agent_id] == target;
                if (!same_reached_target ||
                    state.final_reached_first_timestep_by_agent[agent_id] < 0)
                {
                    state.final_reached_task_by_agent[agent_id] = task_id;
                    state.final_reached_index_by_agent[agent_id] =
                        task.idx_next_loc;
                    state.final_reached_location_by_agent[agent_id] = target;
                    state.final_reached_first_timestep_by_agent[agent_id] =
                        now;
                }
                const int age = std::max(
                    0,
                    now -
                        state.final_reached_first_timestep_by_agent[agent_id]);
                final_reached_age_sum += age;
                final_reached_age_max =
                    std::max(final_reached_age_max, age);
                if (age >= 1)
                    final_reached_age_ge_1 += 1;
                if (age >= 2)
                    final_reached_age_ge_2 += 1;
                if (age >= 5)
                    final_reached_age_ge_5 += 1;
                if (age >= 10)
                    final_reached_age_ge_10 += 1;
            }
            else
            {
                state.final_reached_task_by_agent[agent_id] = -1;
                state.final_reached_index_by_agent[agent_id] = -1;
                state.final_reached_location_by_agent[agent_id] = -1;
                state.final_reached_first_timestep_by_agent[agent_id] = -1;
            }
        }
        else
        {
            state.final_reached_task_by_agent[agent_id] = -1;
            state.final_reached_index_by_agent[agent_id] = -1;
            state.final_reached_location_by_agent[agent_id] = -1;
            state.final_reached_first_timestep_by_agent[agent_id] = -1;
        }
    }

    const int interval = iron_task_handoff_diagnostics_interval(env);
    if (state.last_emit_timestep >= 0 &&
        now - state.last_emit_timestep < interval)
    {
        return;
    }
    state.last_emit_timestep = now;

    const int cumulative_finished =
        env_num_task_finished_or_negative_one(env);
    int finished_delta = -1;
    if (cumulative_finished >= 0)
    {
        if (state.last_num_task_finished >= 0)
            finished_delta = cumulative_finished - state.last_num_task_finished;
        state.last_num_task_finished = cumulative_finished;
    }

    LORR_PROFILE_ADD(
        "combined.scheduler.iron_task_handoff_active",
        active);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_task_handoff_final_leg",
        final_leg);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_task_handoff_final_target_reached",
        final_target_reached);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_task_handoff_finished_delta",
        finished_delta);

    std::cout << "[LORR_IRON_TASK_HANDOFF]"
              << " timestep=" << now
              << " cumulative_finished=" << cumulative_finished
              << " finished_delta=" << finished_delta
              << " active=" << active
              << " opened=" << opened
              << " unopened=" << unopened
              << " final_leg=" << final_leg
              << " at_next_target=" << at_next_target
              << " opened_at_next_target=" << opened_at_next_target
              << " unopened_at_next_target=" << unopened_at_next_target
              << " final_target_reached=" << final_target_reached
              << " final_reached_age_avg="
              << (final_target_reached == 0
                      ? 0
                      : static_cast<int>(
                            final_reached_age_sum / final_target_reached))
              << " final_reached_age_max=" << final_reached_age_max
              << " final_reached_age_ge_1=" << final_reached_age_ge_1
              << " final_reached_age_ge_2=" << final_reached_age_ge_2
              << " final_reached_age_ge_5=" << final_reached_age_ge_5
              << " final_reached_age_ge_10=" << final_reached_age_ge_10
              << " new_tasks=" << static_cast<int>(env.new_tasks.size())
              << " new_freeagents="
              << static_cast<int>(env.new_freeagents.size())
              << " free_agents=" << static_cast<int>(free_agents.size())
              << " free_tasks=" << static_cast<int>(free_tasks.size())
              << " task_pool_size="
              << static_cast<int>(env.task_pool.size())
              << " active_curr_schedule_dropped="
              << active_curr_schedule_dropped
              << " invalid_scheduled_tasks=" << invalid_scheduled_tasks
              << std::endl;
}

void emit_iron_active_final_leg_lifecycle_diagnostics(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule)
{
    if (!iron_active_final_leg_lifecycle_diagnostics_enabled(env))
        return;

    const int now = scheduler_observed_timestep(env);
    IronActiveFinalLegLifecycleState& state =
        iron_active_final_leg_lifecycle_states[&env];
    const int agent_count = static_cast<int>(env.curr_states.size());
    if (static_cast<int>(state.task_id_by_agent.size()) != agent_count)
    {
        state.task_id_by_agent.assign(agent_count, -1);
        state.task_index_by_agent.assign(agent_count, -1);
        state.target_by_agent.assign(agent_count, -1);
        state.first_seen_timestep_by_agent.assign(agent_count, -1);
        state.last_distance_by_agent.assign(agent_count, -1);
        state.min_distance_by_agent.assign(agent_count, -1);
        state.non_improving_ticks_by_agent.assign(agent_count, 0);
    }

    int active = 0;
    int reached = 0;
    int invalid = 0;
    int non_final_active = 0;
    int age_ge_100 = 0;
    int age_ge_300 = 0;
    int age_ge_600 = 0;
    int age_ge_1000 = 0;
    int stagnant_ge_20 = 0;
    int stagnant_ge_50 = 0;
    int stagnant_ge_100 = 0;
    int stale = 0;
    int stale_not_reached = 0;
    int distance_le_4 = 0;
    int distance_le_8 = 0;
    int distance_le_16 = 0;
    int distance_le_32 = 0;
    int distance_le_64 = 0;
    int distance_gt_64 = 0;
    int age_max = 0;
    int stagnant_max = 0;
    int distance_max = 0;
    long long age_sum = 0;
    long long stagnant_sum = 0;
    long long distance_sum = 0;

    const int stale_ticks =
        iron_active_final_leg_lifecycle_stale_ticks(env);
    const int agent_limit =
        std::min(agent_count, static_cast<int>(proposed_schedule.size()));
    for (int agent_id = 0; agent_id < agent_limit; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto reset_agent = [&]() {
            state.task_id_by_agent[agent_id] = -1;
            state.task_index_by_agent[agent_id] = -1;
            state.target_by_agent[agent_id] = -1;
            state.first_seen_timestep_by_agent[agent_id] = -1;
            state.last_distance_by_agent[agent_id] = -1;
            state.min_distance_by_agent[agent_id] = -1;
            state.non_improving_ticks_by_agent[agent_id] = 0;
        };

        if (task_id < 0)
        {
            reset_agent();
            continue;
        }
        const auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end() ||
            task_it->second.locations.empty() ||
            task_it->second.idx_next_loc < 0 ||
            task_it->second.idx_next_loc >=
                static_cast<int>(task_it->second.locations.size()))
        {
            invalid += 1;
            reset_agent();
            continue;
        }

        const Task& task = task_it->second;
        const bool is_final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        if (!is_final_leg)
        {
            non_final_active += 1;
            reset_agent();
            continue;
        }

        const int target = task.locations[task.idx_next_loc];
        const int distance =
            manhattan_distance(env, env.curr_states[agent_id].location, target);
        const bool same_lifecycle =
            state.task_id_by_agent[agent_id] == task_id &&
            state.task_index_by_agent[agent_id] == task.idx_next_loc &&
            state.target_by_agent[agent_id] == target &&
            state.first_seen_timestep_by_agent[agent_id] >= 0;

        if (!same_lifecycle)
        {
            state.task_id_by_agent[agent_id] = task_id;
            state.task_index_by_agent[agent_id] = task.idx_next_loc;
            state.target_by_agent[agent_id] = target;
            state.first_seen_timestep_by_agent[agent_id] = now;
            state.last_distance_by_agent[agent_id] = distance;
            state.min_distance_by_agent[agent_id] = distance;
            state.non_improving_ticks_by_agent[agent_id] = 0;
        }
        else
        {
            if (distance < state.last_distance_by_agent[agent_id])
            {
                state.non_improving_ticks_by_agent[agent_id] = 0;
            }
            else
            {
                state.non_improving_ticks_by_agent[agent_id] += 1;
            }
            state.last_distance_by_agent[agent_id] = distance;
            state.min_distance_by_agent[agent_id] =
                std::min(state.min_distance_by_agent[agent_id], distance);
        }

        const int age =
            std::max(0, now - state.first_seen_timestep_by_agent[agent_id]);
        const int stagnant =
            state.non_improving_ticks_by_agent[agent_id];
        active += 1;
        if (distance == 0)
            reached += 1;
        if (age >= 100)
            age_ge_100 += 1;
        if (age >= 300)
            age_ge_300 += 1;
        if (age >= 600)
            age_ge_600 += 1;
        if (age >= 1000)
            age_ge_1000 += 1;
        if (stagnant >= 20)
            stagnant_ge_20 += 1;
        if (stagnant >= 50)
            stagnant_ge_50 += 1;
        if (stagnant >= 100)
            stagnant_ge_100 += 1;
        if (stagnant >= stale_ticks)
        {
            stale += 1;
            if (distance > 0)
                stale_not_reached += 1;
        }
        if (distance <= 4)
            distance_le_4 += 1;
        else if (distance <= 8)
            distance_le_8 += 1;
        else if (distance <= 16)
            distance_le_16 += 1;
        else if (distance <= 32)
            distance_le_32 += 1;
        else if (distance <= 64)
            distance_le_64 += 1;
        else
            distance_gt_64 += 1;

        age_sum += age;
        stagnant_sum += stagnant;
        distance_sum += distance;
        age_max = std::max(age_max, age);
        stagnant_max = std::max(stagnant_max, stagnant);
        distance_max = std::max(distance_max, distance);
    }

    for (int agent_id = agent_limit; agent_id < agent_count; ++agent_id)
    {
        state.task_id_by_agent[agent_id] = -1;
        state.task_index_by_agent[agent_id] = -1;
        state.target_by_agent[agent_id] = -1;
        state.first_seen_timestep_by_agent[agent_id] = -1;
        state.last_distance_by_agent[agent_id] = -1;
        state.min_distance_by_agent[agent_id] = -1;
        state.non_improving_ticks_by_agent[agent_id] = 0;
    }

    const int interval =
        iron_active_final_leg_lifecycle_diagnostics_interval(env);
    if (state.last_emit_timestep >= 0 &&
        now - state.last_emit_timestep < interval)
    {
        return;
    }
    state.last_emit_timestep = now;

    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_final_leg_lifecycle_active",
        active);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_final_leg_lifecycle_stale",
        stale);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_active_final_leg_lifecycle_stale_not_reached",
        stale_not_reached);

    std::cout << "[LORR_IRON_ACTIVE_FINAL_LEG_LIFECYCLE]"
              << " timestep=" << now
              << " active=" << active
              << " reached=" << reached
              << " non_final_active=" << non_final_active
              << " invalid=" << invalid
              << " age_avg="
              << (active == 0
                      ? 0
                      : static_cast<int>(age_sum / active))
              << " age_max=" << age_max
              << " age_ge_100=" << age_ge_100
              << " age_ge_300=" << age_ge_300
              << " age_ge_600=" << age_ge_600
              << " age_ge_1000=" << age_ge_1000
              << " stagnant_avg="
              << (active == 0
                      ? 0
                      : static_cast<int>(stagnant_sum / active))
              << " stagnant_max=" << stagnant_max
              << " stagnant_ge_20=" << stagnant_ge_20
              << " stagnant_ge_50=" << stagnant_ge_50
              << " stagnant_ge_100=" << stagnant_ge_100
              << " stale_ticks=" << stale_ticks
              << " stale=" << stale
              << " stale_not_reached=" << stale_not_reached
              << " distance_avg="
              << (active == 0
                      ? 0
                      : static_cast<int>(distance_sum / active))
              << " distance_max=" << distance_max
              << " distance_le_4=" << distance_le_4
              << " distance_le_8=" << distance_le_8
              << " distance_le_16=" << distance_le_16
              << " distance_le_32=" << distance_le_32
              << " distance_le_64=" << distance_le_64
              << " distance_gt_64=" << distance_gt_64
              << " task_pool_size="
              << static_cast<int>(env.task_pool.size())
              << " new_tasks=" << static_cast<int>(env.new_tasks.size())
              << " new_freeagents="
              << static_cast<int>(env.new_freeagents.size())
              << " free_agents=" << static_cast<int>(free_agents.size())
              << " free_tasks=" << static_cast<int>(free_tasks.size())
              << std::endl;
}

void emit_iron_low_yield_active_assignment_diagnostics(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule)
{
    if (!iron_low_yield_active_assignment_diagnostics_enabled(env))
        return;

    const int now = scheduler_observed_timestep(env);
    IronLowYieldActiveAssignmentDiagnosticsState& state =
        iron_low_yield_active_assignment_diagnostics_states[&env];
    const int agent_count = static_cast<int>(env.curr_states.size());
    if (static_cast<int>(state.task_id_by_agent.size()) != agent_count)
    {
        state.task_id_by_agent.assign(agent_count, -1);
        state.task_index_by_agent.assign(agent_count, -1);
        state.target_by_agent.assign(agent_count, -1);
        state.last_distance_by_agent.assign(agent_count, -1);
        state.non_improving_ticks_by_agent.assign(agent_count, 0);
    }

    const int min_age = iron_low_yield_active_assignment_min_age(env);
    const int min_distance = iron_low_yield_active_assignment_min_distance(env);
    const int stale_ticks = iron_low_yield_active_assignment_stale_ticks(env);
    const int replacement_slack =
        iron_low_yield_active_assignment_replacement_slack(env);
    const int replacement_scan_limit =
        iron_low_yield_active_assignment_replacement_scan_limit(env);

    int active = 0;
    int unopened = 0;
    int opened_nonfinal = 0;
    int final_leg = 0;
    int invalid = 0;
    int old_long_unopened = 0;
    int old_long_nonfinal = 0;
    int stale_unopened = 0;
    int stale_nonfinal = 0;
    int distance_ge_min_unopened = 0;
    int distance_ge_min_nonfinal = 0;
    int age_ge_min_unopened = 0;
    int age_ge_min_nonfinal = 0;
    int distance_max_unopened = 0;
    int distance_max_nonfinal = 0;
    int age_max_unopened = 0;
    int age_max_nonfinal = 0;
    long long distance_sum_unopened = 0;
    long long distance_sum_nonfinal = 0;
    long long age_sum_unopened = 0;
    long long age_sum_nonfinal = 0;

    const int agent_limit =
        std::min(agent_count, static_cast<int>(proposed_schedule.size()));
    for (int agent_id = 0; agent_id < agent_limit; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto reset_agent = [&]() {
            state.task_id_by_agent[agent_id] = -1;
            state.task_index_by_agent[agent_id] = -1;
            state.target_by_agent[agent_id] = -1;
            state.last_distance_by_agent[agent_id] = -1;
            state.non_improving_ticks_by_agent[agent_id] = 0;
        };

        if (task_id < 0)
        {
            reset_agent();
            continue;
        }
        const auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end() ||
            task_it->second.locations.empty() ||
            task_it->second.idx_next_loc < 0 ||
            task_it->second.idx_next_loc >=
                static_cast<int>(task_it->second.locations.size()))
        {
            invalid += 1;
            reset_agent();
            continue;
        }

        const Task& task = task_it->second;
        const bool is_unopened = task.idx_next_loc == 0;
        const bool is_final_leg =
            task.idx_next_loc > 0 &&
            task.idx_next_loc + 1 >= static_cast<int>(task.locations.size());
        const bool is_opened_nonfinal = task.idx_next_loc > 0 && !is_final_leg;
        const int target = task.locations[task.idx_next_loc];
        const int distance =
            manhattan_distance(env, env.curr_states[agent_id].location, target);
        const int task_age =
            task.t_revealed >= 0 ? std::max(0, now - task.t_revealed) : 0;

        active += 1;
        if (is_unopened)
            unopened += 1;
        else if (is_opened_nonfinal)
            opened_nonfinal += 1;
        else if (is_final_leg)
            final_leg += 1;

        const bool same_assignment =
            state.task_id_by_agent[agent_id] == task_id &&
            state.task_index_by_agent[agent_id] == task.idx_next_loc &&
            state.target_by_agent[agent_id] == target &&
            state.last_distance_by_agent[agent_id] >= 0;
        if (same_assignment)
        {
            if (distance < state.last_distance_by_agent[agent_id])
                state.non_improving_ticks_by_agent[agent_id] = 0;
            else
                state.non_improving_ticks_by_agent[agent_id] += 1;
        }
        else
        {
            state.task_id_by_agent[agent_id] = task_id;
            state.task_index_by_agent[agent_id] = task.idx_next_loc;
            state.target_by_agent[agent_id] = target;
            state.non_improving_ticks_by_agent[agent_id] = 0;
        }
        state.last_distance_by_agent[agent_id] = distance;

        const int stagnant = state.non_improving_ticks_by_agent[agent_id];
        const bool old_long = task_age >= min_age && distance >= min_distance;
        const bool stale = stagnant >= stale_ticks && distance > 0;
        if (is_unopened)
        {
            distance_sum_unopened += distance;
            age_sum_unopened += task_age;
            distance_max_unopened = std::max(distance_max_unopened, distance);
            age_max_unopened = std::max(age_max_unopened, task_age);
            if (distance >= min_distance)
                distance_ge_min_unopened += 1;
            if (task_age >= min_age)
                age_ge_min_unopened += 1;
            if (old_long)
                old_long_unopened += 1;
            if (stale)
                stale_unopened += 1;
        }
        else if (is_opened_nonfinal)
        {
            distance_sum_nonfinal += distance;
            age_sum_nonfinal += task_age;
            distance_max_nonfinal = std::max(distance_max_nonfinal, distance);
            age_max_nonfinal = std::max(age_max_nonfinal, task_age);
            if (distance >= min_distance)
                distance_ge_min_nonfinal += 1;
            if (task_age >= min_age)
                age_ge_min_nonfinal += 1;
            if (old_long)
                old_long_nonfinal += 1;
            if (stale)
                stale_nonfinal += 1;
        }
    }

    for (int agent_id = agent_limit; agent_id < agent_count; ++agent_id)
    {
        state.task_id_by_agent[agent_id] = -1;
        state.task_index_by_agent[agent_id] = -1;
        state.target_by_agent[agent_id] = -1;
        state.last_distance_by_agent[agent_id] = -1;
        state.non_improving_ticks_by_agent[agent_id] = 0;
    }

    int replacement_scanned = 0;
    int replacement_fit = 0;
    int replacement_short = 0;
    int replacement_remaining_min = std::numeric_limits<int>::max();
    long long replacement_remaining_sum = 0;
    const int simulation_limit = shared_env_simulation_time_limit_or_zero(env);
    const int remaining_time =
        simulation_limit > 0 ? std::max(0, simulation_limit - now) : 0;
    const int replacement_threshold =
        simulation_limit > 0 ? remaining_time + replacement_slack : 0;
    if (simulation_limit > 0 && replacement_scan_limit > 0)
    {
        for (int task_id : free_tasks)
        {
            if (replacement_scanned >= replacement_scan_limit)
                break;
            const auto task_it = env.task_pool.find(task_id);
            if (task_it == env.task_pool.end())
                continue;
            replacement_scanned += 1;
            const int remaining_cost =
                estimate_task_remaining_manhattan_cost(env, task_it->second);
            replacement_remaining_min =
                std::min(replacement_remaining_min, remaining_cost);
            replacement_remaining_sum += remaining_cost;
            if (remaining_cost <= replacement_threshold)
                replacement_fit += 1;
            if (remaining_cost <= replacement_threshold / 2)
                replacement_short += 1;
        }
    }
    if (replacement_remaining_min == std::numeric_limits<int>::max())
        replacement_remaining_min = 0;

    const int interval =
        iron_low_yield_active_assignment_diagnostics_interval(env);
    if (state.last_emit_timestep >= 0 &&
        now - state.last_emit_timestep < interval)
    {
        return;
    }
    state.last_emit_timestep = now;

    LORR_PROFILE_ADD(
        "combined.scheduler.iron_low_yield_active_assignment_active",
        active);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_low_yield_active_assignment_unopened",
        unopened);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_low_yield_active_assignment_opened_nonfinal",
        opened_nonfinal);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_low_yield_active_assignment_old_long_unopened",
        old_long_unopened);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_low_yield_active_assignment_old_long_nonfinal",
        old_long_nonfinal);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_low_yield_active_assignment_stale_unopened",
        stale_unopened);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_low_yield_active_assignment_stale_nonfinal",
        stale_nonfinal);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_low_yield_active_assignment_replacement_fit",
        replacement_fit);

    std::cout << "[LORR_IRON_LOW_YIELD_ACTIVE_ASSIGNMENT]"
              << " timestep=" << now
              << " active=" << active
              << " unopened=" << unopened
              << " opened_nonfinal=" << opened_nonfinal
              << " final_leg=" << final_leg
              << " invalid=" << invalid
              << " min_age=" << min_age
              << " min_distance=" << min_distance
              << " stale_ticks=" << stale_ticks
              << " old_long_unopened=" << old_long_unopened
              << " old_long_nonfinal=" << old_long_nonfinal
              << " stale_unopened=" << stale_unopened
              << " stale_nonfinal=" << stale_nonfinal
              << " age_ge_min_unopened=" << age_ge_min_unopened
              << " age_ge_min_nonfinal=" << age_ge_min_nonfinal
              << " distance_ge_min_unopened="
              << distance_ge_min_unopened
              << " distance_ge_min_nonfinal="
              << distance_ge_min_nonfinal
              << " unopened_age_avg="
              << (unopened == 0 ? 0 : static_cast<int>(age_sum_unopened / unopened))
              << " nonfinal_age_avg="
              << (opened_nonfinal == 0
                      ? 0
                      : static_cast<int>(age_sum_nonfinal / opened_nonfinal))
              << " unopened_distance_avg="
              << (unopened == 0
                      ? 0
                      : static_cast<int>(distance_sum_unopened / unopened))
              << " nonfinal_distance_avg="
              << (opened_nonfinal == 0
                      ? 0
                      : static_cast<int>(distance_sum_nonfinal / opened_nonfinal))
              << " unopened_age_max=" << age_max_unopened
              << " nonfinal_age_max=" << age_max_nonfinal
              << " unopened_distance_max=" << distance_max_unopened
              << " nonfinal_distance_max=" << distance_max_nonfinal
              << " remaining_time=" << remaining_time
              << " replacement_threshold=" << replacement_threshold
              << " replacement_scanned=" << replacement_scanned
              << " replacement_fit=" << replacement_fit
              << " replacement_short=" << replacement_short
              << " replacement_remaining_avg="
              << (replacement_scanned == 0
                      ? 0
                      : static_cast<int>(
                            replacement_remaining_sum /
                            replacement_scanned))
              << " replacement_remaining_min="
              << replacement_remaining_min
              << " free_agents=" << static_cast<int>(free_agents.size())
              << " free_tasks=" << static_cast<int>(free_tasks.size())
              << std::endl;
}

int count_iron_agent_coupled_final_opportunities(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule,
    int max_total_cost)
{
    int opportunities = 0;
    const int agent_limit =
        std::min(
            static_cast<int>(proposed_schedule.size()),
            static_cast<int>(env.curr_states.size()));
    for (int agent_id = 0; agent_id < agent_limit; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        const Task& task = task_it->second;
        if (task.locations.empty() ||
            task.idx_next_loc <= 0 ||
            task.idx_next_loc >= static_cast<int>(task.locations.size()) ||
            task.idx_next_loc + 1 < static_cast<int>(task.locations.size()))
        {
            continue;
        }

        const int target = task_next_location(task);
        const int pickup_cost =
            manhattan_distance(env, env.curr_states[agent_id].location, target);
        const int remaining_cost =
            estimate_task_remaining_manhattan_cost(env, task);
        const int total_cost = clamp_cost_sum(pickup_cost, remaining_cost);
        if (total_cost <= max_total_cost)
            opportunities += 1;
    }
    return opportunities;
}

int apply_iron_agent_coupled_finish_shield(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule,
    int assignment_budget)
{
    if (!iron_agent_coupled_finish_shield_enabled(env) ||
        assignment_budget == std::numeric_limits<int>::max() ||
        assignment_budget <= 0)
    {
        return assignment_budget;
    }

    const int now = scheduler_observed_timestep(env);
    const int start = iron_agent_coupled_finish_shield_start_timestep(env);
    const int end = iron_agent_coupled_finish_shield_end_timestep(env);
    if (now < start || (end > 0 && now >= end))
        return assignment_budget;

    const int max_total_cost =
        iron_agent_coupled_finish_shield_max_total_cost(env);
    const int min_final_count =
        iron_agent_coupled_finish_shield_min_final_count(env);
    const int final_opportunities =
        count_iron_agent_coupled_final_opportunities(
            env,
            proposed_schedule,
            max_total_cost);
    if (final_opportunities < min_final_count)
    {
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_agent_coupled_finish_shield_candidates",
            final_opportunities);
        return assignment_budget;
    }

    const int reserve_pct =
        iron_agent_coupled_finish_shield_reserve_pct(env);
    const int max_reduction =
        iron_agent_coupled_finish_shield_max_reduction(env);
    if (reserve_pct <= 0 || max_reduction <= 0)
        return assignment_budget;

    const int min_budget =
        std::min(
            assignment_budget,
            iron_agent_coupled_finish_shield_min_budget(env));
    int reduction =
        static_cast<int>(
            (static_cast<long long>(assignment_budget) * reserve_pct) / 100);
    reduction = std::min(reduction, max_reduction);
    reduction = std::min(reduction, final_opportunities);
    reduction = std::min(reduction, assignment_budget - min_budget);
    if (reduction <= 0)
        return assignment_budget;

    const int adjusted_budget = assignment_budget - reduction;
    LORR_PROFILE_COUNT(
        "combined.scheduler.iron_agent_coupled_finish_shield_applied");
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_finish_shield_candidates",
        final_opportunities);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_finish_shield_reduction",
        reduction);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_finish_shield_budget_before",
        assignment_budget);
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_agent_coupled_finish_shield_budget_after",
        adjusted_budget);

    if (iron_agent_coupled_finish_shield_stdout_enabled(env))
    {
        std::cout << "[LORR_IRON_AGENT_COUPLED_FINISH_SHIELD]"
                  << " timestep=" << now
                  << " budget_before=" << assignment_budget
                  << " budget_after=" << adjusted_budget
                  << " reduction=" << reduction
                  << " final_opportunities=" << final_opportunities
                  << " max_total_cost=" << max_total_cost
                  << " min_final_count=" << min_final_count
                  << " reserve_pct=" << reserve_pct
                  << " max_reduction=" << max_reduction
                  << " min_budget=" << min_budget
                  << std::endl;
    }

    return adjusted_budget;
}

bool traversable_cell(const SharedEnvironment& env, int location)
{
    return location >= 0 &&
           location < static_cast<int>(env.map.size()) &&
           env.map[location] != 1;
}

bool open_neighbor_cell(const SharedEnvironment& env, int row, int col)
{
    if (row < 0 || row >= env.rows || col < 0 || col >= env.cols)
        return false;
    return traversable_cell(env, row * env.cols + col);
}

int traversable_neighbor_degree(const SharedEnvironment& env, int location)
{
    if (!traversable_cell(env, location) || env.cols <= 0)
        return 0;
    const int row = location / env.cols;
    const int col = location % env.cols;
    int degree = 0;
    degree += open_neighbor_cell(env, row - 1, col) ? 1 : 0;
    degree += open_neighbor_cell(env, row + 1, col) ? 1 : 0;
    degree += open_neighbor_cell(env, row, col - 1) ? 1 : 0;
    degree += open_neighbor_cell(env, row, col + 1) ? 1 : 0;
    return degree;
}

int warehouse_boundary_side(const SharedEnvironment& env, int location, int margin)
{
    if (location < 0 || env.cols <= 0 || env.rows <= 0)
        return 0;
    const int row = location / env.cols;
    if (row < 0 || row >= env.rows)
        return 0;
    const int clamped_margin = std::max(1, std::min(margin, env.rows / 2));
    if (row < clamped_margin)
        return -1;
    if (row >= env.rows - clamped_margin)
        return 1;
    return row < env.rows / 2 ? -1 : 1;
}

int warehouse_handoff_edge_penalty(
    const SharedEnvironment& env,
    int agent_location,
    const Task& task,
    int weight,
    int boundary_margin)
{
    if (weight <= 0)
        return 0;
    const int pickup = task_next_location(task);
    if (pickup < 0)
        return 0;
    const int pickup_side =
        warehouse_boundary_side(env, pickup, boundary_margin);
    if (pickup_side == 0)
        return 0;
    const int agent_side =
        warehouse_boundary_side(env, agent_location, boundary_margin);
    if (agent_side == 0 || agent_side == pickup_side)
        return 0;
    return weight;
}

bool room_portal_cell(const SharedEnvironment& env, int location)
{
    if (!traversable_cell(env, location) || env.cols <= 0)
        return false;

    const int row = location / env.cols;
    const int col = location % env.cols;
    const bool up = open_neighbor_cell(env, row - 1, col);
    const bool down = open_neighbor_cell(env, row + 1, col);
    const bool left = open_neighbor_cell(env, row, col - 1);
    const bool right = open_neighbor_cell(env, row, col + 1);

    return (up && down && !left && !right) ||
           (left && right && !up && !down);
}

RoomPortalDistanceCacheEntry build_room_portal_distance_cache(
    const SharedEnvironment& env)
{
    RoomPortalDistanceCacheEntry entry;
    entry.map_name = env.map_name;
    entry.rows = env.rows;
    entry.cols = env.cols;
    entry.map_size = env.map.size();
    entry.distance_to_portal.assign(env.map.size(), -1);
    entry.nearest_portal.assign(env.map.size(), -1);
    entry.portal_stripped_component.assign(env.map.size(), -1);
    std::vector<char> is_portal(env.map.size(), 0);

    std::vector<int> queue;
    queue.reserve(env.map.size());
    for (int location = 0; location < static_cast<int>(env.map.size()); ++location)
    {
        if (!room_portal_cell(env, location))
            continue;
        is_portal[static_cast<std::size_t>(location)] = 1;
        entry.distance_to_portal[location] = 0;
        entry.nearest_portal[location] = location;
        queue.push_back(location);
        entry.portal_count += 1;
    }

    for (std::size_t head = 0; head < queue.size(); ++head)
    {
        const int location = queue[head];
        const int row = location / env.cols;
        const int col = location % env.cols;
        for (const int next :
             {location - env.cols, location + env.cols, location - 1, location + 1})
        {
            if (!traversable_cell(env, next))
                continue;
            const int next_row = next / env.cols;
            const int next_col = next % env.cols;
            if (std::abs(next_row - row) + std::abs(next_col - col) != 1)
                continue;
            if (entry.distance_to_portal[next] >= 0)
                continue;
            entry.distance_to_portal[next] =
                entry.distance_to_portal[location] + 1;
            entry.nearest_portal[next] = entry.nearest_portal[location];
            queue.push_back(next);
        }
    }

    queue.clear();
    for (int location = 0; location < static_cast<int>(env.map.size()); ++location)
    {
        if (!traversable_cell(env, location) ||
            is_portal[static_cast<std::size_t>(location)] ||
            entry.portal_stripped_component[location] >= 0)
        {
            continue;
        }

        const int component_id = entry.component_count++;
        entry.portal_stripped_component[location] = component_id;
        queue.push_back(location);
        for (std::size_t head = 0; head < queue.size(); ++head)
        {
            const int current = queue[head];
            const int row = current / env.cols;
            const int col = current % env.cols;
            for (const int next :
                 {current - env.cols, current + env.cols, current - 1, current + 1})
            {
                if (!traversable_cell(env, next) ||
                    is_portal[static_cast<std::size_t>(next)] ||
                    entry.portal_stripped_component[next] >= 0)
                {
                    continue;
                }
                const int next_row = next / env.cols;
                const int next_col = next % env.cols;
                if (std::abs(next_row - row) + std::abs(next_col - col) != 1)
                    continue;
                entry.portal_stripped_component[next] = component_id;
                queue.push_back(next);
            }
        }
        queue.clear();
    }

    return entry;
}

const RoomPortalDistanceCacheEntry& room_portal_distance_cache_for(
    const SharedEnvironment& env)
{
    auto& entry = room_portal_distance_cache[&env];
    if (entry.rows != env.rows ||
        entry.cols != env.cols ||
        entry.map_size != env.map.size() ||
        entry.map_name != env.map_name ||
        entry.distance_to_portal.size() != env.map.size() ||
        entry.nearest_portal.size() != env.map.size() ||
        entry.portal_stripped_component.size() != env.map.size())
    {
        entry = build_room_portal_distance_cache(env);
    }
    return entry;
}

int room_portal_distance(const SharedEnvironment& env, int location)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    const RoomPortalDistanceCacheEntry& cache =
        room_portal_distance_cache_for(env);
    if (location < 0 ||
        location >= static_cast<int>(cache.distance_to_portal.size()) ||
        cache.portal_count <= 0)
    {
        return -1;
    }
    return cache.distance_to_portal[location];
}

int room_portal_component(const SharedEnvironment& env, int location)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    const RoomPortalDistanceCacheEntry& cache =
        room_portal_distance_cache_for(env);
    if (location < 0 ||
        location >= static_cast<int>(cache.portal_stripped_component.size()))
    {
        return -1;
    }
    return cache.portal_stripped_component[location];
}

int room_portal_nearest(const SharedEnvironment& env, int location)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return -1;
    }
    const RoomPortalDistanceCacheEntry& cache =
        room_portal_distance_cache_for(env);
    if (location < 0 ||
        location >= static_cast<int>(cache.nearest_portal.size()) ||
        cache.portal_count <= 0)
    {
        return -1;
    }
    return cache.nearest_portal[location];
}

int room_portal_axis(const SharedEnvironment& env, int portal_location)
{
    if (!room_portal_cell(env, portal_location) || env.cols <= 0)
        return 0;

    const int row = portal_location / env.cols;
    const int col = portal_location % env.cols;
    const bool up = open_neighbor_cell(env, row - 1, col);
    const bool down = open_neighbor_cell(env, row + 1, col);
    const bool left = open_neighbor_cell(env, row, col - 1);
    const bool right = open_neighbor_cell(env, row, col + 1);
    if (up && down && !left && !right)
        return 1;
    if (left && right && !up && !down)
        return 2;
    return 0;
}

int room_portal_approach_side(
    const SharedEnvironment& env,
    int location,
    int portal_location)
{
    if (location < 0 || portal_location < 0 || env.cols <= 0)
        return 0;

    const int axis = room_portal_axis(env, portal_location);
    if (axis == 0)
        return 0;

    const int portal_row = portal_location / env.cols;
    const int portal_col = portal_location % env.cols;
    const int row = location / env.cols;
    const int col = location % env.cols;
    if (axis == 1)
        return (row > portal_row) - (row < portal_row);
    if (axis == 2)
        return (col > portal_col) - (col < portal_col);
    return 0;
}

bool room_portal_task_component_mode_matches(
    const SharedEnvironment& env,
    const Task& task,
    int next_location_index,
    int component_mode)
{
    if (component_mode == 0)
        return true;
    if (next_location_index < 0 ||
        next_location_index + 1 >= static_cast<int>(task.locations.size()))
    {
        return false;
    }

    const int current_component =
        room_portal_component(
            env,
            task.locations[static_cast<std::size_t>(next_location_index)]);
    const int following_component =
        room_portal_component(
            env,
            task.locations[static_cast<std::size_t>(next_location_index + 1)]);
    if (current_component < 0 || following_component < 0)
        return false;

    const bool same_component = current_component == following_component;
    if (component_mode == 1)
        return same_component;
    if (component_mode == 2)
        return !same_component;
    return true;
}

bool room_portal_location_on_axis(
    const SharedEnvironment& env,
    int location,
    int portal_location)
{
    if (location < 0 || portal_location < 0 || env.cols <= 0)
        return false;

    const int axis = room_portal_axis(env, portal_location);
    if (axis == 0)
        return false;

    const int portal_row = portal_location / env.cols;
    const int portal_col = portal_location % env.cols;
    const int row = location / env.cols;
    const int col = location % env.cols;
    if (axis == 1)
        return col == portal_col;
    if (axis == 2)
        return row == portal_row;
    return false;
}

bool room_portal_task_structure_mode_matches(
    const SharedEnvironment& env,
    int location,
    int portal_distance,
    int structure_mode)
{
    if (structure_mode == 0)
        return true;
    if (portal_distance < 0)
        return false;
    if (structure_mode == 1)
        return portal_distance == 0;

    const int portal_location = room_portal_nearest(env, location);
    if (portal_location < 0)
        return false;

    const bool on_axis =
        room_portal_location_on_axis(env, location, portal_location);
    if (structure_mode == 2)
        return on_axis;
    if (structure_mode == 3)
        return !on_axis;
    return true;
}

bool room_portal_edge_component_mode_matches(
    const SharedEnvironment& env,
    int agent_location,
    int task_location,
    int component_mode)
{
    if (component_mode == 0)
        return true;

    const int agent_component =
        room_portal_component(env, agent_location);
    const int task_component =
        room_portal_component(env, task_location);
    if (agent_component < 0 || task_component < 0)
        return false;

    const bool same_component = agent_component == task_component;
    if (component_mode == 1)
        return same_component;
    if (component_mode == 2)
        return !same_component;
    return true;
}

bool room_portal_edge_approach_mode_matches(
    const SharedEnvironment& env,
    int agent_location,
    int task_location,
    int approach_mode)
{
    if (approach_mode == 0)
        return true;

    const int agent_portal = room_portal_nearest(env, agent_location);
    const int task_portal = room_portal_nearest(env, task_location);
    if (agent_portal < 0 || task_portal < 0 || agent_portal != task_portal)
        return false;

    const int agent_side =
        room_portal_approach_side(env, agent_location, agent_portal);
    const int task_side =
        room_portal_approach_side(env, task_location, task_portal);
    if (agent_side == 0 || task_side == 0)
        return false;

    const bool same_side = agent_side == task_side;
    if (approach_mode == 1)
        return same_side;
    if (approach_mode == 2)
        return !same_side;
    return true;
}

int room_portal_candidate_edge_adjustment(
    const SharedEnvironment& env,
    int agent_location,
    const Task& task,
    int adjustment,
    int radius,
    int component_mode,
    int approach_mode,
    int max_agent_portal_distance)
{
    if (adjustment == 0 || task.locations.empty())
        return 0;

    const int next_location = task_next_location(task);
    const int portal_distance = room_portal_distance(env, next_location);
    if (portal_distance < 0 || portal_distance > radius)
        return 0;
    if (max_agent_portal_distance >= 0)
    {
        const int agent_portal_distance =
            room_portal_distance(env, agent_location);
        if (agent_portal_distance < 0 ||
            agent_portal_distance > max_agent_portal_distance)
        {
            return 0;
        }
    }
    if (!room_portal_edge_component_mode_matches(
            env,
            agent_location,
            next_location,
            component_mode))
    {
        return 0;
    }
    if (!room_portal_edge_approach_mode_matches(
            env,
            agent_location,
            next_location,
            approach_mode))
    {
        return 0;
    }
    return adjustment;
}

int evaluate_task_suffix_cost(
    const SharedEnvironment& env,
    int task_id,
    int room_portal_adjustment,
    int room_portal_min_distance,
    int room_portal_radius,
    int room_portal_component_mode,
    int room_portal_structure_mode)
{
    LORR_PROFILE_SCOPE("combined.scheduler.task_suffix_cost");
    const Task& task = env.task_pool.at(task_id);
    if (task.locations.size() <= 1)
        return 0;

    int suffix_cost = 0;
    bool suffix_cost_set = false;
    if (scheduler_guided_task_suffix_enabled(env))
    {
        int guided_cost = CombinedTrackGuidance::sequence_cost(env, task.locations);
        if (guided_cost < std::numeric_limits<int>::max() / 8)
        {
            LORR_PROFILE_COUNT("combined.scheduler.guided_task_suffix_cost_used");
            suffix_cost = guided_cost;
            suffix_cost_set = true;
        }
    }

    if (!suffix_cost_set)
    {
        LORR_PROFILE_COUNT("combined.scheduler.manhattan_task_suffix_cost_used");
        suffix_cost = estimate_task_remaining_manhattan_cost(env, task);
    }

    const int weight_pct = scheduler_task_suffix_weight_pct();
    if (suffix_cost >= std::numeric_limits<int>::max() / 8)
        return suffix_cost;

    if (weight_pct != 100)
    {
        const long long scaled =
            static_cast<long long>(suffix_cost) * static_cast<long long>(weight_pct);
        suffix_cost = static_cast<int>(std::min<long long>(
            scaled / 100,
            std::numeric_limits<int>::max() / 4));
    }

    if (room_portal_adjustment != 0)
    {
        const int next_location_index = std::max(
            0,
            std::min<int>(
                task.idx_next_loc,
                static_cast<int>(task.locations.size()) - 1));
        const int portal_distance =
            room_portal_distance(
                env,
                task.locations[static_cast<std::size_t>(next_location_index)]);
        if (portal_distance >= 0 &&
            portal_distance >= room_portal_min_distance &&
            portal_distance <= room_portal_radius &&
            room_portal_task_component_mode_matches(
                env,
                task,
                next_location_index,
                room_portal_component_mode) &&
            room_portal_task_structure_mode_matches(
                env,
                task.locations[static_cast<std::size_t>(next_location_index)],
                portal_distance,
                room_portal_structure_mode))
        {
            LORR_PROFILE_COUNT("combined.scheduler.room_portal_task_adjusted");
            LORR_PROFILE_ADD(
                "combined.scheduler.room_portal_task_adjustment_sum",
                room_portal_adjustment);
            suffix_cost = std::max(
                0,
                clamp_score(
                    static_cast<long long>(suffix_cost) +
                    static_cast<long long>(room_portal_adjustment)));
        }
    }

    return suffix_cost;
}

std::vector<int> top_k_task_indices_for_agent(
    const CombinedTrackCuda::SchedulerFrontierScores& scores,
    std::size_t agent_index,
    int k)
{
    std::vector<int> task_indices(scores.num_tasks);
    for (std::size_t i = 0; i < scores.num_tasks; ++i)
    {
        task_indices[i] = static_cast<int>(i);
    }

    auto cmp = [&](int lhs, int rhs) {
        int lhs_score = scores.lower_bounds[agent_index * scores.num_tasks + lhs];
        int rhs_score = scores.lower_bounds[agent_index * scores.num_tasks + rhs];
        if (lhs_score != rhs_score)
            return lhs_score < rhs_score;
        return lhs < rhs;
    };

    if (static_cast<std::size_t>(k) < task_indices.size())
    {
        std::partial_sort(task_indices.begin(), task_indices.begin() + k, task_indices.end(), cmp);
        task_indices.resize(k);
    }
    else
    {
        std::sort(task_indices.begin(), task_indices.end(), cmp);
    }

    return task_indices;
}

struct HugeCompletionAgentBins
{
    int bin_size = 32;
    int bin_cols = 0;
    int bin_rows = 0;
    std::vector<std::vector<int>> locations_by_bin;
    std::vector<std::vector<int>> agent_ids_by_bin;
};

HugeCompletionAgentBins build_huge_completion_agent_bins(
    const SharedEnvironment& env,
    const std::vector<int>& free_agent_ids)
{
    HugeCompletionAgentBins bins;
    bins.bin_size = huge_instance_completion_candidate_bin_size(env);
    if (env.cols <= 0 || env.map.empty())
        return bins;

    const int rows =
        static_cast<int>((env.map.size() + env.cols - 1) / env.cols);
    bins.bin_cols = std::max(1, (env.cols + bins.bin_size - 1) / bins.bin_size);
    bins.bin_rows = std::max(1, (rows + bins.bin_size - 1) / bins.bin_size);
    bins.locations_by_bin.resize(
        static_cast<std::size_t>(bins.bin_cols) * bins.bin_rows);
    bins.agent_ids_by_bin.resize(
        static_cast<std::size_t>(bins.bin_cols) * bins.bin_rows);

    for (int agent_id : free_agent_ids)
    {
        if (agent_id < 0 ||
            agent_id >= static_cast<int>(env.curr_states.size()))
        {
            continue;
        }
        const int location = env.curr_states[agent_id].location;
        if (location < 0 || location >= static_cast<int>(env.map.size()))
            continue;
        const int row = location / env.cols;
        const int col = location % env.cols;
        const int bin_row =
            std::min(bins.bin_rows - 1, std::max(0, row / bins.bin_size));
        const int bin_col =
            std::min(bins.bin_cols - 1, std::max(0, col / bins.bin_size));
        const std::size_t bin_index =
            static_cast<std::size_t>(bin_row) * bins.bin_cols + bin_col;
        bins.locations_by_bin[bin_index].push_back(location);
        bins.agent_ids_by_bin[bin_index].push_back(agent_id);
    }

    return bins;
}

int nearest_binned_agent_distance(
    const SharedEnvironment& env,
    const HugeCompletionAgentBins& bins,
    int target)
{
    if (env.cols <= 0 ||
        target < 0 ||
        target >= static_cast<int>(env.map.size()) ||
        bins.bin_cols <= 0 ||
        bins.bin_rows <= 0)
    {
        return std::numeric_limits<int>::max() / 4;
    }

    const int target_row = target / env.cols;
    const int target_col = target % env.cols;
    const int center_bin_row =
        std::min(bins.bin_rows - 1, std::max(0, target_row / bins.bin_size));
    const int center_bin_col =
        std::min(bins.bin_cols - 1, std::max(0, target_col / bins.bin_size));
    const int max_radius = std::max(bins.bin_rows, bins.bin_cols);
    int best = std::numeric_limits<int>::max() / 4;

    for (int radius = 0; radius <= max_radius; ++radius)
    {
        bool scanned_any_bin = false;
        const int row_begin = std::max(0, center_bin_row - radius);
        const int row_end = std::min(bins.bin_rows - 1, center_bin_row + radius);
        const int col_begin = std::max(0, center_bin_col - radius);
        const int col_end = std::min(bins.bin_cols - 1, center_bin_col + radius);

        for (int bin_row = row_begin; bin_row <= row_end; ++bin_row)
        {
            for (int bin_col = col_begin; bin_col <= col_end; ++bin_col)
            {
                if (std::max(std::abs(bin_row - center_bin_row),
                             std::abs(bin_col - center_bin_col)) != radius)
                {
                    continue;
                }
                const std::vector<int>& locations =
                    bins.locations_by_bin[
                        static_cast<std::size_t>(bin_row) * bins.bin_cols +
                        bin_col];
                if (locations.empty())
                    continue;
                scanned_any_bin = true;
                for (int location : locations)
                    best = std::min(best, manhattan_distance(env, location, target));
            }
        }

        if (best < std::numeric_limits<int>::max() / 8 &&
            radius > 0 &&
            (!scanned_any_bin || radius * bins.bin_size > best))
        {
            break;
        }
    }

    return best;
}

int count_binned_agents_within_distance(
    const SharedEnvironment& env,
    const HugeCompletionAgentBins& bins,
    int target,
    int max_distance,
    int count_cap)
{
    if (env.cols <= 0 ||
        target < 0 ||
        target >= static_cast<int>(env.map.size()) ||
        bins.bin_cols <= 0 ||
        bins.bin_rows <= 0 ||
        max_distance < 0 ||
        count_cap <= 0)
    {
        return 0;
    }

    const int target_row = target / env.cols;
    const int target_col = target % env.cols;
    const int center_bin_row =
        std::min(bins.bin_rows - 1, std::max(0, target_row / bins.bin_size));
    const int center_bin_col =
        std::min(bins.bin_cols - 1, std::max(0, target_col / bins.bin_size));
    const int max_radius =
        std::min(
            std::max(bins.bin_rows, bins.bin_cols),
            (max_distance + bins.bin_size - 1) / bins.bin_size + 1);
    int count = 0;

    for (int radius = 0; radius <= max_radius; ++radius)
    {
        const int row_begin = std::max(0, center_bin_row - radius);
        const int row_end = std::min(bins.bin_rows - 1, center_bin_row + radius);
        const int col_begin = std::max(0, center_bin_col - radius);
        const int col_end = std::min(bins.bin_cols - 1, center_bin_col + radius);

        for (int bin_row = row_begin; bin_row <= row_end; ++bin_row)
        {
            for (int bin_col = col_begin; bin_col <= col_end; ++bin_col)
            {
                if (std::max(std::abs(bin_row - center_bin_row),
                             std::abs(bin_col - center_bin_col)) != radius)
                {
                    continue;
                }
                const std::vector<int>& locations =
                    bins.locations_by_bin[
                        static_cast<std::size_t>(bin_row) * bins.bin_cols +
                        bin_col];
                for (int location : locations)
                {
                    if (manhattan_distance(env, location, target) <= max_distance)
                    {
                        count += 1;
                        if (count >= count_cap)
                            return count;
                    }
                }
            }
        }
    }

    return count;
}

int scheduler_candidate_bin_index(
    const SharedEnvironment& env,
    const HugeCompletionAgentBins& bins,
    int location)
{
    if (env.cols <= 0 ||
        location < 0 ||
        location >= static_cast<int>(env.map.size()) ||
        bins.bin_cols <= 0 ||
        bins.bin_rows <= 0)
    {
        return -1;
    }
    const int row = location / env.cols;
    const int col = location % env.cols;
    const int bin_row =
        std::min(bins.bin_rows - 1, std::max(0, row / bins.bin_size));
    const int bin_col =
        std::min(bins.bin_cols - 1, std::max(0, col / bins.bin_size));
    return bin_row * bins.bin_cols + bin_col;
}

std::vector<int> collect_guided_probe_agent_locations(
    const SharedEnvironment& env,
    const HugeCompletionAgentBins& bins,
    const std::vector<int>& target_locations,
    int target_count,
    int max_agents,
    int radius_bins)
{
    std::vector<int> agent_locations;
    if (max_agents <= 0 ||
        target_count <= 0 ||
        bins.bin_cols <= 0 ||
        bins.bin_rows <= 0 ||
        bins.agent_ids_by_bin.empty())
    {
        return agent_locations;
    }

    std::vector<char> seen(
        static_cast<std::size_t>(std::max(0, env.num_of_agents)),
        0);
    auto add_agent = [&](int agent_id) {
        if (agent_id < 0 ||
            agent_id >= env.num_of_agents ||
            agent_id >= static_cast<int>(env.curr_states.size()) ||
            seen[agent_id])
        {
            return;
        }
        seen[agent_id] = 1;
        agent_locations.push_back(env.curr_states[agent_id].location);
    };

    for (int index = 0;
         index < target_count &&
         static_cast<int>(agent_locations.size()) < max_agents;
         ++index)
    {
        const int bin_index =
            scheduler_candidate_bin_index(
                env, bins, target_locations[index]);
        if (bin_index < 0)
            continue;
        const int center_row = bin_index / bins.bin_cols;
        const int center_col = bin_index % bins.bin_cols;
        for (int radius = 0;
             radius <= radius_bins &&
             static_cast<int>(agent_locations.size()) < max_agents;
             ++radius)
        {
            const int row_begin = std::max(0, center_row - radius);
            const int row_end =
                std::min(bins.bin_rows - 1, center_row + radius);
            const int col_begin = std::max(0, center_col - radius);
            const int col_end =
                std::min(bins.bin_cols - 1, center_col + radius);
            for (int row = row_begin;
                 row <= row_end &&
                 static_cast<int>(agent_locations.size()) < max_agents;
                 ++row)
            {
                for (int col = col_begin;
                     col <= col_end &&
                     static_cast<int>(agent_locations.size()) < max_agents;
                     ++col)
                {
                    if (std::max(std::abs(row - center_row),
                                 std::abs(col - center_col)) != radius)
                    {
                        continue;
                    }
                    const std::vector<int>& agent_ids =
                        bins.agent_ids_by_bin[
                            static_cast<std::size_t>(row) * bins.bin_cols +
                            col];
                    for (int agent_id : agent_ids)
                    {
                        add_agent(agent_id);
                        if (static_cast<int>(agent_locations.size()) >=
                            max_agents)
                        {
                            break;
                        }
                    }
                }
            }
        }
    }

    return agent_locations;
}

struct HugeAssignmentRegionStats
{
    int tasks = 0;
    int assigned = 0;
    int binned_hits = 0;
    int fallbacks = 0;
    long long scanned_agents = 0;
    long long full_scan_agents = 0;
};

int nearest_binned_available_agent(
    const SharedEnvironment& env,
    const HugeCompletionAgentBins& bins,
    const std::vector<char>& agent_available,
    int target,
    int max_radius_bins,
    int& best_cost,
    HugeAssignmentRegionStats& stats)
{
    best_cost = std::numeric_limits<int>::max();
    if (env.cols <= 0 ||
        target < 0 ||
        target >= static_cast<int>(env.map.size()) ||
        bins.bin_cols <= 0 ||
        bins.bin_rows <= 0 ||
        bins.agent_ids_by_bin.empty())
    {
        return -1;
    }

    const int target_row = target / env.cols;
    const int target_col = target % env.cols;
    const int center_bin_row =
        std::min(bins.bin_rows - 1, std::max(0, target_row / bins.bin_size));
    const int center_bin_col =
        std::min(bins.bin_cols - 1, std::max(0, target_col / bins.bin_size));
    const int max_radius =
        std::min(max_radius_bins, std::max(bins.bin_rows, bins.bin_cols));

    int best_agent = -1;
    for (int radius = 0; radius <= max_radius; ++radius)
    {
        const int row_begin = std::max(0, center_bin_row - radius);
        const int row_end = std::min(bins.bin_rows - 1, center_bin_row + radius);
        const int col_begin = std::max(0, center_bin_col - radius);
        const int col_end = std::min(bins.bin_cols - 1, center_bin_col + radius);

        for (int bin_row = row_begin; bin_row <= row_end; ++bin_row)
        {
            for (int bin_col = col_begin; bin_col <= col_end; ++bin_col)
            {
                if (std::max(std::abs(bin_row - center_bin_row),
                             std::abs(bin_col - center_bin_col)) != radius)
                {
                    continue;
                }
                const std::size_t bin_index =
                    static_cast<std::size_t>(bin_row) * bins.bin_cols +
                    bin_col;
                const std::vector<int>& agent_ids =
                    bins.agent_ids_by_bin[bin_index];
                for (int agent_id : agent_ids)
                {
                    stats.scanned_agents += 1;
                    if (agent_id < 0 ||
                        agent_id >= static_cast<int>(agent_available.size()) ||
                        !agent_available[agent_id] ||
                        agent_id >= static_cast<int>(env.curr_states.size()))
                    {
                        continue;
                    }
                    const int cost = manhattan_distance(
                        env, env.curr_states[agent_id].location, target);
                    if (cost < best_cost ||
                        (cost == best_cost &&
                         (best_agent < 0 || agent_id < best_agent)))
                    {
                        best_cost = cost;
                        best_agent = agent_id;
                    }
                }
            }
        }

        if (best_agent >= 0 && radius > 0 && radius * bins.bin_size > best_cost)
            break;
    }

    if (best_agent >= 0)
        stats.binned_hits += 1;
    return best_agent;
}

struct HugeCompletionCongestionBins
{
    int bin_size = 32;
    int bin_cols = 0;
    int bin_rows = 0;
    std::vector<int> agent_counts;
    std::vector<int> task_frontier_counts;
};

struct IronCommittedPressureBins
{
    HugeCompletionCongestionBins bins;
    std::vector<int> finish_counts;
    std::vector<int> final_leg_finish_counts;
    int active_tasks = 0;
    int opened_tasks = 0;
    int final_leg_tasks = 0;
};

int huge_completion_bin_index(
    const HugeCompletionCongestionBins& bins,
    int row,
    int col)
{
    if (bins.bin_cols <= 0 || bins.bin_rows <= 0)
        return -1;
    const int bin_row =
        std::min(bins.bin_rows - 1, std::max(0, row / bins.bin_size));
    const int bin_col =
        std::min(bins.bin_cols - 1, std::max(0, col / bins.bin_size));
    return bin_row * bins.bin_cols + bin_col;
}

void huge_completion_count_location(
    const SharedEnvironment& env,
    const HugeCompletionCongestionBins& bins,
    std::vector<int>& counts,
    int location)
{
    if (env.cols <= 0 ||
        location < 0 ||
        location >= static_cast<int>(env.map.size()) ||
        counts.empty())
    {
        return;
    }
    const int index =
        huge_completion_bin_index(bins, location / env.cols, location % env.cols);
    if (index >= 0 && index < static_cast<int>(counts.size()))
        counts[index] += 1;
}

HugeCompletionCongestionBins build_huge_completion_congestion_bins(
    const SharedEnvironment& env,
    int bin_size = 32)
{
    HugeCompletionCongestionBins bins;
    bins.bin_size = std::max(1, bin_size);
    if (env.cols <= 0 || env.map.empty())
        return bins;

    const int rows =
        static_cast<int>((env.map.size() + env.cols - 1) / env.cols);
    bins.bin_cols = std::max(1, (env.cols + bins.bin_size - 1) / bins.bin_size);
    bins.bin_rows = std::max(1, (rows + bins.bin_size - 1) / bins.bin_size);
    const std::size_t bin_count =
        static_cast<std::size_t>(bins.bin_cols) * bins.bin_rows;
    bins.agent_counts.assign(bin_count, 0);
    bins.task_frontier_counts.assign(bin_count, 0);

    for (const State& state : env.curr_states)
        huge_completion_count_location(env, bins, bins.agent_counts, state.location);

    for (int task_id : env.curr_task_schedule)
    {
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;
        huge_completion_count_location(
            env,
            bins,
            bins.task_frontier_counts,
            task_next_location(task_it->second));
    }

    return bins;
}

IronCommittedPressureBins build_iron_committed_pressure_bins(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule,
    int bin_size)
{
    IronCommittedPressureBins pressure;
    pressure.bins.bin_size = std::max(1, bin_size);
    if (env.cols <= 0 || env.map.empty())
        return pressure;

    const int rows =
        static_cast<int>((env.map.size() + env.cols - 1) / env.cols);
    pressure.bins.bin_cols =
        std::max(1, (env.cols + pressure.bins.bin_size - 1) /
                        pressure.bins.bin_size);
    pressure.bins.bin_rows =
        std::max(1, (rows + pressure.bins.bin_size - 1) /
                        pressure.bins.bin_size);
    const std::size_t bin_count =
        static_cast<std::size_t>(pressure.bins.bin_cols) *
        pressure.bins.bin_rows;
    pressure.bins.agent_counts.assign(bin_count, 0);
    pressure.bins.task_frontier_counts.assign(bin_count, 0);
    pressure.finish_counts.assign(bin_count, 0);
    pressure.final_leg_finish_counts.assign(bin_count, 0);

    const int agent_limit = std::min(
        static_cast<int>(proposed_schedule.size()),
        static_cast<int>(env.curr_states.size()));
    for (int agent_id = 0; agent_id < agent_limit; ++agent_id)
    {
        const int task_id = proposed_schedule[agent_id];
        const auto task_it = env.task_pool.find(task_id);
        if (task_id < 0 || task_it == env.task_pool.end())
            continue;

        pressure.active_tasks += 1;
        if (task_it->second.idx_next_loc > 0)
            pressure.opened_tasks += 1;
        const Task& active_task = task_it->second;
        const bool final_leg =
            active_task.idx_next_loc > 0 &&
            active_task.idx_next_loc <
                static_cast<int>(active_task.locations.size()) &&
            active_task.idx_next_loc + 1 >=
                static_cast<int>(active_task.locations.size());
        if (final_leg)
            pressure.final_leg_tasks += 1;
        huge_completion_count_location(
            env,
            pressure.bins,
            pressure.bins.agent_counts,
            env.curr_states[agent_id].location);
        huge_completion_count_location(
            env,
            pressure.bins,
            pressure.bins.task_frontier_counts,
            task_next_location(task_it->second));
        huge_completion_count_location(
            env,
            pressure.bins,
            pressure.finish_counts,
            task_finish_location(task_it->second));
        if (final_leg)
        {
            huge_completion_count_location(
                env,
                pressure.bins,
                pressure.final_leg_finish_counts,
                task_finish_location(task_it->second));
        }
    }

    return pressure;
}

int huge_completion_local_congestion(
    const SharedEnvironment& env,
    const HugeCompletionCongestionBins& bins,
    int location)
{
    if (env.cols <= 0 ||
        location < 0 ||
        location >= static_cast<int>(env.map.size()) ||
        bins.bin_cols <= 0 ||
        bins.bin_rows <= 0)
    {
        return 0;
    }

    const int row = location / env.cols;
    const int col = location % env.cols;
    const int center_row =
        std::min(bins.bin_rows - 1, std::max(0, row / bins.bin_size));
    const int center_col =
        std::min(bins.bin_cols - 1, std::max(0, col / bins.bin_size));

    int congestion = 0;
    for (int dr = -1; dr <= 1; ++dr)
    {
        for (int dc = -1; dc <= 1; ++dc)
        {
            const int bin_row = center_row + dr;
            const int bin_col = center_col + dc;
            if (bin_row < 0 || bin_row >= bins.bin_rows ||
                bin_col < 0 || bin_col >= bins.bin_cols)
            {
                continue;
            }
            const int index = bin_row * bins.bin_cols + bin_col;
            const int center_weight = (dr == 0 && dc == 0) ? 3 : 1;
            congestion +=
                center_weight * bins.agent_counts[index] +
                2 * center_weight * bins.task_frontier_counts[index];
        }
    }
    return congestion;
}

int huge_completion_local_count_from_bins(
    const SharedEnvironment& env,
    const HugeCompletionCongestionBins& bins,
    const std::vector<int>& counts,
    int location)
{
    if (env.cols <= 0 ||
        location < 0 ||
        location >= static_cast<int>(env.map.size()) ||
        bins.bin_cols <= 0 ||
        bins.bin_rows <= 0 ||
        counts.empty())
    {
        return 0;
    }

    const int row = location / env.cols;
    const int col = location % env.cols;
    const int center_row =
        std::min(bins.bin_rows - 1, std::max(0, row / bins.bin_size));
    const int center_col =
        std::min(bins.bin_cols - 1, std::max(0, col / bins.bin_size));

    int total = 0;
    for (int dr = -1; dr <= 1; ++dr)
    {
        for (int dc = -1; dc <= 1; ++dc)
        {
            const int bin_row = center_row + dr;
            const int bin_col = center_col + dc;
            if (bin_row < 0 || bin_row >= bins.bin_rows ||
                bin_col < 0 || bin_col >= bins.bin_cols)
            {
                continue;
            }
            const int index = bin_row * bins.bin_cols + bin_col;
            if (index < 0 || index >= static_cast<int>(counts.size()))
                continue;
            const int center_weight = (dr == 0 && dc == 0) ? 3 : 1;
            total += center_weight * counts[index];
        }
    }
    return total;
}

int huge_completion_local_free_agent_supply(
    const SharedEnvironment& env,
    const HugeCompletionAgentBins& bins,
    int location)
{
    if (env.cols <= 0 ||
        location < 0 ||
        location >= static_cast<int>(env.map.size()) ||
        bins.bin_cols <= 0 ||
        bins.bin_rows <= 0 ||
        bins.locations_by_bin.empty())
    {
        return 0;
    }

    const int row = location / env.cols;
    const int col = location % env.cols;
    const int center_row =
        std::min(bins.bin_rows - 1, std::max(0, row / bins.bin_size));
    const int center_col =
        std::min(bins.bin_cols - 1, std::max(0, col / bins.bin_size));

    int total = 0;
    for (int dr = -1; dr <= 1; ++dr)
    {
        for (int dc = -1; dc <= 1; ++dc)
        {
            const int bin_row = center_row + dr;
            const int bin_col = center_col + dc;
            if (bin_row < 0 || bin_row >= bins.bin_rows ||
                bin_col < 0 || bin_col >= bins.bin_cols)
            {
                continue;
            }
            const int index = bin_row * bins.bin_cols + bin_col;
            if (index < 0 ||
                index >= static_cast<int>(bins.locations_by_bin.size()))
            {
                continue;
            }
            const int center_weight = (dr == 0 && dc == 0) ? 3 : 1;
            total += center_weight *
                     static_cast<int>(bins.locations_by_bin[index].size());
        }
    }
    return total;
}

int huge_completion_max_bin_count(const std::vector<int>& counts)
{
    int max_count = 0;
    for (int count : counts)
        max_count = std::max(max_count, count);
    return max_count;
}

int huge_completion_max_free_agent_bin_count(
    const HugeCompletionAgentBins& bins)
{
    int max_count = 0;
    for (const std::vector<int>& locations : bins.locations_by_bin)
    {
        max_count =
            std::max(max_count, static_cast<int>(locations.size()));
    }
    return max_count;
}

int huge_completion_iron_congestion_adjustment(
    const SharedEnvironment& env,
    const HugeCompletionCongestionBins& congestion_bins,
    const HugeCompletionAgentBins& agent_bins,
    int pickup,
    int finish,
    int pickup_agent_weight,
    int pickup_task_weight,
    int finish_agent_weight,
    int free_agent_credit_weight,
    int escape_credit_weight,
    int divisor,
    int max_adjustment,
    int& pickup_agent_congestion,
    int& pickup_task_congestion,
    int& finish_agent_congestion,
    int& free_agent_supply)
{
    pickup_agent_congestion =
        huge_completion_local_count_from_bins(
            env,
            congestion_bins,
            congestion_bins.agent_counts,
            pickup);
    pickup_task_congestion =
        huge_completion_local_count_from_bins(
            env,
            congestion_bins,
            congestion_bins.task_frontier_counts,
            pickup);
    finish_agent_congestion =
        finish < 0
            ? 0
            : huge_completion_local_count_from_bins(
                  env,
                  congestion_bins,
                  congestion_bins.agent_counts,
                  finish);
    free_agent_supply =
        huge_completion_local_free_agent_supply(env, agent_bins, pickup);

    const int escape_delta =
        std::max(0, pickup_agent_congestion - finish_agent_congestion);
    const long long raw =
        static_cast<long long>(pickup_agent_weight) *
            pickup_agent_congestion +
        static_cast<long long>(pickup_task_weight) *
            pickup_task_congestion +
        static_cast<long long>(finish_agent_weight) *
            finish_agent_congestion -
        static_cast<long long>(free_agent_credit_weight) *
            free_agent_supply -
        static_cast<long long>(escape_credit_weight) * escape_delta;
    if (raw == 0)
        return 0;

    int adjustment = static_cast<int>(raw / std::max(1, divisor));
    if (max_adjustment > 0)
    {
        adjustment =
            std::max(-max_adjustment, std::min(max_adjustment, adjustment));
    }
    return adjustment;
}

int task_finish_location(const Task& task)
{
    if (task.locations.empty())
        return -1;
    return task.locations.back();
}

int city_completion_task_congestion_penalty(
    const SharedEnvironment& env,
    const HugeCompletionCongestionBins& bins,
    const Task& task)
{
    const int pickup = task_next_location(task);
    if (pickup < 0)
        return 0;

    const int finish = task_finish_location(task);
    const int pickup_congestion =
        huge_completion_local_congestion(env, bins, pickup);
    const int finish_congestion =
        finish < 0 ? 0 : huge_completion_local_congestion(env, bins, finish);
    const int weight = city_completion_congestion_penalty_weight(env);
    const int divisor = city_completion_congestion_penalty_divisor(env);
    const int max_penalty = city_completion_congestion_max_penalty(env);
    int penalty = static_cast<int>(
        (static_cast<long long>(weight) *
             (pickup_congestion + (finish_congestion / 2))) /
        divisor);
    if (max_penalty > 0)
        penalty = std::min(penalty, max_penalty);
    return penalty;
}

int task_assignment_congestion_raw(
    const SharedEnvironment& env,
    const HugeCompletionCongestionBins& bins,
    const Task& task)
{
    const int pickup = task_next_location(task);
    if (pickup < 0)
        return 0;

    const int finish = task_finish_location(task);
    const int pickup_congestion =
        huge_completion_local_congestion(env, bins, pickup);
    const int finish_congestion =
        finish < 0 ? 0 : huge_completion_local_congestion(env, bins, finish);
    return pickup_congestion + (finish_congestion / 2);
}

int warehouse_completion_turnover_penalty(
    const SharedEnvironment& env,
    const HugeCompletionCongestionBins& bins,
    const Task& task,
    int weight,
    int pickup_credit_weight,
    int divisor,
    int max_penalty,
    int boundary_row_margin,
    int max_finish_degree)
{
    if (weight <= 0 || divisor <= 0 || max_penalty <= 0)
        return 0;
    const int finish = task_finish_location(task);
    if (finish < 0)
        return 0;
    if (boundary_row_margin > 0 && env.cols > 0 && !env.map.empty())
    {
        const int rows =
            static_cast<int>((env.map.size() + env.cols - 1) / env.cols);
        const int finish_row = finish / env.cols;
        const int margin = std::min(boundary_row_margin, rows / 2);
        if (finish_row < margin || finish_row >= rows - margin)
            return 0;
    }
    if (max_finish_degree >= 0 &&
        traversable_neighbor_degree(env, finish) > max_finish_degree)
    {
        return 0;
    }
    const int finish_congestion =
        huge_completion_local_congestion(env, bins, finish);
    int pickup_congestion = 0;
    if (pickup_credit_weight > 0)
    {
        const int pickup = task_next_location(task);
        pickup_congestion =
            pickup < 0 ? 0 : huge_completion_local_congestion(env, bins, pickup);
    }
    const long long weighted =
        static_cast<long long>(finish_congestion) * weight -
        static_cast<long long>(pickup_congestion) * pickup_credit_weight;
    if (weighted <= 0)
        return 0;
    return static_cast<int>(
        std::min<long long>(max_penalty, weighted / divisor));
}

int bounded_assignment_congestion_penalty(
    int task_congestion,
    int agent_congestion,
    int task_weight,
    int agent_weight,
    int divisor,
    int max_penalty)
{
    if (max_penalty <= 0 || divisor <= 0)
        return 0;
    const long long weighted =
        static_cast<long long>(std::max(0, task_congestion)) * task_weight +
        static_cast<long long>(std::max(0, agent_congestion)) * agent_weight;
    if (weighted <= 0)
        return 0;
    return static_cast<int>(
        std::min<long long>(max_penalty, weighted / divisor));
}

int scheduler_region_limited_candidate_budget(
    const SharedEnvironment& env,
    std::size_t free_agent_count,
    std::size_t free_task_count,
    int assignment_budget)
{
    if (free_task_count == 0)
        return 0;
    const int task_count =
        static_cast<int>(std::min<std::size_t>(
            free_task_count,
            static_cast<std::size_t>(std::numeric_limits<int>::max())));
    int base = static_cast<int>(std::min<std::size_t>(
        free_agent_count,
        static_cast<std::size_t>(std::numeric_limits<int>::max())));
    if (assignment_budget != std::numeric_limits<int>::max())
        base = std::min(base, std::max(0, assignment_budget));
    if (base <= 0)
        base = std::min(
            task_count,
            scheduler_region_limited_candidate_min_tasks(env));

    const long long scaled =
        static_cast<long long>(base) *
        scheduler_region_limited_candidate_task_multiplier(env);
    int budget = static_cast<int>(
        std::min<long long>(scaled, std::numeric_limits<int>::max()));
    budget = std::max(
        budget,
        scheduler_region_limited_candidate_min_tasks(env));
    if (assignment_budget != std::numeric_limits<int>::max())
    {
        budget = std::max(
            budget,
            scheduler_region_limited_candidate_active_cap_min_tasks(env));
    }
    budget = std::min(
        budget,
        scheduler_region_limited_candidate_max_tasks(env));
    return std::min(budget, task_count);
}

void select_scheduler_region_limited_candidates(
    const SharedEnvironment& env,
    const std::vector<int>& free_agent_ids,
    std::vector<int>& free_task_ids,
    int budget,
    bool congestion_aware,
    const HugeCompletionCongestionBins& congestion_bins,
    int congestion_task_weight,
    int congestion_divisor,
    int congestion_max_penalty)
{
    if (budget <= 0 ||
        static_cast<int>(free_task_ids.size()) <= budget ||
        free_agent_ids.empty())
    {
        return;
    }

    LORR_PROFILE_SCOPE(
        "combined.scheduler.region_limited_candidate_extraction");
    const HugeCompletionAgentBins agent_bins =
        build_huge_completion_agent_bins(env, free_agent_ids);
    const int now = env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    const int age_credit_divisor =
        scheduler_region_limited_candidate_age_credit_divisor(env);
    const bool balanced_requested =
        scheduler_region_limited_candidate_balanced_enabled(env);
    const int balanced_start_timestep =
        scheduler_region_limited_candidate_balanced_start_timestep(env);
    const bool balanced_selection =
        balanced_requested && now >= balanced_start_timestep;
    const int balanced_min_per_bin =
        scheduler_region_limited_candidate_balanced_min_per_bin(env);
    const int balanced_reserve_pct =
        scheduler_region_limited_candidate_balanced_reserve_pct(env);

    struct TaskCandidate
    {
        int task_id = -1;
        int bin_index = -1;
        int revealed = std::numeric_limits<int>::max();
        int pickup_cost = std::numeric_limits<int>::max() / 4;
        int remaining_cost = std::numeric_limits<int>::max() / 4;
        int congestion_penalty = 0;
        int score = std::numeric_limits<int>::max() / 4;
    };

    std::vector<TaskCandidate> candidates;
    candidates.reserve(free_task_ids.size());
    long long pickup_cost_sum = 0;
    long long remaining_cost_sum = 0;
    long long congestion_penalty_sum = 0;
    long long score_sum = 0;

    for (int task_id : free_task_ids)
    {
        const auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end())
            continue;
        const int target = task_next_location(task_it->second);
        if (target < 0)
            continue;

        TaskCandidate candidate;
        candidate.task_id = task_id;
        candidate.bin_index =
            scheduler_candidate_bin_index(env, agent_bins, target);
        candidate.revealed = task_it->second.t_revealed;
        candidate.pickup_cost =
            nearest_binned_agent_distance(env, agent_bins, target);
        candidate.remaining_cost =
            estimate_task_remaining_manhattan_cost(env, task_it->second);
        if (congestion_aware)
        {
            candidate.congestion_penalty =
                bounded_assignment_congestion_penalty(
                    task_assignment_congestion_raw(
                        env,
                        congestion_bins,
                        task_it->second),
                    0,
                    congestion_task_weight,
                    0,
                    congestion_divisor,
                    congestion_max_penalty);
        }
        const int task_age =
            candidate.revealed == std::numeric_limits<int>::max()
                ? 0
                : std::max(0, now - candidate.revealed);
        const int age_credit = std::min(256, task_age / age_credit_divisor);
        candidate.score =
            clamp_score(
                static_cast<long long>(candidate.pickup_cost) +
                candidate.remaining_cost +
                candidate.congestion_penalty -
                age_credit);
        pickup_cost_sum += candidate.pickup_cost;
        remaining_cost_sum += candidate.remaining_cost;
        congestion_penalty_sum += candidate.congestion_penalty;
        score_sum += candidate.score;
        candidates.push_back(candidate);
    }

    const int kept = std::min<int>(budget, static_cast<int>(candidates.size()));
    if (kept <= 0)
    {
        free_task_ids.clear();
        return;
    }

    auto cmp = [](const TaskCandidate& lhs, const TaskCandidate& rhs) {
        if (lhs.score != rhs.score)
            return lhs.score < rhs.score;
        if (lhs.revealed != rhs.revealed)
            return lhs.revealed < rhs.revealed;
        if (lhs.pickup_cost != rhs.pickup_cost)
            return lhs.pickup_cost < rhs.pickup_cost;
        if (lhs.remaining_cost != rhs.remaining_cost)
            return lhs.remaining_cost < rhs.remaining_cost;
        if (lhs.congestion_penalty != rhs.congestion_penalty)
            return lhs.congestion_penalty < rhs.congestion_penalty;
        return lhs.task_id < rhs.task_id;
    };
    int active_bins = 0;
    int balance_quota = 0;
    int balanced_reserve_budget = 0;
    int balanced_global_kept = 0;
    int balanced_kept = 0;
    int overflow_kept = 0;
    std::vector<int> selected_task_ids;
    selected_task_ids.reserve(kept);

    if (balanced_selection)
    {
        std::sort(candidates.begin(), candidates.end(), cmp);
        const int bin_count =
            static_cast<int>(agent_bins.locations_by_bin.size());
        std::vector<char> bin_seen(std::max(0, bin_count), 0);
        for (const TaskCandidate& candidate : candidates)
        {
            if (candidate.bin_index < 0 || candidate.bin_index >= bin_count)
                continue;
            if (!bin_seen[candidate.bin_index])
            {
                bin_seen[candidate.bin_index] = 1;
                active_bins += 1;
            }
        }
        if (active_bins > 0)
        {
            balance_quota = std::max(
                balanced_min_per_bin,
                (kept + active_bins - 1) / active_bins);
            balance_quota = std::min(balance_quota, kept);
        }
        balanced_reserve_budget =
            static_cast<int>(
                (static_cast<long long>(kept) * balanced_reserve_pct + 99) /
                100);
        balanced_reserve_budget = std::min(kept, balanced_reserve_budget);
        const int global_budget = kept - balanced_reserve_budget;

        std::vector<int> bin_selected(std::max(0, bin_count), 0);
        std::vector<char> selected(candidates.size(), 0);
        for (std::size_t index = 0;
             index < candidates.size() &&
             static_cast<int>(selected_task_ids.size()) < global_budget;
             ++index)
        {
            selected[index] = 1;
            selected_task_ids.push_back(candidates[index].task_id);
            balanced_global_kept += 1;
            const int bin_index = candidates[index].bin_index;
            if (bin_index >= 0 && bin_index < bin_count)
                bin_selected[bin_index] += 1;
        }

        for (std::size_t index = 0;
             index < candidates.size() && static_cast<int>(selected_task_ids.size()) < kept;
             ++index)
        {
            if (selected[index])
                continue;
            const int bin_index = candidates[index].bin_index;
            if (bin_index >= 0 &&
                bin_index < bin_count &&
                balance_quota > 0 &&
                bin_selected[bin_index] >= balance_quota)
            {
                continue;
            }
            selected[index] = 1;
            selected_task_ids.push_back(candidates[index].task_id);
            balanced_kept += 1;
            if (bin_index >= 0 && bin_index < bin_count)
                bin_selected[bin_index] += 1;
        }

        for (std::size_t index = 0;
             index < candidates.size() && static_cast<int>(selected_task_ids.size()) < kept;
             ++index)
        {
            if (selected[index])
                continue;
            selected[index] = 1;
            selected_task_ids.push_back(candidates[index].task_id);
            overflow_kept += 1;
        }
    }
    else
    {
        std::partial_sort(
            candidates.begin(),
            candidates.begin() + kept,
            candidates.end(),
            cmp);
        for (int index = 0; index < kept; ++index)
            selected_task_ids.push_back(candidates[index].task_id);
    }

    free_task_ids.clear();
    free_task_ids.reserve(selected_task_ids.size());
    for (int task_id : selected_task_ids)
        free_task_ids.push_back(task_id);

    LORR_PROFILE_COUNT(
        "combined.scheduler.region_limited_candidate_extraction_enabled");
    LORR_PROFILE_ADD(
        "combined.scheduler.region_limited_candidate_extraction_tasks",
        static_cast<int>(candidates.size()));
    LORR_PROFILE_ADD(
        "combined.scheduler.region_limited_candidate_extraction_kept",
        static_cast<int>(selected_task_ids.size()));
    if (balanced_requested)
    {
        LORR_PROFILE_ADD(
            "combined.scheduler.region_limited_candidate_extraction_balanced_start_timestep",
            balanced_start_timestep);
        if (!balanced_selection)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.region_limited_candidate_extraction_balanced_deferred");
        }
    }
    if (balanced_selection)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.region_limited_candidate_extraction_balanced_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.region_limited_candidate_extraction_active_bins",
            active_bins);
        LORR_PROFILE_ADD(
            "combined.scheduler.region_limited_candidate_extraction_balance_quota",
            balance_quota);
        LORR_PROFILE_ADD(
            "combined.scheduler.region_limited_candidate_extraction_balance_reserve_pct",
            balanced_reserve_pct);
        LORR_PROFILE_ADD(
            "combined.scheduler.region_limited_candidate_extraction_balance_reserve_budget",
            balanced_reserve_budget);
        LORR_PROFILE_ADD(
            "combined.scheduler.region_limited_candidate_extraction_balanced_global_kept",
            balanced_global_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.region_limited_candidate_extraction_balanced_kept",
            balanced_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.region_limited_candidate_extraction_overflow_kept",
            overflow_kept);
    }
    LORR_PROFILE_ADD(
        "combined.scheduler.region_limited_candidate_extraction_pickup_cost_sum",
        static_cast<int>(std::min<long long>(
            pickup_cost_sum,
            std::numeric_limits<int>::max())));
    LORR_PROFILE_ADD(
        "combined.scheduler.region_limited_candidate_extraction_remaining_cost_sum",
        static_cast<int>(std::min<long long>(
            remaining_cost_sum,
            std::numeric_limits<int>::max())));
    LORR_PROFILE_ADD(
        "combined.scheduler.region_limited_candidate_extraction_score_sum",
        static_cast<int>(std::min<long long>(
            score_sum,
            std::numeric_limits<int>::max())));
    if (congestion_aware)
    {
        LORR_PROFILE_ADD(
            "combined.scheduler.region_limited_candidate_extraction_congestion_penalty_sum",
            static_cast<int>(std::min<long long>(
                congestion_penalty_sum,
                std::numeric_limits<int>::max())));
    }
    if (scheduler_benchmark_diag_enabled())
    {
        const int observed_timestep = scheduler_observed_timestep(env);
        std::cout << "[LORR_REGION_LIMITED_CANDIDATE_SCHEDULER]"
                  << " timestep=" << observed_timestep
                  << " tasks=" << static_cast<int>(candidates.size())
                  << " kept=" << static_cast<int>(selected_task_ids.size())
                  << " budget=" << budget
                  << " congestion_aware=" << (congestion_aware ? 1 : 0)
                  << " balanced=" << (balanced_selection ? 1 : 0)
                  << " active_bins=" << active_bins
                  << " balance_quota=" << balance_quota
                  << " balanced_reserve_pct=" << balanced_reserve_pct
                  << " balanced_reserve_budget=" << balanced_reserve_budget
                  << " balanced_global_kept=" << balanced_global_kept
                  << " balanced_kept=" << balanced_kept
                  << " overflow_kept=" << overflow_kept
                  << " pickup_cost_sum=" << pickup_cost_sum
                  << " remaining_cost_sum=" << remaining_cost_sum
                  << " congestion_penalty_sum=" << congestion_penalty_sum
                  << " score_sum=" << score_sum
                  << std::endl;
    }
}

void select_huge_completion_candidates(
    const SharedEnvironment& env,
    const std::vector<int>& proposed_schedule,
    const std::vector<int>& free_agent_ids,
    std::vector<int>& free_task_ids,
    int budget)
{
    const int now =
        env.system_timestep > 0 ? env.system_timestep : env.curr_timestep;
    update_iron_completion_conversion_samples(env, now);
    if (budget <= 0 ||
        static_cast<int>(free_task_ids.size()) <= budget ||
        free_agent_ids.empty())
    {
        return;
    }

    LORR_PROFILE_SCOPE("combined.scheduler.huge_instance_completion_candidate_selection");
    const bool iron_congestion_task_score_requested =
        huge_instance_iron_congestion_task_score_enabled(env);
    const bool iron_congestion_diagnostics_requested =
        huge_instance_iron_congestion_diagnostics_enabled(env);
    const int iron_congestion_start_timestep =
        huge_instance_iron_congestion_start_timestep(env);
    const int iron_congestion_end_timestep =
        huge_instance_iron_congestion_end_timestep(env);
    const bool iron_congestion_timestep_enabled =
        now >= iron_congestion_start_timestep &&
        (iron_congestion_end_timestep <= 0 ||
         now < iron_congestion_end_timestep);
    const bool iron_congestion_task_score_enabled =
        iron_congestion_task_score_requested && iron_congestion_timestep_enabled;
    const bool structural_diagnostics_requested =
        huge_instance_completion_structural_diagnostics_enabled(env);
    const bool structural_pickup_filter_requested =
        huge_instance_completion_structural_pickup_filter_enabled(env);
    const bool structural_finish_filter_requested =
        huge_instance_completion_structural_finish_filter_enabled(env);
    const int structural_filter_start_timestep =
        huge_instance_completion_structural_filter_start_timestep(env);
    const int structural_filter_end_timestep =
        huge_instance_completion_structural_filter_end_timestep(env);
    const bool structural_filter_timestep_enabled =
        now >= structural_filter_start_timestep &&
        (structural_filter_end_timestep <= 0 ||
         now < structural_filter_end_timestep);
    const bool structural_pickup_filter_enabled =
        structural_pickup_filter_requested && structural_filter_timestep_enabled;
    const bool structural_finish_filter_enabled =
        structural_finish_filter_requested && structural_filter_timestep_enabled;
    const bool structural_requested =
        structural_diagnostics_requested ||
        structural_pickup_filter_requested ||
        structural_finish_filter_requested;
    const bool late_selection_diagnostics_requested =
        huge_instance_completion_late_selection_diagnostics_enabled(env);
    const int late_selection_diagnostics_start_timestep =
        huge_instance_completion_late_selection_diagnostics_start_timestep(env);
    const int late_selection_diagnostics_end_timestep =
        huge_instance_completion_late_selection_diagnostics_end_timestep(env);
    const int late_selection_diagnostics_interval =
        huge_instance_completion_late_selection_diagnostics_interval(env);
    const bool late_selection_diagnostics_due =
        late_selection_diagnostics_requested &&
        now >= late_selection_diagnostics_start_timestep &&
        (late_selection_diagnostics_end_timestep <= 0 ||
         now < late_selection_diagnostics_end_timestep) &&
        now % late_selection_diagnostics_interval == 0;
    const HugeCompletionAgentBins agent_bins =
        build_huge_completion_agent_bins(env, free_agent_ids);
    const bool congestion_aware =
        huge_instance_completion_congestion_aware_enabled(env);
    const int congestion_penalty_weight =
        huge_instance_completion_congestion_penalty_weight(env);
    const bool finish_diversity_enabled =
        huge_instance_completion_finish_diversity_enabled();
    const bool route_direction_reserve_requested =
        iron_completion_route_direction_reserve_requested(env);
    const int route_direction_reserve_start_timestep =
        iron_completion_route_direction_reserve_start_timestep(env);
    const int route_direction_reserve_end_timestep =
        iron_completion_route_direction_reserve_end_timestep(env);
    const int route_direction_reserve_pct =
        iron_completion_route_direction_reserve_pct(env);
    const int route_direction_reserve_max_per_bin =
        iron_completion_route_direction_reserve_max_per_bin(env);
    const int route_direction_reserve_min_remaining =
        iron_completion_route_direction_reserve_min_remaining(env);
    const int assignment_bucket_gate_bucket4_reject_direction_mask =
        iron_completion_assignment_bucket_gate_bucket4_reject_direction_mask(env);
    const bool route_direction_reserve_enabled =
        route_direction_reserve_requested &&
        now >= route_direction_reserve_start_timestep &&
        (route_direction_reserve_end_timestep <= 0 ||
         now < route_direction_reserve_end_timestep) &&
        route_direction_reserve_pct > 0 &&
        !finish_diversity_enabled;
    const HugeCompletionCongestionBins congestion_bins =
        (congestion_aware ||
         finish_diversity_enabled ||
         route_direction_reserve_requested ||
         structural_requested ||
         late_selection_diagnostics_due ||
         iron_congestion_task_score_enabled ||
         iron_congestion_diagnostics_requested)
            ? build_huge_completion_congestion_bins(
                  env,
                  huge_instance_completion_candidate_bin_size(env))
            : HugeCompletionCongestionBins{};
    const int age_credit_divisor = huge_instance_completion_age_credit_divisor();
    const int pickup_cost_weight = huge_instance_completion_pickup_cost_weight();
    const int remaining_cost_weight =
        huge_instance_completion_remaining_cost_weight();
    const bool iron_weighted_score_enabled =
        iron_completion_weighted_score_enabled(env);
    const bool pairing_credit_enabled =
        huge_instance_completion_pairing_credit_enabled();
    const int pairing_credit_slack =
        huge_instance_completion_pairing_credit_slack();
    const int pairing_credit_max_agents =
        huge_instance_completion_pairing_credit_max_agents();
    const int pairing_credit_weight =
        huge_instance_completion_pairing_credit_weight();
    const bool bucket4_raw_score_requested =
        iron_completion_bucket4_raw_score_requested(env);
    const int bucket4_raw_score_start_timestep =
        iron_completion_bucket4_raw_score_start_timestep(env);
    const int bucket4_raw_score_end_timestep =
        iron_completion_bucket4_raw_score_end_timestep(env);
    const int bucket4_raw_score_max_total_cost =
        iron_completion_bucket4_raw_score_max_total_cost(env);
    const int bucket4_raw_score_max_remaining_cost =
        iron_completion_bucket4_raw_score_max_remaining_cost(env);
    const int bucket4_raw_score_weight =
        iron_completion_bucket4_raw_score_weight(env);
    const int bucket4_raw_score_divisor =
        iron_completion_bucket4_raw_score_divisor(env);
    const int bucket4_raw_score_max_penalty =
        iron_completion_bucket4_raw_score_max_penalty(env);
    const bool bucket4_raw_score_enabled =
        bucket4_raw_score_requested &&
        now >= bucket4_raw_score_start_timestep &&
        (bucket4_raw_score_end_timestep <= 0 ||
         now < bucket4_raw_score_end_timestep) &&
        bucket4_raw_score_weight > 0 &&
        bucket4_raw_score_max_penalty > 0;
    int bucket4_raw_score_candidates = 0;
    long long bucket4_raw_score_penalty_sum = 0;

    struct TaskCandidate
    {
        int task_id = -1;
        int pickup_target = -1;
        int revealed = std::numeric_limits<int>::max();
        int pickup_cost = std::numeric_limits<int>::max() / 4;
        int remaining_cost = std::numeric_limits<int>::max() / 4;
        int total_cost = std::numeric_limits<int>::max() / 4;
        int finish_target = -1;
        int pickup_bin = -1;
        int finish_bin = -1;
        int route_direction_bin = -1;
        int conversion_total_bucket = 0;
        int conversion_remaining_bucket = 0;
        int congestion_penalty = 0;
        int pairing_agent_count = 0;
        int pairing_credit = 0;
        int pickup_density_penalty = 0;
        int structural_pickup_penalty = 0;
        int structural_finish_penalty = 0;
        int late_old_long_penalty = 0;
        int active_set_turnover_penalty = 0;
        int finishability_penalty = 0;
        int committed_pressure_penalty = 0;
        int committed_pickup_pressure = 0;
        int committed_finish_pressure = 0;
        int committed_agent_pressure = 0;
        int final_leg_finish_pressure = 0;
        int final_leg_finish_pressure_penalty = 0;
        int bucket4_raw_penalty = 0;
        int executable_pickup_adjustment = 0;
        int iron_pickup_agent_congestion = 0;
        int iron_pickup_task_congestion = 0;
        int iron_finish_agent_congestion = 0;
        int iron_free_agent_supply = 0;
        int iron_congestion_adjustment = 0;
        int age_credit = 0;
        int late_age_credit = 0;
        int selection_score = std::numeric_limits<int>::max() / 4;
        bool guided_rejected = false;
    };

    std::vector<TaskCandidate> candidates;
    candidates.reserve(free_task_ids.size());
    long long pickup_cost_sum = 0;
    long long remaining_cost_sum = 0;
    long long congestion_penalty_sum = 0;
    long long pairing_agent_count_sum = 0;
    long long pairing_credit_sum = 0;
    long long pickup_density_penalty_sum = 0;
    long long structural_pickup_penalty_sum = 0;
    long long structural_finish_penalty_sum = 0;
    int structural_pickup_penalty_candidates = 0;
    int structural_finish_penalty_candidates = 0;
    long long late_old_long_penalty_sum = 0;
    int late_old_long_penalty_candidates = 0;
    long long active_set_turnover_penalty_sum = 0;
    int active_set_turnover_penalty_candidates = 0;
    long long finishability_penalty_sum = 0;
    int finishability_penalty_candidates = 0;
    long long committed_pressure_penalty_sum = 0;
    int committed_pressure_penalty_candidates = 0;
    long long committed_pickup_pressure_sum = 0;
    long long committed_finish_pressure_sum = 0;
    long long committed_agent_pressure_sum = 0;
    long long final_leg_finish_pressure_sum = 0;
    long long final_leg_finish_pressure_penalty_sum = 0;
    int final_leg_finish_pressure_penalty_candidates = 0;
    long long executable_pickup_adjustment_sum = 0;
    long long iron_pickup_agent_congestion_sum = 0;
    long long iron_pickup_task_congestion_sum = 0;
    long long iron_finish_agent_congestion_sum = 0;
    long long iron_free_agent_supply_sum = 0;
    long long iron_congestion_adjustment_sum = 0;
    long long late_age_credit_sum = 0;
    int late_age_credit_tasks = 0;
    long long selection_score_sum = 0;
    std::uint64_t late_candidate_input_fingerprint = 0xcbf29ce484222325ULL;
    const bool late_age_credit_requested =
        huge_instance_completion_late_age_credit_enabled(env);
    const int late_age_credit_start_timestep =
        huge_instance_completion_late_age_credit_start_timestep(env);
    const int late_age_credit_end_timestep =
        huge_instance_completion_late_age_credit_end_timestep(env);
    const int late_age_credit_divisor =
        huge_instance_completion_late_age_credit_divisor(env);
    const int late_age_credit_max =
        huge_instance_completion_late_age_credit_max(env);
    const bool late_age_credit_enabled =
        late_age_credit_requested &&
        now >= late_age_credit_start_timestep &&
        (late_age_credit_end_timestep <= 0 ||
         now < late_age_credit_end_timestep) &&
        late_age_credit_max > 0;
    const bool late_old_long_penalty_requested =
        huge_instance_completion_late_old_long_penalty_enabled(env);
    const int late_old_long_penalty_start_timestep =
        huge_instance_completion_late_old_long_penalty_start_timestep(env);
    const int late_old_long_penalty_end_timestep =
        huge_instance_completion_late_old_long_penalty_end_timestep(env);
    const int late_old_long_penalty_min_age =
        huge_instance_completion_late_old_long_penalty_min_age(env);
    const int late_old_long_penalty_min_remaining =
        huge_instance_completion_late_old_long_penalty_min_remaining(env);
    const int late_old_long_penalty_weight =
        huge_instance_completion_late_old_long_penalty_weight(env);
    const int late_old_long_penalty_max =
        huge_instance_completion_late_old_long_penalty_max(env);
    const bool late_old_long_penalty_enabled =
        late_old_long_penalty_requested &&
        now >= late_old_long_penalty_start_timestep &&
        (late_old_long_penalty_end_timestep <= 0 ||
         now < late_old_long_penalty_end_timestep) &&
        late_old_long_penalty_weight > 0 &&
        late_old_long_penalty_max > 0;
    const bool active_set_turnover_requested =
        iron_completion_active_set_turnover_score_enabled(env);
    const int active_set_turnover_start_timestep =
        iron_completion_active_set_turnover_score_start_timestep(env);
    const int active_set_turnover_end_timestep =
        iron_completion_active_set_turnover_score_end_timestep(env);
    const int active_set_turnover_min_active =
        iron_completion_active_set_turnover_score_min_active(env);
    const int active_set_turnover_min_final_leg_pct =
        iron_completion_active_set_turnover_score_min_final_leg_pct(env);
    const int active_set_turnover_min_remaining =
        iron_completion_active_set_turnover_score_min_remaining(env);
    const int active_set_turnover_weight =
        iron_completion_active_set_turnover_score_weight(env);
    const int active_set_turnover_divisor =
        iron_completion_active_set_turnover_score_divisor(env);
    const int active_set_turnover_max_penalty =
        iron_completion_active_set_turnover_score_max_penalty(env);
    int active_set_turnover_active_assignments = 0;
    int active_set_turnover_final_leg = 0;
    int active_set_turnover_long_final_leg = 0;
    if (active_set_turnover_requested)
    {
        const int agent_limit =
            std::min(
                static_cast<int>(proposed_schedule.size()),
                static_cast<int>(env.curr_states.size()));
        for (int agent_id = 0; agent_id < agent_limit; ++agent_id)
        {
            const int active_task_id = proposed_schedule[agent_id];
            const auto task_it = env.task_pool.find(active_task_id);
            if (active_task_id < 0 || task_it == env.task_pool.end())
                continue;
            active_set_turnover_active_assignments += 1;
            const Task& active_task = task_it->second;
            const bool final_leg =
                active_task.idx_next_loc > 0 &&
                active_task.idx_next_loc <
                    static_cast<int>(active_task.locations.size()) &&
                active_task.idx_next_loc + 1 >=
                    static_cast<int>(active_task.locations.size());
            if (!final_leg)
                continue;
            active_set_turnover_final_leg += 1;
            const int target = active_task.locations[active_task.idx_next_loc];
            const int distance =
                manhattan_distance(
                    env,
                    env.curr_states[agent_id].location,
                    target);
            if (distance >= active_set_turnover_min_remaining)
                active_set_turnover_long_final_leg += 1;
        }
    }
    const bool active_set_turnover_pressure =
        active_set_turnover_active_assignments >=
            active_set_turnover_min_active &&
        active_set_turnover_active_assignments > 0 &&
        active_set_turnover_final_leg * 100 >=
            active_set_turnover_active_assignments *
                active_set_turnover_min_final_leg_pct;
    const bool active_set_turnover_enabled =
        active_set_turnover_requested &&
        now >= active_set_turnover_start_timestep &&
        (active_set_turnover_end_timestep <= 0 ||
         now < active_set_turnover_end_timestep) &&
        active_set_turnover_weight > 0 &&
        active_set_turnover_max_penalty > 0 &&
        active_set_turnover_pressure;
    const bool executable_pickup_score_requested =
        iron_completion_executable_pickup_score_enabled(env);
    const int executable_pickup_score_start =
        executable_pickup_score_requested
            ? iron_completion_executable_pickup_score_start_timestep(env)
            : 0;
    const int executable_pickup_score_end =
        executable_pickup_score_requested
            ? iron_completion_executable_pickup_score_end_timestep(env)
            : 0;
    const bool executable_pickup_score_enabled =
        executable_pickup_score_requested &&
        now >= executable_pickup_score_start &&
        (executable_pickup_score_end <= 0 ||
         now < executable_pickup_score_end);
    const int executable_pickup_blocked_penalty =
        executable_pickup_score_enabled
            ? iron_assignment_executable_slot_gate_blocked_penalty(env)
            : 0;
    const int executable_pickup_turn_penalty =
        executable_pickup_score_enabled
            ? iron_assignment_executable_slot_gate_turn_penalty(env)
            : 0;
    const int executable_pickup_uturn_penalty =
        executable_pickup_score_enabled
            ? iron_assignment_executable_slot_gate_uturn_penalty(env)
            : 0;
    const int executable_pickup_no_progress_penalty =
        executable_pickup_score_enabled
            ? iron_assignment_executable_slot_gate_no_progress_penalty(env)
            : 0;
    const int executable_pickup_forward_credit =
        executable_pickup_score_enabled
            ? iron_assignment_executable_slot_gate_forward_credit(env)
            : 0;
    std::vector<char> executable_pickup_agent_available;
    std::unordered_set<int> executable_pickup_occupied_locations;
    if (executable_pickup_score_enabled)
    {
        executable_pickup_agent_available.assign(env.num_of_agents, 0);
        for (int agent_id : free_agent_ids)
        {
            if (agent_id >= 0 && agent_id < env.num_of_agents)
                executable_pickup_agent_available[agent_id] = 1;
        }
        executable_pickup_occupied_locations.reserve(
            env.curr_states.size() * 2 + 1);
        for (const State& state : env.curr_states)
            executable_pickup_occupied_locations.insert(state.location);
    }
    IronAssignmentExecutableSlotStats executable_pickup_stats;
    HugeAssignmentRegionStats executable_pickup_region_stats;
    const bool finishability_penalty_requested =
        huge_instance_completion_finishability_penalty_enabled(env);
    const int finishability_penalty_start_timestep =
        huge_instance_completion_finishability_penalty_start_timestep(env);
    const int finishability_penalty_end_timestep =
        huge_instance_completion_finishability_penalty_end_timestep(env);
    const int finishability_penalty_slack =
        huge_instance_completion_finishability_penalty_slack(env);
    const int finishability_penalty_divisor =
        huge_instance_completion_finishability_penalty_divisor(env);
    const int finishability_penalty_weight =
        huge_instance_completion_finishability_penalty_weight(env);
    const int finishability_penalty_max =
        huge_instance_completion_finishability_penalty_max(env);
    const int finishability_simulation_time_limit =
        finishability_penalty_requested
            ? shared_env_simulation_time_limit_or_zero(env)
            : 0;
    const bool finishability_penalty_enabled =
        finishability_penalty_requested &&
        finishability_simulation_time_limit > 0 &&
        now >= finishability_penalty_start_timestep &&
        (finishability_penalty_end_timestep <= 0 ||
         now < finishability_penalty_end_timestep) &&
        finishability_penalty_weight > 0 &&
        finishability_penalty_max > 0;
    const bool committed_pressure_requested =
        huge_instance_completion_committed_pressure_enabled(env);
    const int committed_pressure_start_timestep =
        huge_instance_completion_committed_pressure_start_timestep(env);
    const int committed_pressure_end_timestep =
        huge_instance_completion_committed_pressure_end_timestep(env);
    const int committed_pressure_bin_size =
        huge_instance_completion_committed_pressure_bin_size(env);
    const int committed_pressure_pickup_weight =
        huge_instance_completion_committed_pressure_pickup_weight(env);
    const int committed_pressure_finish_weight =
        huge_instance_completion_committed_pressure_finish_weight(env);
    const int committed_pressure_agent_weight =
        huge_instance_completion_committed_pressure_agent_weight(env);
    const int committed_pressure_divisor =
        huge_instance_completion_committed_pressure_divisor(env);
    const int committed_pressure_max_penalty =
        huge_instance_completion_committed_pressure_max_penalty(env);
    const bool committed_pressure_enabled =
        committed_pressure_requested &&
        now >= committed_pressure_start_timestep &&
        (committed_pressure_end_timestep <= 0 ||
         now < committed_pressure_end_timestep) &&
        committed_pressure_max_penalty > 0 &&
        (committed_pressure_pickup_weight > 0 ||
         committed_pressure_finish_weight > 0 ||
         committed_pressure_agent_weight > 0);
    const bool final_leg_finish_pressure_requested =
        iron_completion_final_leg_finish_pressure_enabled(env);
    const int final_leg_finish_pressure_start_timestep =
        final_leg_finish_pressure_requested
            ? iron_completion_final_leg_finish_pressure_start_timestep(env)
            : 0;
    const int final_leg_finish_pressure_end_timestep =
        final_leg_finish_pressure_requested
            ? iron_completion_final_leg_finish_pressure_end_timestep(env)
            : 0;
    const int final_leg_finish_pressure_min_active =
        final_leg_finish_pressure_requested
            ? iron_completion_final_leg_finish_pressure_min_active(env)
            : 0;
    const int final_leg_finish_pressure_min_remaining =
        final_leg_finish_pressure_requested
            ? iron_completion_final_leg_finish_pressure_min_remaining(env)
            : 0;
    const int final_leg_finish_pressure_weight =
        final_leg_finish_pressure_requested
            ? iron_completion_final_leg_finish_pressure_weight(env)
            : 0;
    const int final_leg_finish_pressure_divisor =
        final_leg_finish_pressure_requested
            ? iron_completion_final_leg_finish_pressure_divisor(env)
            : 1;
    const int final_leg_finish_pressure_max_penalty =
        final_leg_finish_pressure_requested
            ? iron_completion_final_leg_finish_pressure_max_penalty(env)
            : 0;
    const IronCommittedPressureBins committed_pressure_bins =
        (committed_pressure_requested || final_leg_finish_pressure_requested)
            ? build_iron_committed_pressure_bins(
                  env,
                  proposed_schedule,
                  committed_pressure_bin_size)
            : IronCommittedPressureBins{};
    const bool final_leg_finish_pressure_enabled =
        final_leg_finish_pressure_requested &&
        now >= final_leg_finish_pressure_start_timestep &&
        (final_leg_finish_pressure_end_timestep <= 0 ||
         now < final_leg_finish_pressure_end_timestep) &&
        committed_pressure_bins.final_leg_tasks >=
            final_leg_finish_pressure_min_active &&
        final_leg_finish_pressure_weight > 0 &&
        final_leg_finish_pressure_max_penalty > 0;
    const int pickup_density_penalty_weight =
        huge_instance_completion_pickup_density_penalty_weight(env);
    const int pickup_density_credit_weight =
        huge_instance_completion_pickup_density_credit_weight(env);
    const int pickup_density_penalty_free_count =
        huge_instance_completion_pickup_density_penalty_free_count(env);
    const int pickup_density_start_timestep =
        huge_instance_completion_pickup_density_start_timestep(env);
    const int pickup_density_end_timestep =
        huge_instance_completion_pickup_density_end_timestep(env);
    const bool pickup_density_timestep_enabled =
        now >= pickup_density_start_timestep &&
        (pickup_density_end_timestep <= 0 ||
         now < pickup_density_end_timestep);
    const bool pickup_density_penalty_enabled =
        pickup_density_timestep_enabled &&
        (pickup_density_penalty_weight > 0 ||
         pickup_density_credit_weight > 0);
    const int iron_pickup_agent_weight =
        huge_instance_iron_congestion_pickup_agent_weight(env);
    const int iron_pickup_task_weight =
        huge_instance_iron_congestion_pickup_task_weight(env);
    const int iron_finish_agent_weight =
        huge_instance_iron_congestion_finish_agent_weight(env);
    const int iron_free_agent_credit_weight =
        huge_instance_iron_congestion_free_agent_credit_weight(env);
    const int iron_escape_credit_weight =
        huge_instance_iron_congestion_escape_credit_weight(env);
    const int iron_congestion_divisor =
        huge_instance_iron_congestion_divisor(env);
    const int iron_congestion_max_adjustment =
        huge_instance_iron_congestion_max_adjustment(env);
    const int structural_streak_threshold =
        huge_instance_completion_structural_filter_streak_threshold(env);
    const int structural_hot_min_selected =
        huge_instance_completion_structural_hot_min_selected(env);
    const int structural_hot_min_pct =
        huge_instance_completion_structural_hot_min_pct(env);
    const int structural_pickup_penalty_weight =
        huge_instance_completion_structural_pickup_penalty_weight(env);
    const int structural_finish_penalty_weight =
        huge_instance_completion_structural_finish_penalty_weight(env);
    const int structural_max_penalty =
        huge_instance_completion_structural_max_penalty(env);
    const IronCompletionStructuralState structural_state_snapshot =
        structural_requested
            ? iron_completion_structural_state[&env]
            : IronCompletionStructuralState{};
    std::vector<int> pickup_bin_counts(
        std::max(0, agent_bins.bin_rows * agent_bins.bin_cols),
        0);
    for (int task_id : free_task_ids)
    {
        const auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end())
            continue;

        const int target = task_next_location(task_it->second);
        if (target < 0)
            continue;

        TaskCandidate candidate;
        candidate.task_id = task_id;
        candidate.pickup_target = target;
        candidate.revealed = task_it->second.t_revealed;
        candidate.pickup_cost =
            nearest_binned_agent_distance(env, agent_bins, target);
        candidate.remaining_cost =
            estimate_task_remaining_manhattan_cost(env, task_it->second);
        candidate.total_cost =
            clamp_cost_sum(candidate.pickup_cost, candidate.remaining_cost);
        candidate.conversion_total_bucket =
            iron_completion_conversion_cost_bucket(candidate.total_cost);
        candidate.conversion_remaining_bucket =
            iron_completion_conversion_cost_bucket(candidate.remaining_cost);
        if (pickup_density_penalty_enabled ||
            structural_requested ||
            late_selection_diagnostics_due)
        {
            candidate.pickup_bin =
                scheduler_candidate_bin_index(env, agent_bins, target);
            if (pickup_density_penalty_enabled &&
                candidate.pickup_bin >= 0 &&
                candidate.pickup_bin < static_cast<int>(pickup_bin_counts.size()))
            {
                pickup_bin_counts[candidate.pickup_bin] += 1;
            }
        }
        const int finish_target =
            task_it->second.locations.empty()
                ? target
                : task_it->second.locations.back();
        candidate.finish_target = finish_target;
        if (route_direction_reserve_requested ||
            assignment_bucket_gate_bucket4_reject_direction_mask != 0)
        {
            candidate.route_direction_bin =
                iron_completion_route_direction_bin(
                    env,
                    target,
                    finish_target);
        }
        if ((finish_diversity_enabled ||
             route_direction_reserve_requested ||
             structural_requested ||
             late_selection_diagnostics_due) &&
            finish_target >= 0 &&
            env.cols > 0)
        {
            candidate.finish_bin =
                huge_completion_bin_index(
                    congestion_bins,
                    finish_target / env.cols,
                    finish_target % env.cols);
        }
        if (congestion_aware && congestion_penalty_weight > 0)
        {
            const int pickup_congestion =
                huge_completion_local_congestion(env, congestion_bins, target);
            const int finish_congestion =
                huge_completion_local_congestion(env, congestion_bins, finish_target);
            candidate.congestion_penalty =
                congestion_penalty_weight *
                (pickup_congestion + (finish_congestion / 2));
        }
        if (iron_congestion_task_score_enabled)
        {
            candidate.iron_congestion_adjustment =
                huge_completion_iron_congestion_adjustment(
                    env,
                    congestion_bins,
                    agent_bins,
                    target,
                    finish_target,
                    iron_pickup_agent_weight,
                    iron_pickup_task_weight,
                    iron_finish_agent_weight,
                    iron_free_agent_credit_weight,
                    iron_escape_credit_weight,
                    iron_congestion_divisor,
                    iron_congestion_max_adjustment,
                    candidate.iron_pickup_agent_congestion,
                    candidate.iron_pickup_task_congestion,
                    candidate.iron_finish_agent_congestion,
                    candidate.iron_free_agent_supply);
        }
        if (pairing_credit_enabled && pairing_credit_weight > 0)
        {
            if (candidate.pickup_cost < std::numeric_limits<int>::max() / 8)
            {
                candidate.pairing_agent_count =
                    count_binned_agents_within_distance(
                        env,
                        agent_bins,
                        target,
                        candidate.pickup_cost + pairing_credit_slack,
                        pairing_credit_max_agents);
                candidate.pairing_credit =
                    pairing_credit_weight * candidate.pairing_agent_count;
            }
        }
        if (structural_pickup_filter_enabled &&
            structural_pickup_penalty_weight > 0 &&
            structural_state_snapshot.pickup_hot_bin >= 0 &&
            structural_state_snapshot.pickup_hot_streak >=
                structural_streak_threshold &&
            candidate.pickup_bin == structural_state_snapshot.pickup_hot_bin)
        {
            candidate.structural_pickup_penalty =
                std::min(
                    structural_max_penalty,
                    structural_pickup_penalty_weight *
                        structural_state_snapshot.pickup_hot_streak);
        }
        if (structural_finish_filter_enabled &&
            structural_finish_penalty_weight > 0 &&
            structural_state_snapshot.finish_hot_bin >= 0 &&
            structural_state_snapshot.finish_hot_streak >=
                structural_streak_threshold &&
            candidate.finish_bin == structural_state_snapshot.finish_hot_bin)
        {
            candidate.structural_finish_penalty =
                std::min(
                    structural_max_penalty,
                    structural_finish_penalty_weight *
                        structural_state_snapshot.finish_hot_streak);
        }
        const int task_age =
            candidate.revealed == std::numeric_limits<int>::max()
                ? 0
                : std::max(0, now - candidate.revealed);
        candidate.age_credit =
            std::min(256, task_age / age_credit_divisor);
        if (late_age_credit_enabled)
        {
            candidate.late_age_credit =
                std::min(late_age_credit_max, task_age / late_age_credit_divisor);
            if (candidate.late_age_credit > 0)
            {
                late_age_credit_tasks += 1;
                late_age_credit_sum += candidate.late_age_credit;
            }
        }
        if (late_old_long_penalty_enabled &&
            task_age >= late_old_long_penalty_min_age &&
            candidate.remaining_cost >= late_old_long_penalty_min_remaining)
        {
            const int age_steps =
                std::max(1, (task_age - late_old_long_penalty_min_age) / 500 + 1);
            const int remaining_steps =
                std::max(
                    1,
                    (candidate.remaining_cost -
                     late_old_long_penalty_min_remaining) /
                            256 +
                        1);
            candidate.late_old_long_penalty =
                std::min(
                    late_old_long_penalty_max,
                    late_old_long_penalty_weight *
                        std::min(age_steps, remaining_steps));
            late_old_long_penalty_candidates += 1;
            late_old_long_penalty_sum += candidate.late_old_long_penalty;
        }
        if (active_set_turnover_enabled &&
            candidate.remaining_cost >= active_set_turnover_min_remaining)
        {
            const int over =
                candidate.remaining_cost - active_set_turnover_min_remaining;
            candidate.active_set_turnover_penalty =
                std::min(
                    active_set_turnover_max_penalty,
                    active_set_turnover_weight *
                        ((over + active_set_turnover_divisor - 1) /
                         active_set_turnover_divisor));
            if (candidate.active_set_turnover_penalty > 0)
            {
                active_set_turnover_penalty_candidates += 1;
            }
        }
        if (executable_pickup_score_enabled)
        {
            int executable_pickup_cost = std::numeric_limits<int>::max();
            const int executable_pickup_agent =
                nearest_binned_available_agent(
                    env,
                    agent_bins,
                    executable_pickup_agent_available,
                    target,
                    std::max(agent_bins.bin_rows, agent_bins.bin_cols),
                    executable_pickup_cost,
                    executable_pickup_region_stats);
            if (executable_pickup_agent >= 0 &&
                executable_pickup_cost < std::numeric_limits<int>::max() / 8)
            {
                candidate.executable_pickup_adjustment =
                    iron_assignment_executable_slot_adjustment(
                        env,
                        executable_pickup_occupied_locations,
                        executable_pickup_agent,
                        target,
                        executable_pickup_blocked_penalty,
                        executable_pickup_turn_penalty,
                        executable_pickup_uturn_penalty,
                        executable_pickup_no_progress_penalty,
                        executable_pickup_forward_credit,
                        executable_pickup_stats);
            }
        }
        if (finishability_penalty_enabled &&
            candidate.total_cost < std::numeric_limits<int>::max() / 8)
        {
            const int remaining_time =
                std::max(0, finishability_simulation_time_limit - now);
            const int allowed_cost = remaining_time + finishability_penalty_slack;
            if (candidate.total_cost > allowed_cost)
            {
                const int overrun = candidate.total_cost - allowed_cost;
                candidate.finishability_penalty =
                    std::min(
                        finishability_penalty_max,
                        finishability_penalty_weight *
                            ((overrun + finishability_penalty_divisor - 1) /
                             finishability_penalty_divisor));
                finishability_penalty_candidates += 1;
                finishability_penalty_sum += candidate.finishability_penalty;
            }
        }
        if (committed_pressure_requested)
        {
            candidate.committed_pickup_pressure =
                huge_completion_local_count_from_bins(
                    env,
                    committed_pressure_bins.bins,
                    committed_pressure_bins.bins.task_frontier_counts,
                    target);
            candidate.committed_finish_pressure =
                finish_target < 0
                    ? 0
                    : huge_completion_local_count_from_bins(
                          env,
                          committed_pressure_bins.bins,
                          committed_pressure_bins.finish_counts,
                          finish_target);
            candidate.committed_agent_pressure =
                huge_completion_local_count_from_bins(
                    env,
                    committed_pressure_bins.bins,
                    committed_pressure_bins.bins.agent_counts,
                    target);
            committed_pickup_pressure_sum +=
                candidate.committed_pickup_pressure;
            committed_finish_pressure_sum +=
                candidate.committed_finish_pressure;
            committed_agent_pressure_sum +=
                candidate.committed_agent_pressure;
            if (committed_pressure_enabled)
            {
                const long long raw_pressure =
                    static_cast<long long>(committed_pressure_pickup_weight) *
                        candidate.committed_pickup_pressure +
                    static_cast<long long>(committed_pressure_finish_weight) *
                        candidate.committed_finish_pressure +
                    static_cast<long long>(committed_pressure_agent_weight) *
                        candidate.committed_agent_pressure;
                if (raw_pressure > 0)
                {
                    candidate.committed_pressure_penalty =
                        static_cast<int>(
                            std::min<long long>(
                                committed_pressure_max_penalty,
                                raw_pressure /
                                    std::max(1, committed_pressure_divisor)));
                    if (candidate.committed_pressure_penalty > 0)
                    {
                        committed_pressure_penalty_candidates += 1;
                        committed_pressure_penalty_sum +=
                            candidate.committed_pressure_penalty;
                    }
                }
            }
        }
        if (final_leg_finish_pressure_requested)
        {
            candidate.final_leg_finish_pressure =
                finish_target < 0
                    ? 0
                    : huge_completion_local_count_from_bins(
                          env,
                          committed_pressure_bins.bins,
                          committed_pressure_bins.final_leg_finish_counts,
                          finish_target);
            final_leg_finish_pressure_sum +=
                candidate.final_leg_finish_pressure;
            if (final_leg_finish_pressure_enabled &&
                candidate.remaining_cost >=
                    final_leg_finish_pressure_min_remaining)
            {
                const long long raw_pressure =
                    static_cast<long long>(final_leg_finish_pressure_weight) *
                    candidate.final_leg_finish_pressure;
                if (raw_pressure > 0)
                {
                    candidate.final_leg_finish_pressure_penalty =
                        static_cast<int>(
                            std::min<long long>(
                                final_leg_finish_pressure_max_penalty,
                                raw_pressure /
                                    std::max(
                                        1,
                                        final_leg_finish_pressure_divisor)));
                    if (candidate.final_leg_finish_pressure_penalty > 0)
                    {
                        final_leg_finish_pressure_penalty_candidates += 1;
                        final_leg_finish_pressure_penalty_sum +=
                            candidate.final_leg_finish_pressure_penalty;
                    }
                }
            }
        }
        if (bucket4_raw_score_enabled)
        {
            int over = 0;
            if (candidate.conversion_total_bucket == 4 &&
                candidate.total_cost > bucket4_raw_score_max_total_cost)
            {
                over = std::max(
                    over,
                    candidate.total_cost - bucket4_raw_score_max_total_cost);
            }
            if (candidate.conversion_remaining_bucket == 4 &&
                candidate.remaining_cost >
                    bucket4_raw_score_max_remaining_cost)
            {
                over = std::max(
                    over,
                    candidate.remaining_cost -
                        bucket4_raw_score_max_remaining_cost);
            }
            if (over > 0)
            {
                candidate.bucket4_raw_penalty =
                    std::min(
                        bucket4_raw_score_max_penalty,
                        bucket4_raw_score_weight *
                            ((over + bucket4_raw_score_divisor - 1) /
                             bucket4_raw_score_divisor));
                if (candidate.bucket4_raw_penalty > 0)
                {
                    bucket4_raw_score_candidates += 1;
                    bucket4_raw_score_penalty_sum +=
                        candidate.bucket4_raw_penalty;
                }
            }
        }
        candidate.selection_score =
            clamp_score(
                static_cast<long long>(candidate.pickup_cost) *
                    pickup_cost_weight +
                static_cast<long long>(candidate.remaining_cost) *
                    remaining_cost_weight +
                candidate.congestion_penalty -
                candidate.pairing_credit +
                candidate.pickup_density_penalty +
                candidate.structural_pickup_penalty +
                candidate.structural_finish_penalty +
                candidate.late_old_long_penalty +
                candidate.active_set_turnover_penalty +
                candidate.finishability_penalty +
                candidate.committed_pressure_penalty +
                candidate.final_leg_finish_pressure_penalty +
                candidate.bucket4_raw_penalty +
                candidate.executable_pickup_adjustment +
                candidate.iron_congestion_adjustment -
                candidate.age_credit -
                candidate.late_age_credit);
        pickup_cost_sum += candidate.pickup_cost;
        remaining_cost_sum += candidate.remaining_cost;
        congestion_penalty_sum += candidate.congestion_penalty;
        pairing_agent_count_sum += candidate.pairing_agent_count;
        pairing_credit_sum += candidate.pairing_credit;
        pickup_density_penalty_sum += candidate.pickup_density_penalty;
        structural_pickup_penalty_sum += candidate.structural_pickup_penalty;
        structural_finish_penalty_sum += candidate.structural_finish_penalty;
        active_set_turnover_penalty_sum +=
            candidate.active_set_turnover_penalty;
        executable_pickup_adjustment_sum +=
            candidate.executable_pickup_adjustment;
        if (candidate.structural_pickup_penalty > 0)
            structural_pickup_penalty_candidates += 1;
        if (candidate.structural_finish_penalty > 0)
            structural_finish_penalty_candidates += 1;
        iron_pickup_agent_congestion_sum +=
            candidate.iron_pickup_agent_congestion;
        iron_pickup_task_congestion_sum +=
            candidate.iron_pickup_task_congestion;
        iron_finish_agent_congestion_sum +=
            candidate.iron_finish_agent_congestion;
        iron_free_agent_supply_sum += candidate.iron_free_agent_supply;
        iron_congestion_adjustment_sum +=
            candidate.iron_congestion_adjustment;
        selection_score_sum += candidate.selection_score;
        late_candidate_input_fingerprint =
            mix_u64(late_candidate_input_fingerprint,
                    static_cast<std::uint64_t>(
                        static_cast<unsigned int>(candidate.task_id)));
        late_candidate_input_fingerprint =
            mix_u64(late_candidate_input_fingerprint,
                    static_cast<std::uint64_t>(
                        static_cast<unsigned int>(candidate.pickup_target)));
        late_candidate_input_fingerprint =
            mix_u64(late_candidate_input_fingerprint,
                    static_cast<std::uint64_t>(
                        static_cast<unsigned int>(finish_target)));
        late_candidate_input_fingerprint =
            mix_u64(late_candidate_input_fingerprint,
                    static_cast<std::uint64_t>(
                        static_cast<unsigned int>(candidate.revealed)));
        candidates.push_back(candidate);
    }

    if (pickup_density_penalty_enabled)
    {
        selection_score_sum = 0;
        pickup_density_penalty_sum = 0;
        for (TaskCandidate& candidate : candidates)
        {
            if (candidate.pickup_bin >= 0 &&
                candidate.pickup_bin < static_cast<int>(pickup_bin_counts.size()))
            {
                const int crowded_count =
                    std::max(
                        0,
                        pickup_bin_counts[candidate.pickup_bin] -
                            pickup_density_penalty_free_count);
                candidate.pickup_density_penalty =
                    (pickup_density_penalty_weight -
                     pickup_density_credit_weight) *
                    crowded_count;
            }
            candidate.selection_score =
                clamp_score(
                    static_cast<long long>(candidate.pickup_cost) *
                        pickup_cost_weight +
                    static_cast<long long>(candidate.remaining_cost) *
                        remaining_cost_weight +
                    candidate.congestion_penalty -
                    candidate.pairing_credit +
                    candidate.pickup_density_penalty +
                    candidate.structural_pickup_penalty +
                    candidate.structural_finish_penalty +
                    candidate.late_old_long_penalty +
                    candidate.active_set_turnover_penalty +
                    candidate.finishability_penalty +
                    candidate.committed_pressure_penalty +
                    candidate.final_leg_finish_pressure_penalty +
                    candidate.executable_pickup_adjustment +
                    candidate.iron_congestion_adjustment -
                    candidate.age_credit -
                    candidate.late_age_credit);
            pickup_density_penalty_sum += candidate.pickup_density_penalty;
            selection_score_sum += candidate.selection_score;
        }
    }

    auto cmp = [congestion_aware,
                pairing_credit_enabled,
                pickup_density_penalty_enabled,
                structural_pickup_filter_enabled,
                structural_finish_filter_enabled,
                iron_congestion_task_score_enabled,
                late_old_long_penalty_enabled,
                active_set_turnover_enabled,
                final_leg_finish_pressure_enabled,
                executable_pickup_score_enabled,
                iron_weighted_score_enabled](
                   const TaskCandidate& lhs,
                   const TaskCandidate& rhs) {
        if ((congestion_aware ||
             pairing_credit_enabled ||
             pickup_density_penalty_enabled ||
             structural_pickup_filter_enabled ||
             structural_finish_filter_enabled ||
             iron_congestion_task_score_enabled ||
             late_old_long_penalty_enabled ||
             active_set_turnover_enabled ||
             final_leg_finish_pressure_enabled ||
             executable_pickup_score_enabled ||
             iron_weighted_score_enabled) &&
            lhs.selection_score != rhs.selection_score)
        {
            return lhs.selection_score < rhs.selection_score;
        }
        if (lhs.revealed != rhs.revealed)
            return lhs.revealed < rhs.revealed;
        if (lhs.total_cost != rhs.total_cost)
            return lhs.total_cost < rhs.total_cost;
        if (lhs.congestion_penalty != rhs.congestion_penalty)
            return lhs.congestion_penalty < rhs.congestion_penalty;
        if (pairing_credit_enabled &&
            lhs.pairing_agent_count != rhs.pairing_agent_count)
        {
            return lhs.pairing_agent_count > rhs.pairing_agent_count;
        }
        if (lhs.pickup_cost != rhs.pickup_cost)
            return lhs.pickup_cost < rhs.pickup_cost;
        if (lhs.remaining_cost != rhs.remaining_cost)
            return lhs.remaining_cost < rhs.remaining_cost;
        return lhs.task_id < rhs.task_id;
    };

    const int kept = std::min<int>(budget, static_cast<int>(candidates.size()));
    if (kept <= 0)
    {
        free_task_ids.clear();
        return;
    }
    const int guided_refine_start_timestep =
        huge_instance_completion_guided_refine_start_timestep(env);
    const int guided_refine_end_timestep =
        huge_instance_completion_guided_refine_end_timestep(env);
    const bool guided_refine_requested =
        huge_instance_completion_guided_refine_enabled(env) &&
        now >= guided_refine_start_timestep &&
        (guided_refine_end_timestep <= 0 ||
         now < guided_refine_end_timestep);
    const int guided_reject_start_timestep =
        huge_instance_completion_guided_reject_start_timestep(env);
    const int guided_reject_end_timestep =
        huge_instance_completion_guided_reject_end_timestep(env);
    const bool guided_reject_requested =
        huge_instance_completion_guided_reject_enabled(env) &&
        now >= guided_reject_start_timestep &&
        (guided_reject_end_timestep <= 0 ||
         now < guided_reject_end_timestep);
    const bool conversion_reserve_requested =
        iron_completion_conversion_reserve_enabled(env);
    const int conversion_reserve_start_timestep =
        iron_completion_conversion_reserve_start_timestep(env);
    const int conversion_reserve_end_timestep =
        iron_completion_conversion_reserve_end_timestep(env);
    const int conversion_reserve_pct =
        iron_completion_conversion_reserve_pct(env);
    const int conversion_reserve_max_bucket =
        iron_completion_conversion_reserve_max_bucket(env);
    const bool conversion_reserve_enabled =
        conversion_reserve_requested &&
        now >= conversion_reserve_start_timestep &&
        (conversion_reserve_end_timestep <= 0 ||
         now < conversion_reserve_end_timestep) &&
        conversion_reserve_pct > 0 &&
        !finish_diversity_enabled &&
        !guided_reject_requested;
    const bool assignment_bucket_gate_requested =
        iron_completion_assignment_bucket_gate_requested(env);
    const auto phase_split_timestep_it =
        iron_phase_split_active_cap_budget_timestep.find(&env);
    const bool phase_split_active_cap_requested =
        iron_phase_split_active_cap_enabled(env) &&
        phase_split_timestep_it !=
            iron_phase_split_active_cap_budget_timestep.end() &&
        phase_split_timestep_it->second == now;
    const bool explicit_phase_quota_requested =
        iron_completion_phase_quota_requested(env);
    const bool phase_quota_requested =
        explicit_phase_quota_requested || phase_split_active_cap_requested;
    const bool phase_quota_fill_enabled =
        iron_completion_phase_quota_fill_requested(
            env,
            phase_split_active_cap_requested &&
                !explicit_phase_quota_requested);
    const int phase_quota_start_timestep =
        iron_completion_phase_quota_start_timestep(env);
    const int phase_quota_end_timestep =
        iron_completion_phase_quota_end_timestep(env);
    const int phase_quota_min_active =
        iron_completion_phase_quota_min_active(env);
    const int phase_quota_min_final_leg_pct =
        iron_completion_phase_quota_min_final_leg_pct(env);
    const int phase_quota_near_max_total_bucket =
        iron_completion_phase_quota_near_max_total_bucket(env);
    const int phase_quota_near_max_remaining_bucket =
        iron_completion_phase_quota_near_max_remaining_bucket(env);
    const int phase_quota_near_pct =
        iron_completion_phase_quota_near_pct(env);
    int phase_quota_active = 0;
    int phase_quota_final_leg = 0;
    int phase_quota_long_final_leg = 0;
    if (phase_quota_requested)
    {
        const int agent_limit =
            std::min(
                static_cast<int>(proposed_schedule.size()),
                static_cast<int>(env.curr_states.size()));
        for (int agent_id = 0; agent_id < agent_limit; ++agent_id)
        {
            const int active_task_id = proposed_schedule[agent_id];
            const auto task_it = env.task_pool.find(active_task_id);
            if (active_task_id < 0 || task_it == env.task_pool.end())
                continue;
            const Task& active_task = task_it->second;
            if (active_task.locations.empty() ||
                active_task.idx_next_loc < 0 ||
                active_task.idx_next_loc >=
                    static_cast<int>(active_task.locations.size()))
            {
                continue;
            }
            phase_quota_active += 1;
            const bool final_leg =
                active_task.idx_next_loc > 0 &&
                active_task.idx_next_loc + 1 >=
                    static_cast<int>(active_task.locations.size());
            if (!final_leg)
                continue;
            phase_quota_final_leg += 1;
            const int target = active_task.locations[active_task.idx_next_loc];
            const int distance =
                manhattan_distance(
                    env,
                    env.curr_states[agent_id].location,
                    target);
            if (distance > 64)
                phase_quota_long_final_leg += 1;
        }
    }
    const bool phase_quota_pressure =
        phase_quota_active >= phase_quota_min_active &&
        phase_quota_active > 0 &&
        phase_quota_final_leg * 100 >=
            phase_quota_active * phase_quota_min_final_leg_pct;
    const bool phase_quota_enabled =
        phase_quota_requested &&
        now >= phase_quota_start_timestep &&
        (phase_quota_end_timestep <= 0 ||
         now < phase_quota_end_timestep) &&
        phase_quota_pressure &&
        !finish_diversity_enabled &&
        !route_direction_reserve_enabled &&
        !conversion_reserve_enabled &&
        !assignment_bucket_gate_requested &&
        !guided_reject_requested;
    const int assignment_bucket_gate_start_timestep =
        iron_completion_assignment_bucket_gate_start_timestep(env);
    const int assignment_bucket_gate_end_timestep =
        iron_completion_assignment_bucket_gate_end_timestep(env);
    const int assignment_bucket_gate_max_total_bucket =
        iron_completion_assignment_bucket_gate_max_total_bucket(env);
    const int assignment_bucket_gate_max_remaining_bucket =
        iron_completion_assignment_bucket_gate_max_remaining_bucket(env);
    const int assignment_bucket_gate_long_reserve_pct =
        iron_completion_assignment_bucket_gate_long_reserve_pct(env);
    const int assignment_bucket_gate_min_long_kept =
        iron_completion_assignment_bucket_gate_min_long_kept(env);
    const int assignment_bucket_gate_bucket4_max_total_cost =
        iron_completion_assignment_bucket_gate_bucket4_max_total_cost(env);
    const int assignment_bucket_gate_bucket4_max_remaining_cost =
        iron_completion_assignment_bucket_gate_bucket4_max_remaining_cost(env);
    const bool assignment_bucket_gate_enabled =
        assignment_bucket_gate_requested &&
        now >= assignment_bucket_gate_start_timestep &&
        (assignment_bucket_gate_end_timestep <= 0 ||
         now < assignment_bucket_gate_end_timestep) &&
        !phase_quota_enabled &&
        !finish_diversity_enabled &&
        !route_direction_reserve_enabled &&
        !conversion_reserve_enabled &&
        !guided_reject_requested;
    const bool horizon_fit_reserve_requested =
        iron_completion_horizon_fit_reserve_requested(env);
    const int horizon_fit_reserve_start_timestep =
        iron_completion_horizon_fit_reserve_start_timestep(env);
    const int horizon_fit_reserve_end_timestep =
        iron_completion_horizon_fit_reserve_end_timestep(env);
    const int horizon_fit_reserve_pct =
        iron_completion_horizon_fit_reserve_pct(env);
    const int horizon_fit_reserve_slack =
        iron_completion_horizon_fit_reserve_slack(env);
    const int horizon_fit_simulation_limit =
        shared_env_simulation_time_limit_or_zero(env);
    const int horizon_fit_threshold =
        horizon_fit_simulation_limit > 0
            ? std::max(
                  0,
                  horizon_fit_simulation_limit - now +
                      horizon_fit_reserve_slack)
            : 0;
    const bool horizon_fit_reserve_enabled =
        horizon_fit_reserve_requested &&
        horizon_fit_simulation_limit > 0 &&
        horizon_fit_reserve_pct > 0 &&
        now >= horizon_fit_reserve_start_timestep &&
        (horizon_fit_reserve_end_timestep <= 0 ||
         now < horizon_fit_reserve_end_timestep) &&
        !finish_diversity_enabled &&
        !route_direction_reserve_enabled &&
        !conversion_reserve_enabled &&
        !phase_quota_enabled &&
        !assignment_bucket_gate_enabled &&
        !guided_reject_requested;
    int conversion_reserve_desired = 0;
    int conversion_reserve_preferred_before = 0;
    int conversion_reserve_preferred_after = 0;
    int conversion_reserve_replacements = 0;
    int conversion_reserve_available = 0;
    int assignment_bucket_gate_preferred_available = 0;
    int assignment_bucket_gate_long_available = 0;
    int assignment_bucket_gate_preferred_kept = 0;
    int assignment_bucket_gate_long_kept = 0;
    int assignment_bucket_gate_fill_kept = 0;
    int assignment_bucket_gate_bucket4_direction_rejected_available = 0;
    int assignment_bucket_gate_bucket4_direction_rejected_kept = 0;
    int assignment_bucket_gate_bucket4_raw_rejected_available = 0;
    int assignment_bucket_gate_bucket4_raw_rejected_kept = 0;
    int phase_quota_near_available = 0;
    int phase_quota_far_available = 0;
    int phase_quota_near_kept = 0;
    int phase_quota_far_kept = 0;
    int phase_quota_fill_kept = 0;
    int horizon_fit_available = 0;
    int horizon_fit_kept = 0;
    int horizon_fit_fill_kept = 0;
    int guided_refine_candidates = 0;
    int guided_refine_targets = 0;
    int guided_refine_cost_updates = 0;
    long long guided_refine_pickup_cost_sum = 0;
    int guided_reject_candidates = 0;
    int guided_reject_targets = 0;
    int guided_reject_cost_updates = 0;
    int guided_reject_count = 0;
    int guided_probe_agents = 0;
    long long guided_reject_pickup_cost_sum = 0;
    long long guided_reject_delta_sum = 0;
    if (guided_refine_requested || guided_reject_requested)
    {
        const int refine_count =
            std::min<int>(
                static_cast<int>(candidates.size()),
                std::max(
                    kept,
                    kept * huge_instance_completion_guided_refine_multiplier()));
        std::partial_sort(
            candidates.begin(),
            candidates.begin() + refine_count,
            candidates.end(),
            cmp);

        std::vector<int> unique_targets;
        unique_targets.reserve(refine_count);
        std::unordered_map<int, int> target_to_index;
        std::vector<int> prefix_targets;
        prefix_targets.reserve(refine_count);
        std::vector<int> candidate_target_indices(refine_count, -1);
        for (int index = 0; index < refine_count; ++index)
        {
            const int target = candidates[index].pickup_target;
            if (target < 0)
                continue;
            prefix_targets.push_back(target);
            auto [it, inserted] =
                target_to_index.emplace(
                    target,
                    static_cast<int>(unique_targets.size()));
            if (inserted)
                unique_targets.push_back(target);
            candidate_target_indices[index] = it->second;
        }

        std::vector<int> free_agent_locations =
            collect_guided_probe_agent_locations(
                env,
                agent_bins,
                prefix_targets,
                static_cast<int>(prefix_targets.size()),
                huge_instance_completion_guided_probe_max_agents(),
                huge_instance_completion_guided_probe_radius_bins());
        if (free_agent_locations.empty())
        {
            free_agent_locations.reserve(free_agent_ids.size());
            for (int agent_id : free_agent_ids)
            {
                if (agent_id >= 0 &&
                    agent_id < static_cast<int>(env.curr_states.size()))
                {
                    free_agent_locations.push_back(
                        env.curr_states[agent_id].location);
                }
            }
        }
        guided_probe_agents = static_cast<int>(free_agent_locations.size());

        if (!free_agent_locations.empty() && !unique_targets.empty())
        {
            CombinedTrackCuda::SchedulerTargetCosts guided_costs =
                CombinedTrackCuda::batch_plan_scheduler_targets_guided(
                    env,
                    free_agent_locations,
                    unique_targets);
            if (guided_costs.costs.size() ==
                free_agent_locations.size() * unique_targets.size())
            {
                if (guided_refine_requested)
                {
                    guided_refine_candidates = refine_count;
                    guided_refine_targets =
                        static_cast<int>(unique_targets.size());
                }
                if (guided_reject_requested)
                {
                    guided_reject_candidates = refine_count;
                    guided_reject_targets =
                        static_cast<int>(unique_targets.size());
                }
                const int reject_abs_delta =
                    huge_instance_completion_guided_reject_abs_delta();
                const int reject_ratio_pct =
                    huge_instance_completion_guided_reject_ratio_pct();
                for (int index = 0; index < refine_count; ++index)
                {
                    const int target_index = candidate_target_indices[index];
                    if (target_index < 0)
                        continue;
                    int best_guided = std::numeric_limits<int>::max() / 4;
                    for (std::size_t agent_index = 0;
                         agent_index < free_agent_locations.size();
                         ++agent_index)
                    {
                        best_guided = std::min(
                            best_guided,
                            guided_costs.costs[
                                agent_index * guided_costs.num_targets +
                                static_cast<std::size_t>(target_index)]);
                    }
                    if (best_guided >= std::numeric_limits<int>::max() / 8)
                        continue;

                    TaskCandidate& candidate = candidates[index];
                    if (guided_reject_requested)
                    {
                        const int pickup_cost = std::max(1, candidate.pickup_cost);
                        const int delta = best_guided - candidate.pickup_cost;
                        guided_reject_pickup_cost_sum += best_guided;
                        guided_reject_cost_updates += 1;
                        if (delta >= reject_abs_delta &&
                            static_cast<long long>(best_guided) * 100 >=
                                static_cast<long long>(pickup_cost) *
                                    reject_ratio_pct)
                        {
                            candidate.guided_rejected = true;
                            guided_reject_count += 1;
                            guided_reject_delta_sum += delta;
                        }
                    }
                    if (guided_refine_requested)
                    {
                        candidate.pickup_cost = best_guided;
                        candidate.total_cost =
                            clamp_cost_sum(
                                candidate.pickup_cost,
                                candidate.remaining_cost);
                        candidate.conversion_total_bucket =
                            iron_completion_conversion_cost_bucket(
                                candidate.total_cost);
                        candidate.conversion_remaining_bucket =
                            iron_completion_conversion_cost_bucket(
                                candidate.remaining_cost);
                        candidate.bucket4_raw_penalty = 0;
                        if (bucket4_raw_score_enabled)
                        {
                            int over = 0;
                            if (candidate.conversion_total_bucket == 4 &&
                                candidate.total_cost >
                                    bucket4_raw_score_max_total_cost)
                            {
                                over = std::max(
                                    over,
                                    candidate.total_cost -
                                        bucket4_raw_score_max_total_cost);
                            }
                            if (candidate.conversion_remaining_bucket == 4 &&
                                candidate.remaining_cost >
                                    bucket4_raw_score_max_remaining_cost)
                            {
                                over = std::max(
                                    over,
                                    candidate.remaining_cost -
                                        bucket4_raw_score_max_remaining_cost);
                            }
                            if (over > 0)
                            {
                                candidate.bucket4_raw_penalty =
                                    std::min(
                                        bucket4_raw_score_max_penalty,
                                        bucket4_raw_score_weight *
                                            ((over +
                                              bucket4_raw_score_divisor - 1) /
                                             bucket4_raw_score_divisor));
                            }
                        }
                        const int task_age =
                            candidate.revealed == std::numeric_limits<int>::max()
                                ? 0
                                : std::max(0, now - candidate.revealed);
                        candidate.age_credit =
                            std::min(256, task_age / age_credit_divisor);
                        candidate.selection_score =
                            clamp_score(
                                static_cast<long long>(candidate.pickup_cost) *
                                    pickup_cost_weight +
                                static_cast<long long>(candidate.remaining_cost) *
                                    remaining_cost_weight +
                                candidate.congestion_penalty -
                                candidate.pairing_credit +
                                candidate.pickup_density_penalty +
                                candidate.structural_pickup_penalty +
                                candidate.structural_finish_penalty +
                                candidate.late_old_long_penalty +
                                candidate.active_set_turnover_penalty +
                                candidate.finishability_penalty +
                                candidate.committed_pressure_penalty +
                                candidate.final_leg_finish_pressure_penalty +
                                candidate.bucket4_raw_penalty +
                                candidate.executable_pickup_adjustment +
                                candidate.iron_congestion_adjustment -
                                candidate.age_credit -
                                candidate.late_age_credit);
                        guided_refine_pickup_cost_sum += best_guided;
                        guided_refine_cost_updates += 1;
                    }
                }
                if (guided_refine_requested)
                {
                    std::sort(
                        candidates.begin(),
                        candidates.begin() + refine_count,
                        cmp);
                }
                if (guided_reject_requested)
                {
                    std::stable_partition(
                        candidates.begin(),
                        candidates.begin() + refine_count,
                        [](const TaskCandidate& candidate) {
                            return !candidate.guided_rejected;
                        });
                }
            }
        }
    }
    else
    {
        std::partial_sort(
            candidates.begin(),
            candidates.begin() + kept,
            candidates.end(),
            cmp);
    }
    if (conversion_reserve_enabled ||
        route_direction_reserve_enabled ||
        phase_quota_enabled ||
        assignment_bucket_gate_enabled ||
        horizon_fit_reserve_enabled)
    {
        std::sort(candidates.begin(), candidates.end(), cmp);
    }

    free_task_ids.clear();
    free_task_ids.reserve(kept);
    std::vector<int> selected_candidate_indices;
    selected_candidate_indices.reserve(kept);
    int finish_diversity_reserve_budget = 0;
    int finish_diversity_kept = 0;
    int route_direction_reserve_budget = 0;
    int route_direction_reserve_kept = 0;
    int route_direction_reserve_available = 0;
    int route_direction_reserve_skipped_bin_cap = 0;
    if (route_direction_reserve_enabled)
    {
        route_direction_reserve_budget =
            std::min(
                kept,
                static_cast<int>(
                    (static_cast<long long>(kept) *
                         route_direction_reserve_pct +
                     99) /
                    100));
        const int global_budget = kept - route_direction_reserve_budget;
        std::vector<char> selected(candidates.size(), 0);
        std::vector<int> direction_counts(8, 0);
        for (int index = 0;
             index < global_budget && index < static_cast<int>(candidates.size());
             ++index)
        {
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            const int bin = candidates[index].route_direction_bin;
            if (bin >= 0 && bin < static_cast<int>(direction_counts.size()))
                direction_counts[bin] += 1;
        }
        for (int index = global_budget;
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < kept;
             ++index)
        {
            const TaskCandidate& candidate = candidates[index];
            const int bin = candidate.route_direction_bin;
            if (candidate.remaining_cost < route_direction_reserve_min_remaining ||
                bin < 0 ||
                bin >= static_cast<int>(direction_counts.size()))
            {
                continue;
            }
            route_direction_reserve_available += 1;
            if (direction_counts[bin] >= route_direction_reserve_max_per_bin)
            {
                route_direction_reserve_skipped_bin_cap += 1;
                continue;
            }
            selected[index] = 1;
            free_task_ids.push_back(candidate.task_id);
            selected_candidate_indices.push_back(index);
            direction_counts[bin] += 1;
            route_direction_reserve_kept += 1;
        }
        for (int index = global_budget;
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < kept;
             ++index)
        {
            if (selected[index])
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
        }
    }
    else if (finish_diversity_enabled)
    {
        const int reserve_pct =
            huge_instance_completion_finish_diversity_reserve_pct();
        const int max_per_finish_bin =
            huge_instance_completion_finish_diversity_max_per_bin();
        finish_diversity_reserve_budget =
            std::min(
                kept,
                static_cast<int>(
                    (static_cast<long long>(kept) * reserve_pct + 99) / 100));
        const int global_budget = kept - finish_diversity_reserve_budget;
        std::vector<char> selected(candidates.size(), 0);
        std::vector<int> finish_bin_counts(
            std::max(0, congestion_bins.bin_rows * congestion_bins.bin_cols),
            0);
        for (int index = 0;
             index < global_budget && index < static_cast<int>(candidates.size());
             ++index)
        {
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            const int bin = candidates[index].finish_bin;
            if (bin >= 0 && bin < static_cast<int>(finish_bin_counts.size()))
                finish_bin_counts[bin] += 1;
        }
        for (int index = global_budget;
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < kept;
             ++index)
        {
            const int bin = candidates[index].finish_bin;
            if (bin >= 0 &&
                bin < static_cast<int>(finish_bin_counts.size()) &&
                finish_bin_counts[bin] >= max_per_finish_bin)
            {
                continue;
            }
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            finish_diversity_kept += 1;
            if (bin >= 0 && bin < static_cast<int>(finish_bin_counts.size()))
                finish_bin_counts[bin] += 1;
        }
        for (int index = global_budget;
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < kept;
             ++index)
        {
            if (selected[index])
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
        }
    }
    else if (phase_quota_enabled)
    {
        std::vector<char> selected(candidates.size(), 0);
        auto near_candidate = [&](const TaskCandidate& candidate) {
            return candidate.conversion_total_bucket <=
                       phase_quota_near_max_total_bucket &&
                   candidate.conversion_remaining_bucket <=
                       phase_quota_near_max_remaining_bucket;
        };
        for (const TaskCandidate& candidate : candidates)
        {
            if (near_candidate(candidate))
                phase_quota_near_available += 1;
            else
                phase_quota_far_available += 1;
        }

        const int near_target =
            std::min(
                kept,
                static_cast<int>(
                    (static_cast<long long>(kept) *
                         phase_quota_near_pct +
                     99) /
                    100));
        const int far_target = kept - near_target;

        for (int index = 0;
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < near_target;
             ++index)
        {
            if (!near_candidate(candidates[index]))
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            phase_quota_near_kept += 1;
        }
        for (int index = 0;
             index < static_cast<int>(candidates.size()) &&
             phase_quota_far_kept < far_target;
             ++index)
        {
            if (selected[index] || near_candidate(candidates[index]))
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            phase_quota_far_kept += 1;
        }
        for (int index = 0;
             phase_quota_fill_enabled &&
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < kept;
             ++index)
        {
            if (selected[index])
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            phase_quota_fill_kept += 1;
            if (near_candidate(candidates[index]))
                phase_quota_near_kept += 1;
            else
                phase_quota_far_kept += 1;
        }
    }
    else if (assignment_bucket_gate_enabled)
    {
        std::vector<char> selected(candidates.size(), 0);
        auto bucket4_direction_rejected = [&](const TaskCandidate& candidate) {
            const int direction = candidate.route_direction_bin;
            return candidate.conversion_total_bucket == 4 &&
                   direction >= 0 &&
                   direction < 8 &&
                   (assignment_bucket_gate_bucket4_reject_direction_mask &
                    (1 << direction)) != 0;
        };
        auto bucket4_raw_rejected = [&](const TaskCandidate& candidate) {
            const bool total_rejected =
                assignment_bucket_gate_bucket4_max_total_cost > 0 &&
                candidate.conversion_total_bucket == 4 &&
                candidate.total_cost >
                    assignment_bucket_gate_bucket4_max_total_cost;
            const bool remaining_rejected =
                assignment_bucket_gate_bucket4_max_remaining_cost > 0 &&
                candidate.conversion_remaining_bucket == 4 &&
                candidate.remaining_cost >
                    assignment_bucket_gate_bucket4_max_remaining_cost;
            return total_rejected || remaining_rejected;
        };
        auto preferred = [&](const TaskCandidate& candidate) {
            return candidate.conversion_total_bucket <=
                       assignment_bucket_gate_max_total_bucket &&
                   candidate.conversion_remaining_bucket <=
                       assignment_bucket_gate_max_remaining_bucket &&
                   !bucket4_direction_rejected(candidate) &&
                   !bucket4_raw_rejected(candidate);
        };
        for (const TaskCandidate& candidate : candidates)
        {
            if (bucket4_direction_rejected(candidate))
                assignment_bucket_gate_bucket4_direction_rejected_available += 1;
            if (bucket4_raw_rejected(candidate))
                assignment_bucket_gate_bucket4_raw_rejected_available += 1;
            if (preferred(candidate))
                assignment_bucket_gate_preferred_available += 1;
            else
                assignment_bucket_gate_long_available += 1;
        }
        const int long_reserve =
            std::min(
                kept,
                std::max(
                    assignment_bucket_gate_min_long_kept,
                    static_cast<int>(
                        (static_cast<long long>(kept) *
                             assignment_bucket_gate_long_reserve_pct +
                         99) /
                        100)));
        const int preferred_target = std::max(0, kept - long_reserve);
        for (int index = 0;
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < preferred_target;
             ++index)
        {
            if (!preferred(candidates[index]))
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            assignment_bucket_gate_preferred_kept += 1;
        }
        for (int index = 0;
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < kept;
             ++index)
        {
            if (selected[index] || preferred(candidates[index]))
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            assignment_bucket_gate_long_kept += 1;
            if (bucket4_direction_rejected(candidates[index]))
            {
                assignment_bucket_gate_bucket4_direction_rejected_kept += 1;
            }
            if (bucket4_raw_rejected(candidates[index]))
            {
                assignment_bucket_gate_bucket4_raw_rejected_kept += 1;
            }
        }
        for (int index = 0;
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < kept;
             ++index)
        {
            if (selected[index])
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            assignment_bucket_gate_fill_kept += 1;
            if (preferred(candidates[index]))
                assignment_bucket_gate_preferred_kept += 1;
            else
            {
                assignment_bucket_gate_long_kept += 1;
                if (bucket4_direction_rejected(candidates[index]))
                {
                    assignment_bucket_gate_bucket4_direction_rejected_kept += 1;
                }
                if (bucket4_raw_rejected(candidates[index]))
                {
                    assignment_bucket_gate_bucket4_raw_rejected_kept += 1;
                }
            }
        }
    }
    else if (horizon_fit_reserve_enabled)
    {
        std::vector<char> selected(candidates.size(), 0);
        const auto horizon_fit = [&](const TaskCandidate& candidate) {
            return candidate.total_cost <= horizon_fit_threshold;
        };
        for (const TaskCandidate& candidate : candidates)
        {
            if (horizon_fit(candidate))
                horizon_fit_available += 1;
        }
        const int horizon_fit_target =
            std::min(
                kept,
                static_cast<int>(
                    (static_cast<long long>(kept) *
                         horizon_fit_reserve_pct +
                     99) /
                    100));
        for (int index = 0;
             index < static_cast<int>(candidates.size()) &&
             horizon_fit_kept < horizon_fit_target &&
             static_cast<int>(free_task_ids.size()) < kept;
             ++index)
        {
            if (!horizon_fit(candidates[index]))
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            horizon_fit_kept += 1;
        }
        for (int index = 0;
             index < static_cast<int>(candidates.size()) &&
             static_cast<int>(free_task_ids.size()) < kept;
             ++index)
        {
            if (selected[index])
                continue;
            selected[index] = 1;
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
            horizon_fit_fill_kept += 1;
        }
    }
    else
    {
        for (int index = 0; index < kept; ++index)
        {
            free_task_ids.push_back(candidates[index].task_id);
            selected_candidate_indices.push_back(index);
        }
    }

    if (conversion_reserve_enabled)
    {
        std::vector<char> selected(candidates.size(), 0);
        for (int candidate_index : selected_candidate_indices)
        {
            if (candidate_index >= 0 &&
                candidate_index < static_cast<int>(selected.size()))
            {
                selected[candidate_index] = 1;
            }
        }
        auto preferred = [conversion_reserve_max_bucket](
                             const TaskCandidate& candidate) {
            return candidate.conversion_total_bucket <=
                   conversion_reserve_max_bucket;
        };
        for (int candidate_index : selected_candidate_indices)
        {
            if (candidate_index >= 0 &&
                candidate_index < static_cast<int>(candidates.size()) &&
                preferred(candidates[candidate_index]))
            {
                conversion_reserve_preferred_before += 1;
            }
        }
        for (const TaskCandidate& candidate : candidates)
        {
            if (preferred(candidate))
                conversion_reserve_available += 1;
        }
        conversion_reserve_desired =
            std::min(
                kept,
                static_cast<int>(
                    (static_cast<long long>(kept) *
                         conversion_reserve_pct +
                     99) /
                    100));
        const int target_preferred =
            std::min(conversion_reserve_desired, conversion_reserve_available);
        int needed =
            std::max(
                0,
                target_preferred - conversion_reserve_preferred_before);
        if (needed > 0)
        {
            std::vector<int> replacement_slots;
            replacement_slots.reserve(needed);
            for (int slot =
                     static_cast<int>(selected_candidate_indices.size()) - 1;
                 slot >= 0 && static_cast<int>(replacement_slots.size()) < needed;
                 --slot)
            {
                const int candidate_index = selected_candidate_indices[slot];
                if (candidate_index < 0 ||
                    candidate_index >= static_cast<int>(candidates.size()))
                {
                    continue;
                }
                if (!preferred(candidates[candidate_index]))
                    replacement_slots.push_back(slot);
            }

            int replacement_cursor = 0;
            for (int candidate_index = 0;
                 candidate_index < static_cast<int>(candidates.size()) &&
                 replacement_cursor < static_cast<int>(replacement_slots.size());
                 ++candidate_index)
            {
                if (selected[candidate_index] ||
                    !preferred(candidates[candidate_index]))
                {
                    continue;
                }
                const int slot = replacement_slots[replacement_cursor++];
                const int old_index = selected_candidate_indices[slot];
                if (old_index >= 0 &&
                    old_index < static_cast<int>(selected.size()))
                {
                    selected[old_index] = 0;
                }
                selected[candidate_index] = 1;
                selected_candidate_indices[slot] = candidate_index;
                free_task_ids[slot] = candidates[candidate_index].task_id;
                conversion_reserve_replacements += 1;
            }
        }
        for (int candidate_index : selected_candidate_indices)
        {
            if (candidate_index >= 0 &&
                candidate_index < static_cast<int>(candidates.size()) &&
                preferred(candidates[candidate_index]))
            {
                conversion_reserve_preferred_after += 1;
            }
        }
    }

    if (iron_completion_conversion_diagnostics_enabled(env))
    {
        for (int candidate_index : selected_candidate_indices)
        {
            if (candidate_index < 0 ||
                candidate_index >= static_cast<int>(candidates.size()))
            {
                continue;
            }
            const TaskCandidate& candidate = candidates[candidate_index];
            record_iron_completion_conversion_selection(
                env,
                now,
                candidate.task_id,
                candidate.pickup_cost,
                candidate.remaining_cost,
                candidate.total_cost);
        }
    }

    if (late_selection_diagnostics_due)
    {
        auto bin_summary =
            [](const std::vector<int>& counts, int& unique_bins, int& max_bin, int& max_count) {
                unique_bins = 0;
                max_bin = -1;
                max_count = 0;
                for (int bin = 0; bin < static_cast<int>(counts.size()); ++bin)
                {
                    const int count = counts[bin];
                    if (count <= 0)
                        continue;
                    unique_bins += 1;
                    if (count > max_count)
                    {
                        max_count = count;
                        max_bin = bin;
                    }
                }
            };

        std::vector<int> candidate_pickup_bin_counts(
            std::max(0, agent_bins.bin_rows * agent_bins.bin_cols),
            0);
        std::vector<int> selected_pickup_bin_counts(
            std::max(0, agent_bins.bin_rows * agent_bins.bin_cols),
            0);
        std::vector<int> candidate_finish_bin_counts(
            std::max(0, congestion_bins.bin_rows * congestion_bins.bin_cols),
            0);
        std::vector<int> selected_finish_bin_counts(
            std::max(0, congestion_bins.bin_rows * congestion_bins.bin_cols),
            0);

        long long candidate_age_sum = 0;
        long long selected_age_sum = 0;
        long long selected_rank_sum = 0;
        long long selected_pickup_cost_sum = 0;
        long long selected_remaining_cost_sum = 0;
        long long selected_score_sum = 0;
        std::uint64_t selected_task_fingerprint = 0xcbf29ce484222325ULL;
        std::uint64_t selected_target_fingerprint = 0xcbf29ce484222325ULL;
        std::uint64_t selected_score_fingerprint = 0xcbf29ce484222325ULL;
        int candidate_age_ge_500 = 0;
        int selected_age_ge_500 = 0;
        for (const TaskCandidate& candidate : candidates)
        {
            const int age =
                candidate.revealed == std::numeric_limits<int>::max()
                    ? 0
                    : std::max(0, now - candidate.revealed);
            candidate_age_sum += age;
            if (age >= 500)
                candidate_age_ge_500 += 1;
            if (candidate.pickup_bin >= 0 &&
                candidate.pickup_bin <
                    static_cast<int>(candidate_pickup_bin_counts.size()))
            {
                candidate_pickup_bin_counts[candidate.pickup_bin] += 1;
            }
            if (candidate.finish_bin >= 0 &&
                candidate.finish_bin <
                    static_cast<int>(candidate_finish_bin_counts.size()))
            {
                candidate_finish_bin_counts[candidate.finish_bin] += 1;
            }
        }

        for (int candidate_index : selected_candidate_indices)
        {
            if (candidate_index < 0 ||
                candidate_index >= static_cast<int>(candidates.size()))
            {
                continue;
            }
            const TaskCandidate& candidate = candidates[candidate_index];
            const int age =
                candidate.revealed == std::numeric_limits<int>::max()
                    ? 0
                    : std::max(0, now - candidate.revealed);
            selected_age_sum += age;
            selected_rank_sum += candidate_index;
            selected_pickup_cost_sum += candidate.pickup_cost;
            selected_remaining_cost_sum += candidate.remaining_cost;
            selected_score_sum += candidate.selection_score;
            selected_task_fingerprint =
                mix_u64(selected_task_fingerprint,
                        static_cast<std::uint64_t>(
                            static_cast<unsigned int>(candidate.task_id)));
            selected_target_fingerprint =
                mix_u64(selected_target_fingerprint,
                        static_cast<std::uint64_t>(
                            static_cast<unsigned int>(candidate.pickup_target)));
            selected_target_fingerprint =
                mix_u64(selected_target_fingerprint,
                        static_cast<std::uint64_t>(
                            static_cast<unsigned int>(candidate.finish_bin)));
            selected_score_fingerprint =
                mix_u64(selected_score_fingerprint,
                        static_cast<std::uint64_t>(
                            static_cast<unsigned int>(candidate.selection_score)));
            selected_score_fingerprint =
                mix_u64(selected_score_fingerprint,
                        static_cast<std::uint64_t>(
                            static_cast<unsigned int>(candidate.pickup_cost)));
            selected_score_fingerprint =
                mix_u64(selected_score_fingerprint,
                        static_cast<std::uint64_t>(
                            static_cast<unsigned int>(candidate.remaining_cost)));
            if (age >= 500)
                selected_age_ge_500 += 1;
            if (candidate.pickup_bin >= 0 &&
                candidate.pickup_bin <
                    static_cast<int>(selected_pickup_bin_counts.size()))
            {
                selected_pickup_bin_counts[candidate.pickup_bin] += 1;
            }
            if (candidate.finish_bin >= 0 &&
                candidate.finish_bin <
                    static_cast<int>(selected_finish_bin_counts.size()))
            {
                selected_finish_bin_counts[candidate.finish_bin] += 1;
            }
        }

        int candidate_pickup_unique_bins = 0;
        int candidate_pickup_max_bin = -1;
        int candidate_pickup_max_count = 0;
        int selected_pickup_unique_bins = 0;
        int selected_pickup_max_bin = -1;
        int selected_pickup_max_count = 0;
        int candidate_finish_unique_bins = 0;
        int candidate_finish_max_bin = -1;
        int candidate_finish_max_count = 0;
        int selected_finish_unique_bins = 0;
        int selected_finish_max_bin = -1;
        int selected_finish_max_count = 0;
        bin_summary(
            candidate_pickup_bin_counts,
            candidate_pickup_unique_bins,
            candidate_pickup_max_bin,
            candidate_pickup_max_count);
        bin_summary(
            selected_pickup_bin_counts,
            selected_pickup_unique_bins,
            selected_pickup_max_bin,
            selected_pickup_max_count);
        bin_summary(
            candidate_finish_bin_counts,
            candidate_finish_unique_bins,
            candidate_finish_max_bin,
            candidate_finish_max_count);
        bin_summary(
            selected_finish_bin_counts,
            selected_finish_unique_bins,
            selected_finish_max_bin,
            selected_finish_max_count);

        const int selected_count =
            static_cast<int>(selected_candidate_indices.size());
        const int candidate_count = static_cast<int>(candidates.size());
        const int avg_candidate_age =
            candidate_count == 0
                ? 0
                : static_cast<int>(candidate_age_sum / candidate_count);
        const int avg_selected_age =
            selected_count == 0
                ? 0
                : static_cast<int>(selected_age_sum / selected_count);
        const int avg_selected_rank =
            selected_count == 0
                ? 0
                : static_cast<int>(selected_rank_sum / selected_count);
        const int avg_selected_pickup_cost =
            selected_count == 0
                ? 0
                : static_cast<int>(selected_pickup_cost_sum / selected_count);
        const int avg_selected_remaining_cost =
            selected_count == 0
                ? 0
                : static_cast<int>(selected_remaining_cost_sum / selected_count);
        const int avg_selected_score =
            selected_count == 0
                ? 0
                : static_cast<int>(selected_score_sum / selected_count);

        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_completion_late_selection_diagnostics");
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_candidate_pickup_max_count",
            candidate_pickup_max_count);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_selected_pickup_max_count",
            selected_pickup_max_count);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_candidate_finish_max_count",
            candidate_finish_max_count);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_selected_finish_max_count",
            selected_finish_max_count);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_avg_candidate_age",
            avg_candidate_age);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_avg_selected_age",
            avg_selected_age);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_avg_selected_rank",
            avg_selected_rank);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_avg_selected_pickup_cost",
            avg_selected_pickup_cost);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_avg_selected_remaining_cost",
            avg_selected_remaining_cost);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_candidate_input_fingerprint_low",
            hash_low31(late_candidate_input_fingerprint));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_candidate_input_fingerprint_high",
            hash_high31(late_candidate_input_fingerprint));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_selected_task_fingerprint_low",
            hash_low31(selected_task_fingerprint));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_selected_task_fingerprint_high",
            hash_high31(selected_task_fingerprint));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_selected_target_fingerprint_low",
            hash_low31(selected_target_fingerprint));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_selected_target_fingerprint_high",
            hash_high31(selected_target_fingerprint));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_selected_score_fingerprint_low",
            hash_low31(selected_score_fingerprint));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_selection_selected_score_fingerprint_high",
            hash_high31(selected_score_fingerprint));

        std::cout << "[LORR_IRON_COMPLETION_LATE_SELECTION]"
                  << " timestep=" << now
                  << " tasks=" << candidate_count
                  << " kept=" << kept
                  << " selected=" << selected_count
                  << " candidate_pickup_unique_bins="
                  << candidate_pickup_unique_bins
                  << " candidate_pickup_max_bin=" << candidate_pickup_max_bin
                  << " candidate_pickup_max_count="
                  << candidate_pickup_max_count
                  << " selected_pickup_unique_bins="
                  << selected_pickup_unique_bins
                  << " selected_pickup_max_bin=" << selected_pickup_max_bin
                  << " selected_pickup_max_count="
                  << selected_pickup_max_count
                  << " candidate_finish_unique_bins="
                  << candidate_finish_unique_bins
                  << " candidate_finish_max_bin=" << candidate_finish_max_bin
                  << " candidate_finish_max_count="
                  << candidate_finish_max_count
                  << " selected_finish_unique_bins="
                  << selected_finish_unique_bins
                  << " selected_finish_max_bin=" << selected_finish_max_bin
                  << " selected_finish_max_count="
                  << selected_finish_max_count
                  << " avg_candidate_age=" << avg_candidate_age
                  << " avg_selected_age=" << avg_selected_age
                  << " candidate_age_ge_500=" << candidate_age_ge_500
                  << " selected_age_ge_500=" << selected_age_ge_500
                  << " avg_selected_rank=" << avg_selected_rank
                  << " avg_selected_pickup_cost=" << avg_selected_pickup_cost
                  << " avg_selected_remaining_cost="
                  << avg_selected_remaining_cost
                  << " avg_selected_score=" << avg_selected_score
                  << " candidate_input_fp="
                  << late_candidate_input_fingerprint
                  << " selected_task_fp=" << selected_task_fingerprint
                  << " selected_target_fp=" << selected_target_fingerprint
                  << " selected_score_fp=" << selected_score_fingerprint
                  << std::endl;
    }

    int structural_selected_pickup_unique_bins = 0;
    int structural_selected_finish_unique_bins = 0;
    int structural_selected_pickup_max_bin = -1;
    int structural_selected_pickup_max_count = 0;
    int structural_selected_finish_max_bin = -1;
    int structural_selected_finish_max_count = 0;
    long long structural_selected_rank_sum = 0;
    long long structural_selected_pickup_cost_sum = 0;
    long long structural_selected_remaining_cost_sum = 0;
    if (structural_requested)
    {
        std::vector<int> selected_pickup_bin_counts(
            std::max(0, agent_bins.bin_rows * agent_bins.bin_cols),
            0);
        std::vector<int> selected_finish_bin_counts(
            std::max(0, congestion_bins.bin_rows * congestion_bins.bin_cols),
            0);
        for (int candidate_index : selected_candidate_indices)
        {
            if (candidate_index < 0 ||
                candidate_index >= static_cast<int>(candidates.size()))
            {
                continue;
            }
            structural_selected_rank_sum += candidate_index;
            const TaskCandidate& candidate = candidates[candidate_index];
            structural_selected_pickup_cost_sum += candidate.pickup_cost;
            structural_selected_remaining_cost_sum += candidate.remaining_cost;
            if (candidate.pickup_bin >= 0 &&
                candidate.pickup_bin <
                    static_cast<int>(selected_pickup_bin_counts.size()))
            {
                selected_pickup_bin_counts[candidate.pickup_bin] += 1;
            }
            if (candidate.finish_bin >= 0 &&
                candidate.finish_bin <
                    static_cast<int>(selected_finish_bin_counts.size()))
            {
                selected_finish_bin_counts[candidate.finish_bin] += 1;
            }
        }
        for (int bin = 0;
             bin < static_cast<int>(selected_pickup_bin_counts.size());
             ++bin)
        {
            const int count = selected_pickup_bin_counts[bin];
            if (count <= 0)
                continue;
            structural_selected_pickup_unique_bins += 1;
            if (count > structural_selected_pickup_max_count)
            {
                structural_selected_pickup_max_count = count;
                structural_selected_pickup_max_bin = bin;
            }
        }
        for (int bin = 0;
             bin < static_cast<int>(selected_finish_bin_counts.size());
             ++bin)
        {
            const int count = selected_finish_bin_counts[bin];
            if (count <= 0)
                continue;
            structural_selected_finish_unique_bins += 1;
            if (count > structural_selected_finish_max_count)
            {
                structural_selected_finish_max_count = count;
                structural_selected_finish_max_bin = bin;
            }
        }

        const int structural_hot_threshold =
            std::max(
                structural_hot_min_selected,
                static_cast<int>(
                    (static_cast<long long>(kept) *
                         structural_hot_min_pct +
                     99) /
                    100));
        IronCompletionStructuralState& structural_state =
            iron_completion_structural_state[&env];
        if (structural_selected_pickup_max_bin >= 0 &&
            structural_selected_pickup_max_count >= structural_hot_threshold)
        {
            if (structural_state.pickup_hot_bin ==
                structural_selected_pickup_max_bin)
            {
                structural_state.pickup_hot_streak += 1;
            }
            else
            {
                structural_state.pickup_hot_bin =
                    structural_selected_pickup_max_bin;
                structural_state.pickup_hot_streak = 1;
            }
        }
        else
        {
            structural_state.pickup_hot_bin = -1;
            structural_state.pickup_hot_streak = 0;
        }
        if (structural_selected_finish_max_bin >= 0 &&
            structural_selected_finish_max_count >= structural_hot_threshold)
        {
            if (structural_state.finish_hot_bin ==
                structural_selected_finish_max_bin)
            {
                structural_state.finish_hot_streak += 1;
            }
            else
            {
                structural_state.finish_hot_bin =
                    structural_selected_finish_max_bin;
                structural_state.finish_hot_streak = 1;
            }
        }
        else
        {
            structural_state.finish_hot_bin = -1;
            structural_state.finish_hot_streak = 0;
        }

        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_selected_pickup_unique_bins",
            structural_selected_pickup_unique_bins);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_selected_finish_unique_bins",
            structural_selected_finish_unique_bins);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_selected_pickup_max_count",
            structural_selected_pickup_max_count);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_selected_finish_max_count",
            structural_selected_finish_max_count);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_pickup_hot_streak",
            structural_state.pickup_hot_streak);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_finish_hot_streak",
            structural_state.finish_hot_streak);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_selected_pickup_cost_sum",
            static_cast<int>(std::min<long long>(
                structural_selected_pickup_cost_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_selected_remaining_cost_sum",
            static_cast<int>(std::min<long long>(
                structural_selected_remaining_cost_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_pickup_penalty_sum",
            static_cast<int>(std::min<long long>(
                structural_pickup_penalty_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_finish_penalty_sum",
            static_cast<int>(std::min<long long>(
                structural_finish_penalty_sum,
                std::numeric_limits<int>::max())));

        if (structural_diagnostics_requested)
        {
            const int interval =
                huge_instance_completion_structural_diagnostics_interval(env);
            if (now % interval == 0 &&
                structural_state.last_diagnostics_timestep != now)
            {
                structural_state.last_diagnostics_timestep = now;
                std::cout << "[LORR_IRON_COMPLETION_STRUCTURE]"
                          << " timestep=" << now
                          << " tasks=" << static_cast<int>(candidates.size())
                          << " kept=" << kept
                          << " pickup_hot_bin="
                          << structural_selected_pickup_max_bin
                          << " pickup_hot_count="
                          << structural_selected_pickup_max_count
                          << " pickup_unique_bins="
                          << structural_selected_pickup_unique_bins
                          << " pickup_streak="
                          << structural_state.pickup_hot_streak
                          << " finish_hot_bin="
                          << structural_selected_finish_max_bin
                          << " finish_hot_count="
                          << structural_selected_finish_max_count
                          << " finish_unique_bins="
                          << structural_selected_finish_unique_bins
                          << " finish_streak="
                          << structural_state.finish_hot_streak
                          << " avg_selected_rank="
                          << (selected_candidate_indices.empty()
                                  ? 0
                                  : static_cast<int>(
                                        structural_selected_rank_sum /
                                        static_cast<long long>(
                                            selected_candidate_indices.size())))
                          << " avg_pickup_cost="
                          << (selected_candidate_indices.empty()
                                  ? 0
                                  : static_cast<int>(
                                        structural_selected_pickup_cost_sum /
                                        static_cast<long long>(
                                            selected_candidate_indices.size())))
                          << " avg_remaining_cost="
                          << (selected_candidate_indices.empty()
                                  ? 0
                                  : static_cast<int>(
                                        structural_selected_remaining_cost_sum /
                                        static_cast<long long>(
                                            selected_candidate_indices.size())))
                          << " hot_threshold="
                          << structural_hot_threshold
                          << " pickup_filter="
                          << (structural_pickup_filter_enabled ? 1 : 0)
                          << " finish_filter="
                          << (structural_finish_filter_enabled ? 1 : 0)
                          << " pickup_penalty_candidates="
                          << structural_pickup_penalty_candidates
                          << " finish_penalty_candidates="
                          << structural_finish_penalty_candidates
                          << " pickup_penalty_sum="
                          << structural_pickup_penalty_sum
                          << " finish_penalty_sum="
                          << structural_finish_penalty_sum
                          << std::endl;
            }
        }
    }

    LORR_PROFILE_COUNT("combined.scheduler.huge_instance_completion_candidate_selection_enabled");
    LORR_PROFILE_ADD(
        "combined.scheduler.huge_instance_completion_candidate_selection_tasks",
        static_cast<int>(candidates.size()));
    LORR_PROFILE_ADD(
        "combined.scheduler.huge_instance_completion_candidate_selection_kept",
        kept);
    if (conversion_reserve_requested)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_completion_conversion_reserve_requested");
        if (conversion_reserve_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_conversion_reserve_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_conversion_reserve_desired",
            conversion_reserve_desired);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_conversion_reserve_available",
            conversion_reserve_available);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_conversion_reserve_preferred_before",
            conversion_reserve_preferred_before);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_conversion_reserve_preferred_after",
            conversion_reserve_preferred_after);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_conversion_reserve_replacements",
            conversion_reserve_replacements);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_conversion_reserve_pct",
            conversion_reserve_pct);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_conversion_reserve_max_bucket",
            conversion_reserve_max_bucket);
        if (iron_completion_conversion_reserve_stdout_enabled(env) &&
            now % iron_completion_conversion_emit_interval(env) == 0)
        {
            std::cout << "[LORR_IRON_COMPLETION_CONVERSION_RESERVE]"
                      << " timestep=" << now
                      << " enabled=" << (conversion_reserve_enabled ? 1 : 0)
                      << " kept=" << kept
                      << " desired=" << conversion_reserve_desired
                      << " available=" << conversion_reserve_available
                      << " preferred_before="
                      << conversion_reserve_preferred_before
                      << " preferred_after="
                      << conversion_reserve_preferred_after
                      << " replacements="
                      << conversion_reserve_replacements
                      << " reserve_pct=" << conversion_reserve_pct
                      << " max_bucket=" << conversion_reserve_max_bucket
                      << std::endl;
        }
    }
    if (phase_quota_requested)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_completion_phase_quota_requested");
        if (phase_quota_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_phase_quota_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_active",
            phase_quota_active);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_final_leg",
            phase_quota_final_leg);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_long_final_leg",
            phase_quota_long_final_leg);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_near_available",
            phase_quota_near_available);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_far_available",
            phase_quota_far_available);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_near_kept",
            phase_quota_near_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_far_kept",
            phase_quota_far_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_fill_kept",
            phase_quota_fill_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_near_pct",
            phase_quota_near_pct);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_phase_quota_fill_enabled",
            phase_quota_fill_enabled ? 1 : 0);
        if (iron_completion_phase_quota_stdout_enabled(env) &&
            now % iron_completion_conversion_emit_interval(env) == 0)
        {
            std::cout << "[LORR_IRON_COMPLETION_PHASE_QUOTA]"
                      << " timestep=" << now
                      << " enabled=" << (phase_quota_enabled ? 1 : 0)
                      << " active=" << phase_quota_active
                      << " final_leg=" << phase_quota_final_leg
                      << " long_final_leg=" << phase_quota_long_final_leg
                      << " kept=" << kept
                      << " near_available=" << phase_quota_near_available
                      << " far_available=" << phase_quota_far_available
                      << " near_kept=" << phase_quota_near_kept
                      << " far_kept=" << phase_quota_far_kept
                      << " fill_kept=" << phase_quota_fill_kept
                      << " fill_enabled="
                      << (phase_quota_fill_enabled ? 1 : 0)
                      << " min_active=" << phase_quota_min_active
                      << " min_final_pct="
                      << phase_quota_min_final_leg_pct
                      << " near_max_total_bucket="
                      << phase_quota_near_max_total_bucket
                      << " near_max_remaining_bucket="
                      << phase_quota_near_max_remaining_bucket
                      << " near_pct=" << phase_quota_near_pct
                      << std::endl;
        }
    }
    if (assignment_bucket_gate_requested)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_completion_assignment_bucket_gate_requested");
        if (assignment_bucket_gate_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_assignment_bucket_gate_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_preferred_available",
            assignment_bucket_gate_preferred_available);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_long_available",
            assignment_bucket_gate_long_available);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_preferred_kept",
            assignment_bucket_gate_preferred_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_long_kept",
            assignment_bucket_gate_long_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_fill_kept",
            assignment_bucket_gate_fill_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_max_total_bucket",
            assignment_bucket_gate_max_total_bucket);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_max_remaining_bucket",
            assignment_bucket_gate_max_remaining_bucket);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_long_reserve_pct",
            assignment_bucket_gate_long_reserve_pct);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_bucket4_reject_direction_mask",
            assignment_bucket_gate_bucket4_reject_direction_mask);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_bucket4_direction_rejected_available",
            assignment_bucket_gate_bucket4_direction_rejected_available);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_bucket4_direction_rejected_kept",
            assignment_bucket_gate_bucket4_direction_rejected_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_bucket4_max_total_cost",
            assignment_bucket_gate_bucket4_max_total_cost);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_bucket4_max_remaining_cost",
            assignment_bucket_gate_bucket4_max_remaining_cost);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_bucket4_raw_rejected_available",
            assignment_bucket_gate_bucket4_raw_rejected_available);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_assignment_bucket_gate_bucket4_raw_rejected_kept",
            assignment_bucket_gate_bucket4_raw_rejected_kept);
        if (iron_completion_assignment_bucket_gate_stdout_enabled(env) &&
            now % iron_completion_conversion_emit_interval(env) == 0)
        {
            std::cout << "[LORR_IRON_ASSIGNMENT_BUCKET_GATE]"
                      << " timestep=" << now
                      << " enabled=" << (assignment_bucket_gate_enabled ? 1 : 0)
                      << " kept=" << kept
                      << " preferred_available="
                      << assignment_bucket_gate_preferred_available
                      << " long_available="
                      << assignment_bucket_gate_long_available
                      << " preferred_kept="
                      << assignment_bucket_gate_preferred_kept
                      << " long_kept=" << assignment_bucket_gate_long_kept
                      << " fill_kept=" << assignment_bucket_gate_fill_kept
                      << " max_total_bucket="
                      << assignment_bucket_gate_max_total_bucket
                      << " max_remaining_bucket="
                      << assignment_bucket_gate_max_remaining_bucket
                      << " long_reserve_pct="
                      << assignment_bucket_gate_long_reserve_pct
                      << " bucket4_reject_direction_mask="
                      << assignment_bucket_gate_bucket4_reject_direction_mask
                      << " bucket4_direction_rejected_available="
                      << assignment_bucket_gate_bucket4_direction_rejected_available
                      << " bucket4_direction_rejected_kept="
                      << assignment_bucket_gate_bucket4_direction_rejected_kept
                      << " bucket4_max_total_cost="
                      << assignment_bucket_gate_bucket4_max_total_cost
                      << " bucket4_max_remaining_cost="
                      << assignment_bucket_gate_bucket4_max_remaining_cost
                      << " bucket4_raw_rejected_available="
                      << assignment_bucket_gate_bucket4_raw_rejected_available
                      << " bucket4_raw_rejected_kept="
                      << assignment_bucket_gate_bucket4_raw_rejected_kept
                      << std::endl;
        }
    }
    if (bucket4_raw_score_requested)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_completion_bucket4_raw_score_requested");
        if (bucket4_raw_score_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_bucket4_raw_score_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_bucket4_raw_score_candidates",
            bucket4_raw_score_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_bucket4_raw_score_penalty_sum",
            bucket4_raw_score_penalty_sum);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_bucket4_raw_score_max_total_cost",
            bucket4_raw_score_max_total_cost);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_bucket4_raw_score_max_remaining_cost",
            bucket4_raw_score_max_remaining_cost);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_bucket4_raw_score_weight",
            bucket4_raw_score_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_bucket4_raw_score_divisor",
            bucket4_raw_score_divisor);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_bucket4_raw_score_max_penalty",
            bucket4_raw_score_max_penalty);
    }
    if (horizon_fit_reserve_requested)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_completion_horizon_fit_reserve_requested");
        if (horizon_fit_reserve_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_horizon_fit_reserve_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_horizon_fit_reserve_available",
            horizon_fit_available);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_horizon_fit_reserve_kept",
            horizon_fit_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_horizon_fit_reserve_fill_kept",
            horizon_fit_fill_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_horizon_fit_reserve_threshold",
            horizon_fit_threshold);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_horizon_fit_reserve_pct",
            horizon_fit_reserve_pct);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_horizon_fit_reserve_slack",
            horizon_fit_reserve_slack);
        if (iron_completion_horizon_fit_reserve_stdout_enabled(env) &&
            now % iron_completion_conversion_emit_interval(env) == 0)
        {
            std::cout << "[LORR_IRON_HORIZON_FIT_RESERVE]"
                      << " timestep=" << now
                      << " enabled=" << (horizon_fit_reserve_enabled ? 1 : 0)
                      << " kept=" << kept
                      << " available=" << horizon_fit_available
                      << " horizon_fit_kept=" << horizon_fit_kept
                      << " fill_kept=" << horizon_fit_fill_kept
                      << " threshold=" << horizon_fit_threshold
                      << " reserve_pct=" << horizon_fit_reserve_pct
                      << " slack=" << horizon_fit_reserve_slack
                      << " simulation_limit=" << horizon_fit_simulation_limit
                      << std::endl;
        }
    }
    LORR_PROFILE_ADD(
        "combined.scheduler.huge_instance_completion_candidate_selection_pickup_cost_sum",
        pickup_cost_sum);
    LORR_PROFILE_ADD(
        "combined.scheduler.huge_instance_completion_candidate_selection_remaining_cost_sum",
        remaining_cost_sum);
    if (congestion_aware)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.huge_instance_completion_congestion_aware_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_candidate_selection_congestion_penalty_sum",
            congestion_penalty_sum);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_candidate_selection_score_sum",
            selection_score_sum);
    }
    if (iron_weighted_score_enabled)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_completion_weighted_score_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_weighted_score_pickup_weight",
            pickup_cost_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_weighted_score_remaining_weight",
            remaining_cost_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_weighted_score_sum",
            static_cast<int>(std::min<long long>(
                selection_score_sum,
                std::numeric_limits<int>::max())));
    }
    if (finish_diversity_enabled)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.huge_instance_completion_finish_diversity_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_finish_diversity_reserve_budget",
            finish_diversity_reserve_budget);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_finish_diversity_kept",
            finish_diversity_kept);
    }
    if (route_direction_reserve_requested)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_completion_route_direction_reserve_requested");
        if (route_direction_reserve_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_route_direction_reserve_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_route_direction_reserve_budget",
            route_direction_reserve_budget);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_route_direction_reserve_kept",
            route_direction_reserve_kept);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_route_direction_reserve_available",
            route_direction_reserve_available);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_route_direction_reserve_skipped_bin_cap",
            route_direction_reserve_skipped_bin_cap);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_route_direction_reserve_pct",
            route_direction_reserve_pct);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_route_direction_reserve_max_per_bin",
            route_direction_reserve_max_per_bin);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_route_direction_reserve_min_remaining",
            route_direction_reserve_min_remaining);
        if (scheduler_benchmark_diag_enabled())
        {
            std::cout << "[LORR_IRON_COMPLETION_ROUTE_DIRECTION_RESERVE]"
                      << " timestep=" << now
                      << " enabled=" << (route_direction_reserve_enabled ? 1 : 0)
                      << " kept=" << kept
                      << " reserve_budget=" << route_direction_reserve_budget
                      << " reserve_kept=" << route_direction_reserve_kept
                      << " available=" << route_direction_reserve_available
                      << " skipped_bin_cap="
                      << route_direction_reserve_skipped_bin_cap
                      << " reserve_pct=" << route_direction_reserve_pct
                      << " max_per_bin="
                      << route_direction_reserve_max_per_bin
                      << " min_remaining="
                      << route_direction_reserve_min_remaining
                      << std::endl;
        }
    }
    if (pairing_credit_enabled)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.huge_instance_completion_pairing_credit_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_pairing_agent_count_sum",
            pairing_agent_count_sum);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_pairing_credit_sum",
            pairing_credit_sum);
    }
    if (pickup_density_penalty_enabled)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.huge_instance_completion_pickup_density_penalty_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_pickup_density_penalty_sum",
            static_cast<int>(std::min<long long>(
                pickup_density_penalty_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_pickup_density_penalty_weight",
            pickup_density_penalty_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_pickup_density_credit_weight",
            pickup_density_credit_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_pickup_density_penalty_free_count",
            pickup_density_penalty_free_count);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_pickup_density_start_timestep",
            pickup_density_start_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_pickup_density_end_timestep",
            pickup_density_end_timestep);
    }
    if (late_old_long_penalty_enabled)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_completion_late_old_long_penalty_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_old_long_penalty_candidates",
            late_old_long_penalty_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_old_long_penalty_sum",
            static_cast<int>(std::min<long long>(
                late_old_long_penalty_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_old_long_penalty_weight",
            late_old_long_penalty_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_old_long_penalty_min_age",
            late_old_long_penalty_min_age);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_old_long_penalty_min_remaining",
            late_old_long_penalty_min_remaining);
    }
    if (active_set_turnover_requested)
    {
        if (active_set_turnover_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_active_set_turnover_score_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_active_set_turnover_active_assignments",
            active_set_turnover_active_assignments);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_active_set_turnover_final_leg",
            active_set_turnover_final_leg);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_active_set_turnover_long_final_leg",
            active_set_turnover_long_final_leg);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_active_set_turnover_penalty_candidates",
            active_set_turnover_penalty_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_active_set_turnover_penalty_sum",
            static_cast<int>(std::min<long long>(
                active_set_turnover_penalty_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_active_set_turnover_min_remaining",
            active_set_turnover_min_remaining);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_active_set_turnover_weight",
            active_set_turnover_weight);
        if (iron_completion_active_set_turnover_score_stdout_enabled(env) &&
            now %
                    iron_completion_active_set_turnover_score_stdout_interval(
                        env) ==
                0)
        {
            std::cout << "[LORR_IRON_COMPLETION_ACTIVE_SET_TURNOVER]"
                      << " timestep=" << now
                      << " enabled=" << (active_set_turnover_enabled ? 1 : 0)
                      << " active=" << active_set_turnover_active_assignments
                      << " final_leg=" << active_set_turnover_final_leg
                      << " long_final_leg="
                      << active_set_turnover_long_final_leg
                      << " min_active=" << active_set_turnover_min_active
                      << " min_final_pct="
                      << active_set_turnover_min_final_leg_pct
                      << " min_remaining="
                      << active_set_turnover_min_remaining
                      << " penalty_candidates="
                      << active_set_turnover_penalty_candidates
                      << " penalty_sum="
                      << active_set_turnover_penalty_sum
                      << " weight=" << active_set_turnover_weight
                      << " divisor=" << active_set_turnover_divisor
                      << " max_penalty="
                      << active_set_turnover_max_penalty
                      << std::endl;
        }
    }
    if (executable_pickup_score_enabled || executable_pickup_score_requested)
    {
        if (executable_pickup_score_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_executable_pickup_score_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_executable_pickup_score_evaluated",
            static_cast<int>(std::min<long long>(
                executable_pickup_stats.evaluated,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_executable_pickup_score_adjustment_sum",
            static_cast<int>(std::max<long long>(
                std::numeric_limits<int>::min(),
                std::min<long long>(
                    executable_pickup_adjustment_sum,
                    std::numeric_limits<int>::max()))));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_executable_pickup_score_forward_ready",
            executable_pickup_stats.forward_ready);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_executable_pickup_score_turn_needed",
            executable_pickup_stats.turn_needed);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_executable_pickup_score_uturn_needed",
            executable_pickup_stats.uturn_needed);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_executable_pickup_score_blocked",
            executable_pickup_stats.blocked);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_executable_pickup_score_no_progress",
            executable_pickup_stats.no_progress);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_executable_pickup_score_binned_hits",
            executable_pickup_region_stats.binned_hits);
    }
    if (finishability_penalty_enabled || finishability_penalty_requested)
    {
        if (finishability_penalty_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_finishability_penalty_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_finishability_penalty_candidates",
            finishability_penalty_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_finishability_penalty_sum",
            static_cast<int>(std::min<long long>(
                finishability_penalty_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_finishability_penalty_start_timestep",
            finishability_penalty_start_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_finishability_penalty_slack",
            finishability_penalty_slack);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_finishability_penalty_divisor",
            finishability_penalty_divisor);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_finishability_penalty_weight",
            finishability_penalty_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_finishability_penalty_max",
            finishability_penalty_max);
    }
    if (committed_pressure_enabled || committed_pressure_requested)
    {
        if (committed_pressure_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_committed_pressure_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_active_tasks",
            committed_pressure_bins.active_tasks);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_opened_tasks",
            committed_pressure_bins.opened_tasks);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_penalty_candidates",
            committed_pressure_penalty_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_penalty_sum",
            static_cast<int>(std::min<long long>(
                committed_pressure_penalty_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_pickup_sum",
            static_cast<int>(std::min<long long>(
                committed_pickup_pressure_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_finish_sum",
            static_cast<int>(std::min<long long>(
                committed_finish_pressure_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_agent_sum",
            static_cast<int>(std::min<long long>(
                committed_agent_pressure_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_start_timestep",
            committed_pressure_start_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_bin_size",
            committed_pressure_bin_size);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_pickup_weight",
            committed_pressure_pickup_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_finish_weight",
            committed_pressure_finish_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_agent_weight",
            committed_pressure_agent_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_divisor",
            committed_pressure_divisor);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_committed_pressure_max_penalty",
            committed_pressure_max_penalty);
    }
    if (final_leg_finish_pressure_requested)
    {
        if (final_leg_finish_pressure_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_final_leg_finish_pressure_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_final_leg_tasks",
            committed_pressure_bins.final_leg_tasks);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_max_bin",
            huge_completion_max_bin_count(
                committed_pressure_bins.final_leg_finish_counts));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_sum",
            static_cast<int>(std::min<long long>(
                final_leg_finish_pressure_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_penalty_candidates",
            final_leg_finish_pressure_penalty_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_penalty_sum",
            static_cast<int>(std::min<long long>(
                final_leg_finish_pressure_penalty_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_min_active",
            final_leg_finish_pressure_min_active);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_min_remaining",
            final_leg_finish_pressure_min_remaining);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_weight",
            final_leg_finish_pressure_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_divisor",
            final_leg_finish_pressure_divisor);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_final_leg_finish_pressure_max_penalty",
            final_leg_finish_pressure_max_penalty);
        if (iron_completion_final_leg_finish_pressure_stdout_enabled(env) &&
            now %
                    iron_completion_final_leg_finish_pressure_stdout_interval(
                        env) ==
                0)
        {
            std::cout
                << "[LORR_IRON_COMPLETION_FINAL_LEG_FINISH_PRESSURE]"
                << " timestep=" << now
                << " enabled=" << (final_leg_finish_pressure_enabled ? 1 : 0)
                << " tasks=" << static_cast<int>(candidates.size())
                << " kept=" << kept
                << " active=" << committed_pressure_bins.active_tasks
                << " final_leg=" << committed_pressure_bins.final_leg_tasks
                << " max_bin="
                << huge_completion_max_bin_count(
                       committed_pressure_bins.final_leg_finish_counts)
                << " pressure_sum=" << final_leg_finish_pressure_sum
                << " penalty_candidates="
                << final_leg_finish_pressure_penalty_candidates
                << " penalty_sum="
                << final_leg_finish_pressure_penalty_sum
                << " min_active="
                << final_leg_finish_pressure_min_active
                << " min_remaining="
                << final_leg_finish_pressure_min_remaining
                << " weight=" << final_leg_finish_pressure_weight
                << " divisor=" << final_leg_finish_pressure_divisor
                << " max_penalty="
                << final_leg_finish_pressure_max_penalty
                << std::endl;
        }
    }
    if (late_age_credit_enabled || late_age_credit_requested)
    {
        if (late_age_credit_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_late_age_credit_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_age_credit_tasks",
            late_age_credit_tasks);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_age_credit_sum",
            static_cast<int>(std::min<long long>(
                late_age_credit_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_age_credit_start_timestep",
            late_age_credit_start_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_age_credit_end_timestep",
            late_age_credit_end_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_age_credit_divisor",
            late_age_credit_divisor);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_late_age_credit_max",
            late_age_credit_max);
    }
    if (structural_pickup_filter_enabled ||
        structural_finish_filter_enabled ||
        structural_diagnostics_requested)
    {
        if (structural_pickup_filter_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_structural_pickup_filter_enabled");
        }
        if (structural_finish_filter_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_completion_structural_finish_filter_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_pickup_penalty_candidates",
            structural_pickup_penalty_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_finish_penalty_candidates",
            structural_finish_penalty_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_filter_streak_threshold",
            structural_streak_threshold);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_filter_hot_min_pct",
            structural_hot_min_pct);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_completion_structural_filter_hot_min_selected",
            structural_hot_min_selected);
    }
    if (iron_congestion_task_score_enabled ||
        iron_congestion_diagnostics_requested)
    {
        if (iron_congestion_task_score_enabled)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.iron_congestion_task_score_enabled");
        }
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_pickup_agent_sum",
            static_cast<int>(std::min<long long>(
                iron_pickup_agent_congestion_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_pickup_task_sum",
            static_cast<int>(std::min<long long>(
                iron_pickup_task_congestion_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_finish_agent_sum",
            static_cast<int>(std::min<long long>(
                iron_finish_agent_congestion_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_free_agent_supply_sum",
            static_cast<int>(std::min<long long>(
                iron_free_agent_supply_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_score_adjustment_sum",
            static_cast<int>(std::max<long long>(
                std::numeric_limits<int>::min(),
                std::min<long long>(
                    iron_congestion_adjustment_sum,
                    std::numeric_limits<int>::max()))));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_max_agent_bin",
            huge_completion_max_bin_count(congestion_bins.agent_counts));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_max_task_frontier_bin",
            huge_completion_max_bin_count(congestion_bins.task_frontier_counts));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_max_free_agent_bin",
            huge_completion_max_free_agent_bin_count(agent_bins));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_start_timestep",
            iron_congestion_start_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_congestion_end_timestep",
            iron_congestion_end_timestep);
    }
    if (iron_congestion_diagnostics_requested)
    {
        const int interval =
            huge_instance_iron_congestion_diagnostics_interval(env);
        int& last_timestep = iron_congestion_diagnostics_last_timestep[&env];
        if (now % interval == 0 && last_timestep != now)
        {
            last_timestep = now;
            std::cout << "[LORR_IRON_CONGESTION_SCHEDULER]"
                      << " timestep=" << now
                      << " tasks=" << static_cast<int>(candidates.size())
                      << " kept=" << kept
                      << " free_agents=" << static_cast<int>(free_agent_ids.size())
                      << " score_enabled="
                      << (iron_congestion_task_score_enabled ? 1 : 0)
                      << " pickup_agent_sum="
                      << iron_pickup_agent_congestion_sum
                      << " pickup_task_sum="
                      << iron_pickup_task_congestion_sum
                      << " finish_agent_sum="
                      << iron_finish_agent_congestion_sum
                      << " free_agent_supply_sum="
                      << iron_free_agent_supply_sum
                      << " adjustment_sum="
                      << iron_congestion_adjustment_sum
                      << " max_agent_bin="
                      << huge_completion_max_bin_count(
                             congestion_bins.agent_counts)
                      << " max_task_bin="
                      << huge_completion_max_bin_count(
                             congestion_bins.task_frontier_counts)
                      << " max_free_agent_bin="
                      << huge_completion_max_free_agent_bin_count(agent_bins)
                      << " divisor=" << iron_congestion_divisor
                      << " max_adjustment="
                      << iron_congestion_max_adjustment
                      << std::endl;
        }
    }
    if (guided_refine_requested)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.huge_instance_completion_guided_refine_requested");
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_refine_start_timestep",
            guided_refine_start_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_refine_end_timestep",
            guided_refine_end_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_refine_candidates",
            guided_refine_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_refine_targets",
            guided_refine_targets);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_refine_cost_updates",
            guided_refine_cost_updates);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_refine_pickup_cost_sum",
            static_cast<int>(std::min<long long>(
                guided_refine_pickup_cost_sum,
                std::numeric_limits<int>::max())));
    }
    if (guided_reject_requested)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.huge_instance_completion_guided_reject_requested");
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_reject_start_timestep",
            guided_reject_start_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_reject_end_timestep",
            guided_reject_end_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_reject_candidates",
            guided_reject_candidates);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_reject_targets",
            guided_reject_targets);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_reject_cost_updates",
            guided_reject_cost_updates);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_reject_count",
            guided_reject_count);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_probe_agents",
            guided_probe_agents);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_reject_pickup_cost_sum",
            static_cast<int>(std::min<long long>(
                guided_reject_pickup_cost_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_completion_guided_reject_delta_sum",
            static_cast<int>(std::min<long long>(
                guided_reject_delta_sum,
                std::numeric_limits<int>::max())));
    }
    if (scheduler_benchmark_diag_enabled())
    {
        std::cout << "[LORR_HUGE_COMPLETION_SCHEDULER]"
                  << " invocations=1"
                  << " tasks=" << static_cast<int>(candidates.size())
                  << " kept=" << kept
                  << " congestion_aware_invocations="
                  << (congestion_aware ? 1 : 0)
                  << " pickup_cost_sum=" << pickup_cost_sum
                  << " remaining_cost_sum=" << remaining_cost_sum
                  << " congestion_penalty_sum=" << congestion_penalty_sum
                  << " pairing_agent_count_sum=" << pairing_agent_count_sum
                  << " pairing_credit_sum=" << pairing_credit_sum
                  << " selection_score_sum=" << selection_score_sum
                  << " weighted_score="
                  << (iron_weighted_score_enabled ? 1 : 0)
                  << " pickup_weight=" << pickup_cost_weight
                  << " remaining_weight=" << remaining_cost_weight
                  << " structural_pickup_filter="
                  << (structural_pickup_filter_enabled ? 1 : 0)
                  << " structural_finish_filter="
                  << (structural_finish_filter_enabled ? 1 : 0)
                  << " structural_pickup_hot_bin="
                  << structural_selected_pickup_max_bin
                  << " structural_pickup_hot_count="
                  << structural_selected_pickup_max_count
                  << " structural_finish_hot_bin="
                  << structural_selected_finish_max_bin
                  << " structural_finish_hot_count="
                  << structural_selected_finish_max_count
                  << " structural_pickup_penalty_candidates="
                  << structural_pickup_penalty_candidates
                  << " structural_finish_penalty_candidates="
                  << structural_finish_penalty_candidates
                  << " committed_pressure_requested="
                  << (committed_pressure_requested ? 1 : 0)
                  << " committed_pressure_enabled="
                  << (committed_pressure_enabled ? 1 : 0)
                  << " committed_pressure_active_tasks="
                  << committed_pressure_bins.active_tasks
                  << " committed_pressure_opened_tasks="
                  << committed_pressure_bins.opened_tasks
                  << " committed_pressure_penalty_candidates="
                  << committed_pressure_penalty_candidates
                  << " committed_pressure_penalty_sum="
                  << committed_pressure_penalty_sum
                  << " committed_pickup_pressure_sum="
                  << committed_pickup_pressure_sum
                  << " committed_finish_pressure_sum="
                  << committed_finish_pressure_sum
                  << " committed_agent_pressure_sum="
                  << committed_agent_pressure_sum
                  << " final_leg_finish_pressure_requested="
                  << (final_leg_finish_pressure_requested ? 1 : 0)
                  << " final_leg_finish_pressure_enabled="
                  << (final_leg_finish_pressure_enabled ? 1 : 0)
                  << " final_leg_finish_pressure_final_leg_tasks="
                  << committed_pressure_bins.final_leg_tasks
                  << " final_leg_finish_pressure_penalty_candidates="
                  << final_leg_finish_pressure_penalty_candidates
                  << " final_leg_finish_pressure_penalty_sum="
                  << final_leg_finish_pressure_penalty_sum
                  << " guided_refine_requested="
                  << (guided_refine_requested ? 1 : 0)
                  << " guided_refine_candidates="
                  << guided_refine_candidates
                  << " guided_refine_targets=" << guided_refine_targets
                  << " guided_refine_cost_updates="
                  << guided_refine_cost_updates
                  << " guided_refine_pickup_cost_sum="
                  << guided_refine_pickup_cost_sum
                  << " guided_reject_requested="
                  << (guided_reject_requested ? 1 : 0)
                  << " guided_reject_candidates="
                  << guided_reject_candidates
                  << " guided_reject_targets=" << guided_reject_targets
                  << " guided_reject_cost_updates="
                  << guided_reject_cost_updates
                  << " guided_reject_count=" << guided_reject_count
                  << " guided_probe_agents=" << guided_probe_agents
                  << " guided_reject_pickup_cost_sum="
                  << guided_reject_pickup_cost_sum
                  << " guided_reject_delta_sum="
                  << guided_reject_delta_sum
                  << std::endl;
    }
}

void assign_from_candidates(
    const std::vector<CandidateEdge>& candidates,
    std::vector<int>& proposed_schedule,
    std::unordered_set<int>& remaining_agents,
    std::unordered_set<int>& remaining_tasks)
{
    for (const CandidateEdge& edge : candidates)
    {
        if (remaining_agents.count(edge.agent_id) == 0 || remaining_tasks.count(edge.task_id) == 0)
            continue;
        proposed_schedule[edge.agent_id] = edge.task_id;
        remaining_agents.erase(edge.agent_id);
        remaining_tasks.erase(edge.task_id);
    }
}

std::vector<CandidateEdge> assign_from_candidates_collect(
    const std::vector<CandidateEdge>& candidates,
    std::vector<int>& proposed_schedule,
    std::unordered_set<int>& remaining_agents,
    std::unordered_set<int>& remaining_tasks)
{
    std::vector<CandidateEdge> selected;
    for (const CandidateEdge& edge : candidates)
    {
        if (remaining_agents.count(edge.agent_id) == 0 ||
            remaining_tasks.count(edge.task_id) == 0)
        {
            continue;
        }
        proposed_schedule[edge.agent_id] = edge.task_id;
        remaining_agents.erase(edge.agent_id);
        remaining_tasks.erase(edge.task_id);
        selected.push_back(edge);
    }
    return selected;
}

int task_portal_key_for_edge(
    const CandidateEdge& edge,
    const std::unordered_map<int, int>& task_to_index,
    const std::vector<int>& task_portal_keys)
{
    const auto it = task_to_index.find(edge.task_id);
    if (it == task_to_index.end())
        return -1;
    const int index = it->second;
    if (index < 0 || index >= static_cast<int>(task_portal_keys.size()))
        return -1;
    return task_portal_keys[static_cast<std::size_t>(index)];
}

void repair_room_portal_duplicate_assignments(
    const std::vector<CandidateEdge>& candidates,
    std::vector<CandidateEdge>& selected,
    std::vector<int>& proposed_schedule,
    std::unordered_set<int>& remaining_tasks,
    const std::unordered_map<int, int>& task_to_index,
    const std::vector<int>& task_portal_keys,
    int max_delta,
    int max_swaps)
{
    if (max_delta < 0 || max_swaps <= 0 || selected.empty())
        return;

    std::unordered_map<int, int> selected_portal_counts;
    for (const CandidateEdge& edge : selected)
    {
        const int portal_key =
            task_portal_key_for_edge(edge, task_to_index, task_portal_keys);
        if (portal_key >= 0)
            selected_portal_counts[portal_key] += 1;
    }

    int swaps = 0;
    int candidates_checked = 0;
    for (CandidateEdge& edge : selected)
    {
        if (swaps >= max_swaps)
            break;

        const int portal_key =
            task_portal_key_for_edge(edge, task_to_index, task_portal_keys);
        if (portal_key < 0 || selected_portal_counts[portal_key] <= 1)
            continue;

        for (const CandidateEdge& replacement : candidates)
        {
            if (replacement.agent_id != edge.agent_id ||
                replacement.task_id == edge.task_id ||
                remaining_tasks.count(replacement.task_id) == 0)
            {
                continue;
            }
            candidates_checked += 1;

            const int replacement_portal_key =
                task_portal_key_for_edge(
                    replacement,
                    task_to_index,
                    task_portal_keys);
            if (replacement_portal_key < 0 ||
                replacement_portal_key == portal_key ||
                selected_portal_counts[replacement_portal_key] > 0)
            {
                continue;
            }

            const int delta = replacement.lower_bound - edge.lower_bound;
            if (delta > max_delta)
                continue;

            proposed_schedule[edge.agent_id] = replacement.task_id;
            remaining_tasks.erase(replacement.task_id);
            remaining_tasks.insert(edge.task_id);
            selected_portal_counts[portal_key] -= 1;
            if (replacement_portal_key >= 0)
                selected_portal_counts[replacement_portal_key] += 1;
            edge = replacement;
            swaps += 1;
            break;
        }
    }

    if (swaps > 0)
    {
        LORR_PROFILE_COUNT("combined.scheduler.room_portal_repair_applied");
        LORR_PROFILE_ADD("combined.scheduler.room_portal_repair_swaps", swaps);
        LORR_PROFILE_ADD(
            "combined.scheduler.room_portal_repair_candidates_checked",
            candidates_checked);
    }
}

void assign_huge_instance_bounded(
    const SharedEnvironment& env,
    std::vector<int>& proposed_schedule,
    int assignment_budget)
{
    LORR_PROFILE_SCOPE("combined.scheduler.huge_instance_bounded_assignment");
    const int now = scheduler_observed_timestep(env);
    update_iron_assignment_conversion_samples(env, now);
    if (free_agents.empty() || free_tasks.empty())
        return;

    int budget = huge_instance_assignment_batch_cap(env);
    if (assignment_budget != std::numeric_limits<int>::max())
        budget = std::min(budget, assignment_budget);
    if (budget <= 0)
        return;

    std::vector<int> free_agent_ids(free_agents.begin(), free_agents.end());
    std::sort(free_agent_ids.begin(), free_agent_ids.end());
    std::vector<int> free_task_ids(free_tasks.begin(), free_tasks.end());
    std::sort(free_task_ids.begin(), free_task_ids.end(), [&](int lhs, int rhs) {
        const auto lhs_it = env.task_pool.find(lhs);
        const auto rhs_it = env.task_pool.find(rhs);
        const int lhs_revealed =
            lhs_it == env.task_pool.end() ? std::numeric_limits<int>::max()
                                          : lhs_it->second.t_revealed;
        const int rhs_revealed =
            rhs_it == env.task_pool.end() ? std::numeric_limits<int>::max()
                                          : rhs_it->second.t_revealed;
        if (lhs_revealed != rhs_revealed)
            return lhs_revealed < rhs_revealed;
        return lhs < rhs;
    });
    const int completion_candidate_tasks =
        static_cast<int>(free_task_ids.size());
    if (huge_instance_completion_candidate_selection_enabled(env))
    {
        select_huge_completion_candidates(
            env, proposed_schedule, free_agent_ids, free_task_ids, budget);
    }
    else if (static_cast<int>(free_task_ids.size()) > budget)
    {
        free_task_ids.resize(budget);
    }
    if (iron_long_run_rhythm_diagnostics_enabled(env))
    {
        IronLongRunRhythmState& rhythm =
            iron_long_run_rhythm_state(env);
        rhythm.completion_candidate_tasks += completion_candidate_tasks;
        rhythm.completion_candidate_kept +=
            static_cast<int>(free_task_ids.size());
    }

    std::vector<char> agent_available(env.num_of_agents, 0);
    for (int agent_id : free_agent_ids)
    {
        if (agent_id >= 0 && agent_id < env.num_of_agents)
            agent_available[agent_id] = 1;
    }

    const bool executable_slot_gate_requested =
        iron_assignment_executable_slot_gate_enabled(env);
    const int executable_slot_gate_start =
        executable_slot_gate_requested
            ? iron_assignment_executable_slot_gate_start_timestep(env)
            : 0;
    const int executable_slot_gate_end =
        executable_slot_gate_requested
            ? iron_assignment_executable_slot_gate_end_timestep(env)
            : 0;
    const bool executable_slot_gate_enabled =
        executable_slot_gate_requested &&
        now >= executable_slot_gate_start &&
        (executable_slot_gate_end <= 0 || now < executable_slot_gate_end);
    const int executable_blocked_penalty =
        executable_slot_gate_enabled
            ? iron_assignment_executable_slot_gate_blocked_penalty(env)
            : 0;
    const int executable_turn_penalty =
        executable_slot_gate_enabled
            ? iron_assignment_executable_slot_gate_turn_penalty(env)
            : 0;
    const int executable_uturn_penalty =
        executable_slot_gate_enabled
            ? iron_assignment_executable_slot_gate_uturn_penalty(env)
            : 0;
    const int executable_no_progress_penalty =
        executable_slot_gate_enabled
            ? iron_assignment_executable_slot_gate_no_progress_penalty(env)
            : 0;
    const int executable_forward_credit =
        executable_slot_gate_enabled
            ? iron_assignment_executable_slot_gate_forward_credit(env)
            : 0;
    std::unordered_set<int> occupied_locations;
    if (executable_slot_gate_enabled)
    {
        occupied_locations.reserve(env.curr_states.size() * 2 + 1);
        for (const State& state : env.curr_states)
            occupied_locations.insert(state.location);
    }
    IronAssignmentExecutableSlotStats executable_slot_stats;

    const bool region_limited_assignment =
        huge_instance_assignment_region_limited_enabled(env);
    const bool region_limited_fallback =
        huge_instance_assignment_region_limited_fallback_enabled(env);
    const int region_limited_max_radius_bins =
        huge_instance_assignment_region_limited_max_radius_bins(env);
    const HugeCompletionAgentBins region_agent_bins =
        region_limited_assignment
            ? build_huge_completion_agent_bins(env, free_agent_ids)
            : HugeCompletionAgentBins{};
    HugeAssignmentRegionStats region_stats;

    const bool assignment_diagnostics_requested =
        huge_instance_assignment_diagnostics_enabled(env);
    const int assignment_diagnostics_timestep =
        assignment_diagnostics_requested ? scheduler_observed_timestep(env) : 0;
    const int assignment_diagnostics_interval =
        assignment_diagnostics_requested
            ? huge_instance_assignment_diagnostics_interval(env)
            : 1;
    bool assignment_diagnostics_due = false;
    if (assignment_diagnostics_requested &&
        huge_instance_assignment_diagnostics_in_window(
            env, assignment_diagnostics_timestep))
    {
        int& last_timestep = iron_assignment_diagnostics_last_timestep[&env];
        if (last_timestep < 0 ||
            assignment_diagnostics_timestep - last_timestep >=
                assignment_diagnostics_interval)
        {
            assignment_diagnostics_due = true;
            last_timestep = assignment_diagnostics_timestep;
        }
    }
    HugeCompletionCongestionBins assignment_diagnostics_bins =
        assignment_diagnostics_due
            ? build_huge_completion_congestion_bins(
                  env,
                  huge_instance_completion_candidate_bin_size(env))
            : HugeCompletionCongestionBins{};
    std::unordered_map<int, int> assignment_target_bin_counts;
    std::unordered_map<int, int> assignment_agent_bin_counts;
    long long assignment_best_cost_sum = 0;
    int assignment_best_cost_max = 0;
    long long assignment_second_gap_sum = 0;
    int assignment_second_gap_max = 0;
    int assignment_second_gap_samples = 0;
    int assignment_far_128 = 0;
    int assignment_far_256 = 0;
    long long assignment_full_scan_checks = 0;

    int assigned = 0;
    for (int task_id : free_task_ids)
    {
        if (assigned >= budget)
            break;
        region_stats.tasks += 1;

        const auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end())
            continue;
        const int target = task_next_location(task_it->second);
        if (target < 0)
            continue;

        int best_agent = -1;
        int best_cost = std::numeric_limits<int>::max();
        int best_assignment_score = std::numeric_limits<int>::max();
        int second_best_cost = std::numeric_limits<int>::max();
        if (region_limited_assignment)
        {
            best_agent = nearest_binned_available_agent(
                env,
                region_agent_bins,
                agent_available,
                target,
                region_limited_max_radius_bins,
                best_cost,
                region_stats);
            best_assignment_score = best_cost;
        }

        if (best_agent < 0 && (!region_limited_assignment || region_limited_fallback))
        {
            if (region_limited_assignment)
                region_stats.fallbacks += 1;
            for (int agent_id : free_agent_ids)
            {
                region_stats.full_scan_agents += region_limited_assignment ? 1 : 0;
                if (assignment_diagnostics_due)
                    assignment_full_scan_checks += 1;
                if (agent_id < 0 || agent_id >= env.num_of_agents ||
                    !agent_available[agent_id] ||
                    agent_id >= static_cast<int>(env.curr_states.size()))
                {
                    continue;
                }
                const int cost =
                    manhattan_distance(env, env.curr_states[agent_id].location, target);
                int assignment_score = cost;
                if (executable_slot_gate_enabled)
                {
                    assignment_score =
                        clamp_score(
                            static_cast<long long>(cost) +
                            iron_assignment_executable_slot_adjustment(
                                env,
                                occupied_locations,
                                agent_id,
                                target,
                                executable_blocked_penalty,
                                executable_turn_penalty,
                                executable_uturn_penalty,
                                executable_no_progress_penalty,
                                executable_forward_credit,
                                executable_slot_stats));
                }
                if (assignment_score < best_assignment_score ||
                    (assignment_score == best_assignment_score &&
                     (cost < best_cost ||
                      (cost == best_cost &&
                     (best_agent < 0 || agent_id < best_agent)))
                    ))
                {
                    second_best_cost = best_cost;
                    best_cost = cost;
                    best_assignment_score = assignment_score;
                    best_agent = agent_id;
                }
                else if (cost < second_best_cost)
                {
                    second_best_cost = cost;
                }
            }
        }

        if (best_agent < 0)
            continue;

        if (assignment_diagnostics_due)
        {
            assignment_best_cost_sum += best_cost;
            assignment_best_cost_max =
                std::max(assignment_best_cost_max, best_cost);
            if (second_best_cost < std::numeric_limits<int>::max() / 4)
            {
                const int second_gap =
                    std::max(0, second_best_cost - best_cost);
                assignment_second_gap_sum += second_gap;
                assignment_second_gap_max =
                    std::max(assignment_second_gap_max, second_gap);
                assignment_second_gap_samples += 1;
            }
            if (best_cost >= 128)
                assignment_far_128 += 1;
            if (best_cost >= 256)
                assignment_far_256 += 1;
            if (env.cols > 0 &&
                target >= 0 &&
                target < static_cast<int>(env.map.size()))
            {
                const int target_bin =
                    huge_completion_bin_index(
                        assignment_diagnostics_bins,
                        target / env.cols,
                        target % env.cols);
                if (target_bin >= 0)
                    assignment_target_bin_counts[target_bin] += 1;
            }
            if (env.cols > 0 &&
                best_agent >= 0 &&
                best_agent < static_cast<int>(env.curr_states.size()))
            {
                const int agent_location = env.curr_states[best_agent].location;
                if (agent_location >= 0 &&
                    agent_location < static_cast<int>(env.map.size()))
                {
                    const int agent_bin =
                        huge_completion_bin_index(
                            assignment_diagnostics_bins,
                            agent_location / env.cols,
                            agent_location % env.cols);
                    if (agent_bin >= 0)
                        assignment_agent_bin_counts[agent_bin] += 1;
                }
            }
        }

        proposed_schedule[best_agent] = task_id;
        record_iron_assignment_conversion_sample(
            env,
            now,
            best_agent,
            task_id,
            task_it->second,
            best_cost);
        const int remaining_cost =
            estimate_task_remaining_manhattan_cost(env, task_it->second);
        CombinedTrackIronArchitecture::record_long_admission_owner(
            env,
            now,
            best_agent,
            task_id,
            best_cost,
            remaining_cost,
            clamp_cost_sum(best_cost, remaining_cost));
        CombinedTrackIronArchitecture::record_near_completion_owner(
            env,
            now,
            best_agent,
            task_id,
            best_cost,
            remaining_cost,
            clamp_cost_sum(best_cost, remaining_cost));
        CombinedTrackIronArchitecture::record_bucket4_raw_owner(
            env,
            now,
            best_agent,
            task_id,
            best_cost,
            remaining_cost,
            clamp_cost_sum(best_cost, remaining_cost));
        agent_available[best_agent] = 0;
        free_agents.erase(best_agent);
        free_tasks.erase(task_id);
        assigned += 1;
    }
    region_stats.assigned = assigned;
    if (iron_long_run_rhythm_diagnostics_enabled(env))
    {
        IronLongRunRhythmState& rhythm =
            iron_long_run_rhythm_state(env);
        rhythm.assignment_tasks += region_stats.tasks;
        rhythm.assignment_assigned += assigned;
        rhythm.last_free_agents_after =
            static_cast<int>(free_agents.size());
        rhythm.last_free_tasks_after =
            static_cast<int>(free_tasks.size());
        emit_iron_long_run_rhythm_if_due(env, "post_assignment");
    }

    if (assignment_diagnostics_due)
    {
        auto max_bin_count =
            [](const std::unordered_map<int, int>& counts) {
                int max_count = 0;
                for (const auto& item : counts)
                    max_count = std::max(max_count, item.second);
                return max_count;
            };
        const int target_hot_count =
            max_bin_count(assignment_target_bin_counts);
        const int agent_hot_count =
            max_bin_count(assignment_agent_bin_counts);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_huge_assignment_diag_tasks",
            region_stats.tasks);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_huge_assignment_diag_assigned", assigned);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_huge_assignment_diag_best_cost_sum",
            static_cast<int>(std::min<long long>(
                assignment_best_cost_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_huge_assignment_diag_best_cost_max",
            assignment_best_cost_max);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_huge_assignment_diag_second_gap_sum",
            static_cast<int>(std::min<long long>(
                assignment_second_gap_sum,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_huge_assignment_diag_far_128",
            assignment_far_128);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_huge_assignment_diag_far_256",
            assignment_far_256);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_huge_assignment_diag_target_hot_count",
            target_hot_count);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_huge_assignment_diag_agent_hot_count",
            agent_hot_count);
        std::cout << "[LORR_IRON_HUGE_ASSIGNMENT_DIAGNOSTIC]"
                  << " timestep=" << assignment_diagnostics_timestep
                  << " budget=" << budget
                  << " free_agents="
                  << static_cast<int>(free_agent_ids.size())
                  << " selected_tasks="
                  << static_cast<int>(free_task_ids.size())
                  << " tasks_considered=" << region_stats.tasks
                  << " assigned=" << assigned
                  << " unassigned_selected_tasks="
                  << (region_stats.tasks - assigned)
                  << " remaining_free_agents="
                  << static_cast<int>(free_agents.size())
                  << " remaining_free_tasks="
                  << static_cast<int>(free_tasks.size())
                  << " best_cost_sum=" << assignment_best_cost_sum
                  << " best_cost_max=" << assignment_best_cost_max
                  << " avg_best_cost="
                  << (assigned == 0
                          ? 0
                          : static_cast<int>(
                                assignment_best_cost_sum / assigned))
                  << " second_gap_samples="
                  << assignment_second_gap_samples
                  << " second_gap_sum="
                  << assignment_second_gap_sum
                  << " second_gap_max="
                  << assignment_second_gap_max
                  << " far_cost_ge_128=" << assignment_far_128
                  << " far_cost_ge_256=" << assignment_far_256
                  << " target_unique_bins="
                  << static_cast<int>(assignment_target_bin_counts.size())
                  << " target_hot_count=" << target_hot_count
                  << " agent_unique_bins="
                  << static_cast<int>(assignment_agent_bin_counts.size())
                  << " agent_hot_count=" << agent_hot_count
                  << " full_scan_checks="
                  << assignment_full_scan_checks
                  << " region_limited="
                  << (region_limited_assignment ? 1 : 0)
                  << std::endl;
    }

    LORR_PROFILE_ADD("combined.scheduler.huge_instance_bounded_assigned", assigned);
    LORR_PROFILE_ADD("combined.scheduler.huge_instance_bounded_budget", budget);
    if (executable_slot_gate_enabled)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_assignment_executable_slot_gate_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_assignment_executable_slot_gate_evaluated",
            static_cast<int>(std::min<long long>(
                executable_slot_stats.evaluated,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_assignment_executable_slot_gate_adjustment_sum",
            static_cast<int>(std::max<long long>(
                std::numeric_limits<int>::min(),
                std::min<long long>(
                    executable_slot_stats.adjustment_sum,
                    std::numeric_limits<int>::max()))));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_assignment_executable_slot_gate_forward_ready",
            executable_slot_stats.forward_ready);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_assignment_executable_slot_gate_turn_needed",
            executable_slot_stats.turn_needed);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_assignment_executable_slot_gate_uturn_needed",
            executable_slot_stats.uturn_needed);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_assignment_executable_slot_gate_blocked",
            executable_slot_stats.blocked);
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_assignment_executable_slot_gate_no_progress",
            executable_slot_stats.no_progress);
    }
    if (region_limited_assignment)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.huge_instance_assignment_region_limited_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_assignment_region_limited_tasks",
            region_stats.tasks);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_assignment_region_limited_assigned",
            region_stats.assigned);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_assignment_region_limited_binned_hits",
            region_stats.binned_hits);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_assignment_region_limited_fallbacks",
            region_stats.fallbacks);
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_assignment_region_limited_scanned_agents",
            static_cast<int>(std::min<long long>(
                region_stats.scanned_agents,
                std::numeric_limits<int>::max())));
        LORR_PROFILE_ADD(
            "combined.scheduler.huge_instance_assignment_region_limited_full_scan_agents",
            static_cast<int>(std::min<long long>(
                region_stats.full_scan_agents,
                std::numeric_limits<int>::max())));
    }
    if (scheduler_benchmark_diag_enabled())
    {
        std::cout << "[LORR_HUGE_ASSIGNMENT_SCHEDULER]"
                  << " invocations=1"
                  << " tasks=" << region_stats.tasks
                  << " assigned=" << assigned
                  << " region_limited_invocations="
                  << (region_limited_assignment ? 1 : 0)
                  << " binned_hits=" << region_stats.binned_hits
                  << " fallbacks=" << region_stats.fallbacks
                  << " scanned_agents=" << region_stats.scanned_agents
                  << " full_scan_agents=" << region_stats.full_scan_agents
                  << std::endl;
    }
}

} // namespace

void initialize(TaskScheduler& scheduler, int preprocess_time_limit)
{
    LORR_PROFILE_SCOPE("combined.scheduler.initialize");
    if (!combined_scheduler_enabled(*scheduler.env))
    {
        const int limit =
            preprocess_time_limit / 2 -
            DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        DefaultPlanner::schedule_initialize(limit, scheduler.env);
        return;
    }
    if (!large_warehouse_experimental_scheduler_enabled(*scheduler.env) ||
        !iron_harvest_experimental_scheduler_enabled(*scheduler.env) ||
        !game_experimental_scheduler_enabled(*scheduler.env))
    {
        const int limit =
            preprocess_time_limit / 2 -
            DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        DefaultPlanner::schedule_initialize(limit, scheduler.env);
        return;
    }

    CombinedTrackCuda::initialize_runtime(*scheduler.env);
    CombinedTrackGuidance::initialize(*scheduler.env);
    CombinedTrackIronArchitecture::record_scheduler_entry(*scheduler.env);
    free_agents.clear();
    free_tasks.clear();
    int limit = preprocess_time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::init_heuristics(scheduler.env);
    (void) limit;
}

void flush_iron_long_run_rhythm_diagnostics(const SharedEnvironment& env)
{
    emit_iron_long_run_rhythm_if_due(env, "final_flush");
}

void plan(TaskScheduler& scheduler, int time_limit, std::vector<int>& proposed_schedule)
{
    LORR_PROFILE_SCOPE("combined.scheduler.plan");
    int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    if (!combined_scheduler_enabled(*scheduler.env))
    {
        DefaultPlanner::schedule_plan(limit, proposed_schedule, scheduler.env);
        return;
    }

    if (!large_warehouse_experimental_scheduler_plan_enabled(*scheduler.env))
    {
        LORR_PROFILE_COUNT("combined.scheduler.large_warehouse_official_guard");
        DefaultPlanner::schedule_plan(limit, proposed_schedule, scheduler.env);
        return;
    }
    if (!iron_harvest_experimental_scheduler_enabled(*scheduler.env))
    {
        LORR_PROFILE_COUNT("combined.scheduler.iron_harvest_official_guard");
        DefaultPlanner::schedule_plan(limit, proposed_schedule, scheduler.env);
        return;
    }
    if (!game_experimental_scheduler_enabled(*scheduler.env))
    {
        LORR_PROFILE_COUNT("combined.scheduler.game_official_guard");
        DefaultPlanner::schedule_plan(limit, proposed_schedule, scheduler.env);
        return;
    }

    CombinedTrackIronArchitecture::record_scheduler_entry(*scheduler.env);
    seed_proposed_schedule(*scheduler.env, proposed_schedule);

    free_agents.insert(scheduler.env->new_freeagents.begin(), scheduler.env->new_freeagents.end());
    free_tasks.insert(scheduler.env->new_tasks.begin(), scheduler.env->new_tasks.end());

    for (int agent_id : free_agents)
    {
        proposed_schedule[agent_id] = -1;
    }

    const bool huge_instance_mode = is_huge_instance(*scheduler.env);
    if (huge_instance_mode)
    {
        emit_iron_task_handoff_diagnostics(*scheduler.env, proposed_schedule);
    }
    if (huge_instance_mode && is_iron_harvest_profile(*scheduler.env))
    {
        const int released =
            release_stalled_iron_unopened_assignments(
                *scheduler.env,
                proposed_schedule);
        if (released > 0)
        {
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_unopened_stalled_release_free_agents_after",
                static_cast<int>(free_agents.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_unopened_stalled_release_free_tasks_after",
                static_cast<int>(free_tasks.size()));
        }
        const int final_leg_released =
            release_stalled_iron_final_leg_assignments(
                *scheduler.env,
                proposed_schedule);
        if (final_leg_released > 0)
        {
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_final_leg_stalled_release_free_agents_after",
                static_cast<int>(free_agents.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_final_leg_stalled_release_free_tasks_after",
                static_cast<int>(free_tasks.size()));
        }
        const int pressure_final_leg_released =
            release_iron_active_pressure_final_leg_assignments(
                *scheduler.env,
                proposed_schedule);
        if (pressure_final_leg_released > 0)
        {
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_active_pressure_final_leg_release_free_agents_after",
                static_cast<int>(free_agents.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_active_pressure_final_leg_release_free_tasks_after",
                static_cast<int>(free_tasks.size()));
        }
        const int pressure_unopened_released =
            release_iron_active_pressure_unopened_assignments(
                *scheduler.env,
                proposed_schedule);
        if (pressure_unopened_released > 0)
        {
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_active_pressure_unopened_release_free_agents_after",
                static_cast<int>(free_agents.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_active_pressure_unopened_release_free_tasks_after",
                static_cast<int>(free_tasks.size()));
        }
        emit_iron_active_final_leg_lifecycle_diagnostics(
            *scheduler.env,
            proposed_schedule);
        emit_iron_low_yield_active_assignment_diagnostics(
            *scheduler.env,
            proposed_schedule);
    }

    int active_task_cap = min_cap(
        warehouse_active_task_cap(*scheduler.env),
        room_active_task_cap(*scheduler.env));
    if (huge_instance_mode)
    {
        active_task_cap = min_cap(active_task_cap, huge_instance_active_task_cap(*scheduler.env));
        LORR_PROFILE_COUNT("combined.scheduler.huge_instance_bounded_lane");
    }
    const bool has_active_task_cap =
        active_task_cap != std::numeric_limits<int>::max();
    int assignment_budget = std::numeric_limits<int>::max();
    int active_assignments = -1;
    if (has_active_task_cap)
    {
        active_assignments = count_active_assignments(proposed_schedule);
        emit_room_active_task_diagnostics(*scheduler.env, proposed_schedule);
        active_task_cap = warehouse_active_task_adaptive_adjustment(
            *scheduler.env,
            active_task_cap,
            active_assignments,
            static_cast<int>(free_agents.size()),
            static_cast<int>(free_tasks.size()));
        active_task_cap = warehouse_active_task_pressure_adjustment(
            *scheduler.env,
            active_task_cap,
            active_assignments,
            static_cast<int>(free_agents.size()),
            static_cast<int>(free_tasks.size()));
        active_task_cap = room_active_task_pressure_adjustment(
            *scheduler.env,
            active_task_cap,
            active_assignments,
            static_cast<int>(free_agents.size()),
            static_cast<int>(free_tasks.size()));
        active_task_cap = room_active_task_carryover_adjustment(
            *scheduler.env,
            active_task_cap,
            active_assignments,
            proposed_schedule);
        active_task_cap = apply_iron_active_cap_throughput_controller(
            *scheduler.env,
            active_task_cap,
            active_assignments);
        LORR_PROFILE_ADD("combined.scheduler.warehouse_active_task_cap", active_task_cap);
        LORR_PROFILE_ADD("combined.scheduler.warehouse_active_assignments", active_assignments);
        if (huge_instance_mode)
        {
            emit_iron_agent_coupled_completion_diagnostics(
                *scheduler.env,
                proposed_schedule);
        }
        if (active_assignments >= active_task_cap)
        {
            const int phase_split_budget =
                huge_instance_mode
                    ? iron_phase_split_active_cap_budget_if_allowed(
                          *scheduler.env,
                          proposed_schedule,
                          active_task_cap,
                          active_assignments,
                          static_cast<int>(free_agents.size()),
                          static_cast<int>(free_tasks.size()))
                    : 0;
            const int overflow_budget =
                phase_split_budget > 0
                    ? phase_split_budget
                    : (huge_instance_mode
                    ? iron_active_cap_overflow_budget_if_allowed(
                          *scheduler.env,
                          active_task_cap,
                          active_assignments,
                          static_cast<int>(free_agents.size()),
                          static_cast<int>(free_tasks.size()))
                    : 0);
            if (overflow_budget > 0)
            {
                assignment_budget = overflow_budget;
                if (phase_split_budget > 0)
                {
                    LORR_PROFILE_COUNT(
                        "combined.scheduler.iron_phase_split_active_cap_assignment_budget");
                }
                LORR_PROFILE_COUNT(
                    "combined.scheduler.iron_active_cap_overflow_assignment_budget");
            }
            else
            {
                LORR_PROFILE_COUNT("combined.scheduler.warehouse_active_task_cap_blocked");
                if (huge_instance_mode &&
                    iron_long_run_rhythm_diagnostics_enabled(*scheduler.env))
                {
                    IronLongRunRhythmState& rhythm =
                        iron_long_run_rhythm_state(*scheduler.env);
                    rhythm.last_active_task_cap = active_task_cap;
                    rhythm.last_active_assignments = active_assignments;
                    rhythm.last_assignment_budget = 0;
                    rhythm.last_task_pool_size =
                        static_cast<int>(scheduler.env->task_pool.size());
                    rhythm.last_new_tasks =
                        static_cast<int>(scheduler.env->new_tasks.size());
                    rhythm.last_new_freeagents =
                        static_cast<int>(scheduler.env->new_freeagents.size());
                    rhythm.last_free_agents_before =
                        static_cast<int>(free_agents.size());
                    rhythm.last_free_tasks_before =
                        static_cast<int>(free_tasks.size());
                    rhythm.last_free_agents_after =
                        static_cast<int>(free_agents.size());
                    rhythm.last_free_tasks_after =
                        static_cast<int>(free_tasks.size());
                    emit_iron_long_run_rhythm_if_due(
                        *scheduler.env,
                        "active_cap_blocked");
                }
                return;
            }
        }
        else
        {
            assignment_budget = active_task_cap - active_assignments;
            const int phase_split_budget =
                huge_instance_mode
                    ? iron_phase_split_active_cap_budget_if_allowed(
                          *scheduler.env,
                          proposed_schedule,
                          active_task_cap,
                          active_assignments,
                          static_cast<int>(free_agents.size()),
                          static_cast<int>(free_tasks.size()))
                    : 0;
            if (phase_split_budget > assignment_budget)
            {
                assignment_budget = phase_split_budget;
                LORR_PROFILE_COUNT(
                    "combined.scheduler.iron_phase_split_active_cap_near_cap_assignment_budget");
            }
            if (huge_instance_mode)
            {
                assignment_budget =
                    apply_iron_agent_coupled_finish_shield(
                        *scheduler.env,
                        proposed_schedule,
                        assignment_budget);
            }
        }
        LORR_PROFILE_ADD("combined.scheduler.warehouse_assignment_budget", assignment_budget);
    }

    if (huge_instance_mode &&
        iron_long_run_rhythm_diagnostics_enabled(*scheduler.env))
    {
        IronLongRunRhythmState& rhythm =
            iron_long_run_rhythm_state(*scheduler.env);
        rhythm.last_active_task_cap =
            active_task_cap == std::numeric_limits<int>::max()
                ? -1
                : active_task_cap;
        rhythm.last_active_assignments = active_assignments;
        rhythm.last_assignment_budget =
            assignment_budget == std::numeric_limits<int>::max()
                ? -1
                : assignment_budget;
        rhythm.last_task_pool_size =
            static_cast<int>(scheduler.env->task_pool.size());
        rhythm.last_new_tasks =
            static_cast<int>(scheduler.env->new_tasks.size());
        rhythm.last_new_freeagents =
            static_cast<int>(scheduler.env->new_freeagents.size());
        rhythm.last_free_agents_before =
            static_cast<int>(free_agents.size());
        rhythm.last_free_tasks_before =
            static_cast<int>(free_tasks.size());
        rhythm.last_free_agents_after =
            static_cast<int>(free_agents.size());
        rhythm.last_free_tasks_after =
            static_cast<int>(free_tasks.size());
    }

    if (huge_instance_mode)
    {
        emit_iron_agent_coupled_completion_diagnostics(
            *scheduler.env,
            proposed_schedule);
    }

    if (free_agents.empty() || free_tasks.empty())
    {
        if (huge_instance_mode)
            emit_iron_long_run_rhythm_if_due(*scheduler.env, "no_work");
        return;
    }

    if (huge_instance_mode)
    {
        assign_huge_instance_bounded(
            *scheduler.env, proposed_schedule, assignment_budget);
        return;
    }

    std::vector<int> free_agent_ids(free_agents.begin(), free_agents.end());
    if (has_active_task_cap)
        std::sort(free_agent_ids.begin(), free_agent_ids.end());
    std::vector<int> free_task_ids(free_tasks.begin(), free_tasks.end());
    if (has_active_task_cap)
        std::sort(free_task_ids.begin(), free_task_ids.end());
    if (free_task_ids.empty())
        return;
    if (has_active_task_cap &&
        static_cast<int>(free_agent_ids.size()) > assignment_budget)
    {
        select_room_budget_agents(
            *scheduler.env,
            free_agent_ids,
            free_task_ids,
            assignment_budget);
    }
    if (free_agent_ids.empty())
        return;
    std::vector<int> unique_first_targets;
    unique_first_targets.reserve(free_task_ids.size());
    std::unordered_map<int, int> first_target_to_index;
    std::vector<int> task_first_target_index(free_task_ids.size(), -1);
    std::vector<int> task_suffix_costs(free_task_ids.size(), 0);
    const bool city_congestion_aware =
        city_completion_congestion_aware_enabled(*scheduler.env);
    const HugeCompletionCongestionBins city_congestion_bins =
        city_congestion_aware
            ? build_huge_completion_congestion_bins(
                  *scheduler.env,
                  city_completion_congestion_bin_size(*scheduler.env))
            : HugeCompletionCongestionBins{};
    long long city_congestion_penalty_sum = 0;
    int city_congestion_penalty_tasks = 0;
    if (city_congestion_aware)
    {
        LORR_PROFILE_COUNT("combined.scheduler.city_completion_congestion_aware_enabled");
    }
    const bool assignment_congestion_aware =
        scheduler_assignment_congestion_aware_enabled(*scheduler.env);
    const int assignment_congestion_bin_size =
        scheduler_assignment_congestion_bin_size(*scheduler.env);
    const int assignment_congestion_task_weight =
        scheduler_assignment_congestion_task_weight(*scheduler.env);
    const int assignment_congestion_agent_weight =
        scheduler_assignment_congestion_agent_weight(*scheduler.env);
    const int assignment_congestion_divisor =
        scheduler_assignment_congestion_penalty_divisor(*scheduler.env);
    const int assignment_congestion_max_penalty =
        scheduler_assignment_congestion_max_penalty(*scheduler.env);
    const HugeCompletionCongestionBins assignment_congestion_bins =
        assignment_congestion_aware
            ? build_huge_completion_congestion_bins(
                  *scheduler.env,
                  assignment_congestion_bin_size)
            : HugeCompletionCongestionBins{};
    const int warehouse_turnover_weight =
        warehouse_completion_turnover_penalty_weight(*scheduler.env);
    const int warehouse_turnover_divisor =
        warehouse_turnover_weight > 0
            ? warehouse_completion_turnover_penalty_divisor(*scheduler.env)
            : 1;
    const int warehouse_turnover_pickup_credit_weight =
        warehouse_turnover_weight > 0
            ? warehouse_completion_turnover_pickup_credit_weight(*scheduler.env)
            : 0;
    const int warehouse_turnover_max_penalty =
        warehouse_turnover_weight > 0
            ? warehouse_completion_turnover_max_penalty(*scheduler.env)
            : 0;
    const int warehouse_turnover_boundary_row_margin =
        warehouse_turnover_weight > 0
            ? warehouse_completion_turnover_boundary_row_margin(*scheduler.env)
            : 0;
    const int warehouse_turnover_max_finish_degree =
        warehouse_turnover_weight > 0
            ? warehouse_completion_turnover_max_finish_degree(*scheduler.env)
            : -1;
    const int warehouse_turnover_start_timestep =
        warehouse_turnover_weight > 0
            ? warehouse_completion_turnover_start_timestep(*scheduler.env)
            : 0;
    const int warehouse_turnover_end_timestep =
        warehouse_turnover_weight > 0
            ? warehouse_completion_turnover_end_timestep(*scheduler.env)
            : 0;
    const int warehouse_turnover_timestep =
        scheduler_observed_timestep(*scheduler.env);
    const bool warehouse_turnover_timestep_allowed =
        warehouse_turnover_timestep >= warehouse_turnover_start_timestep &&
        (warehouse_turnover_end_timestep <= 0 ||
         warehouse_turnover_timestep < warehouse_turnover_end_timestep);
    const bool warehouse_turnover_aware =
        warehouse_turnover_weight > 0 &&
        warehouse_turnover_max_penalty > 0 &&
        warehouse_turnover_timestep_allowed;
    const int warehouse_handoff_penalty_weight =
        warehouse_handoff_edge_penalty_weight(*scheduler.env);
    const int warehouse_handoff_boundary_margin =
        warehouse_handoff_penalty_weight > 0
            ? warehouse_handoff_edge_boundary_margin(*scheduler.env)
            : 0;
    const bool warehouse_handoff_aware =
        warehouse_handoff_penalty_weight > 0;
    const HugeCompletionCongestionBins warehouse_turnover_bins =
        warehouse_turnover_aware
            ? build_huge_completion_congestion_bins(
                  *scheduler.env,
                  warehouse_completion_turnover_bin_size(*scheduler.env))
            : HugeCompletionCongestionBins{};
    long long warehouse_turnover_penalty_sum = 0;
    int warehouse_turnover_penalty_tasks = 0;
    std::vector<int> task_assignment_congestion_raws(free_task_ids.size(), 0);
    long long assignment_task_congestion_raw_sum = 0;
    long long assignment_task_congestion_penalty_sum = 0;
    int assignment_task_congestion_penalty_tasks = 0;
    std::vector<int> task_age_credits(free_task_ids.size(), 0);
    std::vector<int> random_task_age_credits(free_task_ids.size(), 0);
    const int room_age_credit_divisor =
        room_task_age_credit_divisor(*scheduler.env);
    const int room_age_credit_max =
        room_age_credit_divisor > 0
            ? room_task_age_credit_max(*scheduler.env)
            : 0;
    const int room_age_credit_start =
        room_age_credit_divisor > 0
            ? room_task_age_credit_start_timestep(*scheduler.env)
            : 0;
    const int room_age_credit_end =
        room_age_credit_divisor > 0
            ? room_task_age_credit_end_timestep(*scheduler.env)
            : -1;
    const int room_age_credit_timestep =
        scheduler_observed_timestep(*scheduler.env);
    const bool room_task_age_credit_aware =
        room_age_credit_divisor > 0 &&
        room_age_credit_max > 0 &&
        room_age_credit_timestep >= room_age_credit_start &&
        (room_age_credit_end < 0 ||
         room_age_credit_timestep < room_age_credit_end);
    const int random_age_credit_divisor =
        random_task_age_credit_divisor(*scheduler.env);
    const int random_age_credit_max =
        random_age_credit_divisor > 0
            ? random_task_age_credit_max(*scheduler.env)
            : 0;
    const int random_age_credit_start =
        random_age_credit_divisor > 0
            ? random_task_age_credit_start_timestep(*scheduler.env)
            : 0;
    const int random_age_credit_end =
        random_age_credit_divisor > 0
            ? random_task_age_credit_end_timestep(*scheduler.env)
            : -1;
    const int random_age_credit_timestep =
        scheduler_observed_timestep(*scheduler.env);
    const bool random_task_age_credit_aware =
        random_age_credit_divisor > 0 &&
        random_age_credit_max > 0 &&
        random_age_credit_timestep >= random_age_credit_start &&
        (random_age_credit_end < 0 ||
         random_age_credit_timestep < random_age_credit_end);
    long long random_task_age_credit_sum = 0;
    int random_task_age_credit_tasks = 0;
    const int room_portal_popularity_weight =
        room_portal_popularity_penalty_weight(*scheduler.env);
    const int room_portal_popularity_max =
        room_portal_popularity_weight > 0
            ? room_portal_popularity_penalty_max(*scheduler.env)
            : 0;
    const int room_portal_popularity_radius =
        room_portal_popularity_weight > 0
            ? room_portal_popularity_penalty_radius(*scheduler.env)
            : -1;
    const int room_portal_popularity_near_tie_delta =
        room_portal_popularity_weight > 0
            ? room_portal_popularity_penalty_near_tie_delta(*scheduler.env)
            : -1;
    const bool room_portal_popularity_aware =
        room_portal_popularity_weight > 0 &&
        room_portal_popularity_max > 0 &&
        room_portal_popularity_radius >= 0;
    const int random_task_popularity_weight =
        random_task_popularity_penalty_weight(*scheduler.env);
    const int random_task_popularity_max =
        random_task_popularity_weight > 0
            ? random_task_popularity_penalty_max(*scheduler.env)
            : 0;
    const int random_task_popularity_near_tie_delta =
        random_task_popularity_weight > 0
            ? random_task_popularity_penalty_near_tie_delta(*scheduler.env)
            : -1;
    const int random_task_popularity_start =
        random_task_popularity_weight > 0
            ? random_task_popularity_start_timestep(*scheduler.env)
            : 0;
    const int random_task_popularity_end =
        random_task_popularity_weight > 0
            ? random_task_popularity_end_timestep(*scheduler.env)
            : -1;
    const int random_task_popularity_timestep =
        scheduler_observed_timestep(*scheduler.env);
    const bool random_task_popularity_fallback =
        random_task_popularity_weight > 0
            ? random_task_popularity_fallback_enabled(*scheduler.env)
            : true;
    const bool random_task_popularity_aware =
        random_task_popularity_weight > 0 &&
        random_task_popularity_max > 0 &&
        random_task_popularity_timestep >= random_task_popularity_start &&
        (random_task_popularity_end < 0 ||
         random_task_popularity_timestep < random_task_popularity_end);
    long long random_task_popularity_penalty_sum = 0;
    int random_task_popularity_penalized_edges = 0;
    const int room_portal_repair_delta =
        room_portal_repair_max_delta(*scheduler.env);
    const int room_portal_repair_swaps =
        room_portal_repair_delta >= 0
            ? room_portal_repair_max_swaps(*scheduler.env)
            : 0;
    const int room_portal_repair_key_radius =
        room_portal_repair_delta >= 0 && room_portal_repair_swaps > 0
            ? room_portal_repair_radius(*scheduler.env)
            : -1;
    const bool room_portal_repair_aware =
        room_portal_repair_delta >= 0 &&
        room_portal_repair_swaps > 0 &&
        room_portal_repair_key_radius >= 0;
    const int room_release_credit =
        room_release_priority_credit(*scheduler.env);
    const int room_release_max_budget =
        room_release_credit > 0
            ? room_release_priority_max_budget(*scheduler.env)
            : -1;
    const int room_release_radius =
        room_release_credit > 0
            ? room_release_priority_radius(*scheduler.env)
            : -1;
    const int room_release_active_portal_limit =
        room_release_credit > 0
            ? room_release_priority_active_portal_limit(*scheduler.env)
            : -1;
    const int room_release_near_tie_delta =
        room_release_credit > 0
            ? room_release_priority_near_tie_delta(*scheduler.env)
            : -1;
    const int room_release_start =
        room_release_credit > 0
            ? room_release_priority_start_timestep(*scheduler.env)
            : 0;
    const int room_release_end =
        room_release_credit > 0
            ? room_release_priority_end_timestep(*scheduler.env)
            : -1;
    const int room_release_timestep =
        scheduler_observed_timestep(*scheduler.env);
    const bool room_release_priority_aware =
        room_release_credit > 0 &&
        has_active_task_cap &&
        assignment_budget > 0 &&
        assignment_budget <= room_release_max_budget &&
        static_cast<int>(free_agents.size()) > assignment_budget &&
        room_release_radius >= 0 &&
        room_release_active_portal_limit >= 0 &&
        room_release_timestep >= room_release_start &&
        (room_release_end < 0 ||
         room_release_timestep < room_release_end);
    const int room_portal_key_radius =
        std::max(
            std::max(
                room_portal_popularity_aware ? room_portal_popularity_radius : -1,
                room_portal_repair_aware ? room_portal_repair_key_radius : -1),
            room_release_priority_aware ? room_release_radius : -1);
    std::vector<int> task_portal_keys(free_task_ids.size(), -1);
    std::unordered_map<int, int> room_release_active_portal_counts;
    int room_release_priority_credited_edges = 0;
    int room_release_priority_near_tie_skipped_edges = 0;
    if (room_release_priority_aware)
    {
        for (int task_id : proposed_schedule)
        {
            const auto task_it = scheduler.env->task_pool.find(task_id);
            if (task_id < 0 || task_it == scheduler.env->task_pool.end())
                continue;
            const int target = task_next_location(task_it->second);
            const int portal_distance =
                target >= 0 ? room_portal_distance(*scheduler.env, target) : -1;
            if (portal_distance >= 0 && portal_distance <= room_release_radius)
            {
                const int portal_key =
                    room_portal_nearest(*scheduler.env, target);
                if (portal_key >= 0)
                    room_release_active_portal_counts[portal_key] += 1;
            }
        }
    }
    if (assignment_congestion_aware)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.assignment_congestion_aware_enabled");
    }
    if (warehouse_turnover_aware)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.warehouse_completion_turnover_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_completion_turnover_weight",
            warehouse_turnover_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_completion_turnover_divisor",
            warehouse_turnover_divisor);
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_completion_turnover_pickup_credit_weight",
            warehouse_turnover_pickup_credit_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_completion_turnover_boundary_row_margin",
            warehouse_turnover_boundary_row_margin);
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_completion_turnover_max_finish_degree",
            warehouse_turnover_max_finish_degree);
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_completion_turnover_start_timestep",
            warehouse_turnover_start_timestep);
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_completion_turnover_end_timestep",
            warehouse_turnover_end_timestep);
    }
    if (warehouse_handoff_aware)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.warehouse_handoff_edge_penalty_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_handoff_edge_penalty_weight",
            warehouse_handoff_penalty_weight);
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_handoff_edge_boundary_margin",
            warehouse_handoff_boundary_margin);
    }
    if (room_task_age_credit_aware)
    {
        LORR_PROFILE_COUNT("combined.scheduler.room_task_age_credit_enabled");
    }
    if (random_task_age_credit_aware)
    {
        LORR_PROFILE_COUNT("combined.scheduler.random_task_age_credit_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.random_task_age_credit_divisor",
            random_age_credit_divisor);
        LORR_PROFILE_ADD(
            "combined.scheduler.random_task_age_credit_max",
            random_age_credit_max);
    }
    if (room_portal_popularity_aware)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.room_portal_popularity_penalty_enabled");
        if (room_portal_popularity_near_tie_delta >= 0)
        {
            LORR_PROFILE_COUNT(
                "combined.scheduler.room_portal_popularity_near_tie_enabled");
            LORR_PROFILE_ADD(
                "combined.scheduler.room_portal_popularity_near_tie_delta",
                room_portal_popularity_near_tie_delta);
        }
    }
    if (room_portal_repair_aware)
    {
        LORR_PROFILE_COUNT("combined.scheduler.room_portal_repair_enabled");
    }
    if (room_release_priority_aware)
    {
        LORR_PROFILE_COUNT("combined.scheduler.room_release_priority_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.room_release_priority_budget",
            assignment_budget);
        LORR_PROFILE_ADD(
            "combined.scheduler.room_release_priority_active_portals",
            static_cast<int>(room_release_active_portal_counts.size()));
    }
    if (scheduler_region_limited_candidate_extraction_enabled(*scheduler.env))
    {
        const int candidate_budget =
            scheduler_region_limited_candidate_budget(
                *scheduler.env,
                free_agent_ids.size(),
                free_task_ids.size(),
                assignment_budget);
        select_scheduler_region_limited_candidates(
            *scheduler.env,
            free_agent_ids,
            free_task_ids,
            candidate_budget,
            assignment_congestion_aware,
            assignment_congestion_bins,
            assignment_congestion_task_weight,
            assignment_congestion_divisor,
            assignment_congestion_max_penalty);
        task_first_target_index.assign(free_task_ids.size(), -1);
        task_suffix_costs.assign(free_task_ids.size(), 0);
        task_assignment_congestion_raws.assign(free_task_ids.size(), 0);
    }

    int room_portal_adjustment =
        room_portal_task_adjustment(*scheduler.env);
    if (room_portal_adjustment != 0 &&
        scheduler_observed_timestep(*scheduler.env) <
            room_portal_task_start_timestep(*scheduler.env))
    {
        room_portal_adjustment = 0;
    }
    int room_portal_radius =
        room_portal_adjustment != 0
            ? room_portal_task_radius(*scheduler.env)
            : 0;
    if (room_portal_adjustment != 0)
    {
        const int early_end_timestep =
            room_portal_task_early_end_timestep(*scheduler.env);
        if (early_end_timestep > 0 &&
            scheduler_observed_timestep(*scheduler.env) < early_end_timestep)
        {
            room_portal_radius =
                room_portal_task_early_radius(*scheduler.env, room_portal_radius);
        }
    }
    const int room_portal_min_distance =
        room_portal_adjustment != 0
            ? std::min(
                  room_portal_task_min_distance(*scheduler.env),
                  room_portal_radius)
            : 0;
    const int room_portal_component_mode =
        room_portal_adjustment != 0
            ? room_portal_task_component_mode(*scheduler.env)
            : 0;
    const int room_portal_structure_mode =
        room_portal_adjustment != 0
            ? room_portal_task_structure_mode(*scheduler.env)
            : 0;
    int room_portal_edge_adjustment_value =
        room_portal_edge_adjustment(*scheduler.env);
    if (room_portal_edge_adjustment_value != 0 &&
        scheduler_observed_timestep(*scheduler.env) >=
            room_portal_edge_end_timestep(*scheduler.env))
    {
        room_portal_edge_adjustment_value = 0;
    }
    const int room_portal_edge_radius =
        room_portal_edge_adjustment_value != 0
            ? room_portal_task_radius(*scheduler.env)
            : 0;
    const int room_portal_edge_component_mode_value =
        room_portal_edge_adjustment_value != 0
            ? room_portal_edge_component_mode(*scheduler.env)
            : 0;
    const int room_portal_edge_approach_mode_value =
        room_portal_edge_adjustment_value != 0
            ? room_portal_edge_approach_mode(*scheduler.env)
            : 0;
    const int room_portal_edge_max_agent_portal_distance_value =
        room_portal_edge_adjustment_value != 0
            ? room_portal_edge_max_agent_portal_distance(*scheduler.env)
            : -1;
    const bool room_portal_edge_aware =
        room_portal_edge_adjustment_value != 0;
    int room_cross_component_edge_penalty_value =
        room_cross_component_edge_penalty(*scheduler.env);
    if (room_cross_component_edge_penalty_value > 0)
    {
        const int timestep = scheduler_observed_timestep(*scheduler.env);
        const int start_timestep =
            room_cross_component_edge_start_timestep(*scheduler.env);
        const int end_timestep =
            room_cross_component_edge_end_timestep(*scheduler.env);
        const int max_budget =
            room_cross_component_edge_max_budget(*scheduler.env);
        if (timestep < start_timestep ||
            (end_timestep > 0 && timestep >= end_timestep) ||
            assignment_budget > max_budget)
        {
            room_cross_component_edge_penalty_value = 0;
        }
    }
    const bool room_cross_component_edge_aware =
        room_cross_component_edge_penalty_value > 0;
    if (room_cross_component_edge_aware)
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.room_cross_component_edge_penalty_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.room_cross_component_edge_penalty_value",
            room_cross_component_edge_penalty_value);
        LORR_PROFILE_ADD(
            "combined.scheduler.room_cross_component_edge_assignment_budget",
            assignment_budget);
    }

    for (std::size_t task_index = 0; task_index < free_task_ids.size(); ++task_index)
    {
        LORR_PROFILE_COUNT("combined.scheduler.free_tasks_processed");
        const Task& task = scheduler.env->task_pool.at(free_task_ids[task_index]);
        if (task.locations.empty())
            continue;

        int first_target = task.locations.front();
        auto [it, inserted] =
            first_target_to_index.emplace(first_target, static_cast<int>(unique_first_targets.size()));
        if (inserted)
        {
            unique_first_targets.push_back(first_target);
        }
        task_first_target_index[task_index] = it->second;
        int task_suffix_cost =
            evaluate_task_suffix_cost(
                *scheduler.env,
                free_task_ids[task_index],
                room_portal_adjustment,
                room_portal_min_distance,
                room_portal_radius,
                room_portal_component_mode,
                room_portal_structure_mode);
        if (city_congestion_aware)
        {
            const int congestion_penalty =
                city_completion_task_congestion_penalty(
                    *scheduler.env,
                    city_congestion_bins,
                    task);
            if (congestion_penalty > 0)
            {
                task_suffix_cost = clamp_cost_sum(
                    task_suffix_cost,
                    congestion_penalty);
                city_congestion_penalty_sum += congestion_penalty;
                city_congestion_penalty_tasks += 1;
            }
        }
        if (assignment_congestion_aware)
        {
            const int raw_congestion =
                task_assignment_congestion_raw(
                    *scheduler.env,
                    assignment_congestion_bins,
                    task);
            task_assignment_congestion_raws[task_index] = raw_congestion;
            assignment_task_congestion_raw_sum += raw_congestion;
            const int task_only_penalty =
                bounded_assignment_congestion_penalty(
                    raw_congestion,
                    0,
                    assignment_congestion_task_weight,
                    assignment_congestion_agent_weight,
                    assignment_congestion_divisor,
                    assignment_congestion_max_penalty);
            assignment_task_congestion_penalty_sum += task_only_penalty;
            if (task_only_penalty > 0)
                assignment_task_congestion_penalty_tasks += 1;
        }
        if (warehouse_turnover_aware)
        {
            const int turnover_penalty =
                warehouse_completion_turnover_penalty(
                    *scheduler.env,
                    warehouse_turnover_bins,
                    task,
                    warehouse_turnover_weight,
                    warehouse_turnover_pickup_credit_weight,
                    warehouse_turnover_divisor,
                    warehouse_turnover_max_penalty,
                    warehouse_turnover_boundary_row_margin,
                    warehouse_turnover_max_finish_degree);
            if (turnover_penalty > 0)
            {
                task_suffix_cost = clamp_cost_sum(
                    task_suffix_cost,
                    turnover_penalty);
                warehouse_turnover_penalty_sum += turnover_penalty;
                warehouse_turnover_penalty_tasks += 1;
            }
        }
        if (room_task_age_credit_aware)
        {
            const int age = std::max(
                0,
                scheduler_observed_timestep(*scheduler.env) -
                    task.t_revealed);
            task_age_credits[task_index] =
                std::min(room_age_credit_max, age / room_age_credit_divisor);
        }
        if (random_task_age_credit_aware)
        {
            const int age = std::max(
                0,
                scheduler_observed_timestep(*scheduler.env) -
                    task.t_revealed);
            const int credit =
                std::min(random_age_credit_max, age / random_age_credit_divisor);
            random_task_age_credits[task_index] = credit;
            if (credit > 0)
            {
                random_task_age_credit_tasks += 1;
                random_task_age_credit_sum += credit;
            }
        }
        if (room_portal_popularity_aware ||
            room_portal_repair_aware ||
            room_release_priority_aware)
        {
            const int target = task_next_location(task);
            const int portal_distance =
                target >= 0 ? room_portal_distance(*scheduler.env, target) : -1;
            if (portal_distance >= 0 &&
                portal_distance <= room_portal_key_radius)
            {
                task_portal_keys[task_index] =
                    room_portal_nearest(*scheduler.env, target);
            }
        }
        task_suffix_costs[task_index] = task_suffix_cost;
    }
    if (warehouse_turnover_aware)
    {
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_completion_turnover_penalty_tasks",
            warehouse_turnover_penalty_tasks);
        LORR_PROFILE_ADD(
            "combined.scheduler.warehouse_completion_turnover_penalty_sum",
            static_cast<int>(std::min<long long>(
                warehouse_turnover_penalty_sum,
                std::numeric_limits<int>::max())));
        if (scheduler_benchmark_diag_enabled())
        {
            const int observed_timestep =
                scheduler_observed_timestep(*scheduler.env);
            std::cout
                << "[LORR_WAREHOUSE_COMPLETION_TURNOVER]"
                << " timestep=" << observed_timestep
                << " tasks=" << static_cast<int>(free_task_ids.size())
                << " penalty_tasks=" << warehouse_turnover_penalty_tasks
                << " penalty_sum=" << warehouse_turnover_penalty_sum
                << " weight=" << warehouse_turnover_weight
                << " divisor=" << warehouse_turnover_divisor
                << " max_penalty=" << warehouse_turnover_max_penalty
                << " max_finish_degree=" << warehouse_turnover_max_finish_degree
                << std::endl;
        }
    }
    if (city_congestion_aware)
    {
        LORR_PROFILE_ADD(
            "combined.scheduler.city_completion_congestion_penalty_tasks",
            city_congestion_penalty_tasks);
        LORR_PROFILE_ADD(
            "combined.scheduler.city_completion_congestion_penalty_sum",
            city_congestion_penalty_sum);
        if (scheduler_benchmark_diag_enabled())
        {
            const int observed_timestep =
                scheduler_observed_timestep(*scheduler.env);
            std::cout
                << "[LORR_CITY_COMPLETION_SCHEDULER]"
                << " timestep=" << observed_timestep
                << " tasks=" << static_cast<int>(free_task_ids.size())
                << " penalty_tasks=" << city_congestion_penalty_tasks
                << " penalty_sum=" << city_congestion_penalty_sum
                << " weight=" << city_completion_congestion_penalty_weight(*scheduler.env)
                << " bin_size=" << city_completion_congestion_bin_size(*scheduler.env)
                << std::endl;
        }
    }

    std::vector<int> agent_to_target_costs(
        free_agent_ids.size() * unique_first_targets.size(), std::numeric_limits<int>::max() / 4);
    std::vector<int> free_agent_locations;
    free_agent_locations.reserve(free_agent_ids.size());
    for (std::size_t agent_index = 0; agent_index < free_agent_ids.size(); ++agent_index)
    {
        LORR_PROFILE_COUNT("combined.scheduler.free_agents_processed");
        free_agent_locations.push_back(
            scheduler.env->curr_states.at(free_agent_ids[agent_index]).location);
    }
    std::vector<int> agent_assignment_congestion_raws(free_agent_ids.size(), 0);
    long long assignment_agent_congestion_raw_sum = 0;
    if (assignment_congestion_aware)
    {
        for (std::size_t agent_index = 0;
             agent_index < free_agent_locations.size();
             ++agent_index)
        {
            const int raw_congestion =
                huge_completion_local_congestion(
                    *scheduler.env,
                    assignment_congestion_bins,
                    free_agent_locations[agent_index]);
            agent_assignment_congestion_raws[agent_index] = raw_congestion;
            assignment_agent_congestion_raw_sum += raw_congestion;
        }
    }

    bool used_cuda_target_costs = false;
    if (!unique_first_targets.empty() &&
        scheduler_cuda_target_costs_enabled(
            *scheduler.env,
            free_agent_locations.size(),
            unique_first_targets.size()))
    {
        CombinedTrackCuda::SchedulerTargetCosts guided_costs =
            CombinedTrackCuda::batch_plan_scheduler_targets_guided(
                *scheduler.env, free_agent_locations, unique_first_targets);
        if (guided_costs.costs.size() == agent_to_target_costs.size())
        {
            agent_to_target_costs = std::move(guided_costs.costs);
            used_cuda_target_costs = true;
            LORR_PROFILE_COUNT("combined.scheduler.guided_agent_target_cuda_batch_used");
        }
    }
    if (!unique_first_targets.empty() && !used_cuda_target_costs)
    {
        fill_manhattan_agent_target_costs(
            *scheduler.env,
            free_agent_locations,
            unique_first_targets,
            agent_to_target_costs);
    }

    {
        LORR_PROFILE_SCOPE("combined.scheduler.cuda_frontier_scoring");
        CombinedTrackCuda::SchedulerFrontierScores scores =
            CombinedTrackCuda::batch_score_scheduler_frontier(
                agent_to_target_costs,
                free_agent_ids.size(),
                unique_first_targets.size(),
                task_first_target_index,
                task_suffix_costs);
        LORR_PROFILE_ADD("combined.scheduler.cuda_pairs", static_cast<int>(scores.num_agents * scores.num_tasks));

        std::vector<int> agent_best(scores.num_agents, std::numeric_limits<int>::max());
        std::vector<int> agent_second_best(scores.num_agents, std::numeric_limits<int>::max());
        std::vector<int> task_best(scores.num_tasks, std::numeric_limits<int>::max());
        std::vector<int> task_second_best(scores.num_tasks, std::numeric_limits<int>::max());
        std::vector<int> task_popularity(scores.num_tasks, 0);
        std::unordered_map<int, int> portal_popularity;
        long long assignment_congestion_edge_penalty_sum = 0;
        int assignment_congestion_edge_count = 0;
        int assignment_congestion_penalized_edges = 0;
        int assignment_congestion_max_edge_penalty_seen = 0;
        long long warehouse_handoff_edge_penalty_sum = 0;
        int warehouse_handoff_penalized_edges = 0;

        {
            LORR_PROFILE_SCOPE("combined.scheduler.frontier_statistics");
            for (std::size_t agent_index = 0; agent_index < scores.num_agents; ++agent_index)
            {
                for (std::size_t task_index = 0; task_index < scores.num_tasks; ++task_index)
                {
                    int score = scores.lower_bounds[agent_index * scores.num_tasks + task_index];
                    if (score < agent_best[agent_index])
                    {
                        agent_second_best[agent_index] = agent_best[agent_index];
                        agent_best[agent_index] = score;
                    }
                    else if (score < agent_second_best[agent_index])
                    {
                        agent_second_best[agent_index] = score;
                    }

                    if (score < task_best[task_index])
                    {
                        task_second_best[task_index] = task_best[task_index];
                        task_best[task_index] = score;
                    }
                    else if (score < task_second_best[task_index])
                    {
                        task_second_best[task_index] = score;
                    }
                }
            }
        }

        auto make_candidate_edge =
            [&](std::size_t agent_index, std::size_t task_index) {
                CandidateEdge edge;
                edge.agent_id = free_agent_ids[agent_index];
                edge.task_id = free_task_ids[task_index];
                edge.lower_bound =
                    scores.lower_bounds[agent_index * scores.num_tasks + task_index];
                if (assignment_congestion_aware)
                {
                    edge.congestion_penalty =
                        bounded_assignment_congestion_penalty(
                            task_assignment_congestion_raws[task_index],
                            agent_assignment_congestion_raws[agent_index],
                            assignment_congestion_task_weight,
                            assignment_congestion_agent_weight,
                            assignment_congestion_divisor,
                            assignment_congestion_max_penalty);
                    assignment_congestion_edge_count += 1;
                    assignment_congestion_edge_penalty_sum +=
                        edge.congestion_penalty;
                    assignment_congestion_max_edge_penalty_seen =
                        std::max(
                            assignment_congestion_max_edge_penalty_seen,
                            edge.congestion_penalty);
                    if (edge.congestion_penalty > 0)
                        assignment_congestion_penalized_edges += 1;
                }
                if (room_portal_edge_aware)
                {
                    edge.room_portal_edge_adjustment =
                        room_portal_candidate_edge_adjustment(
                            *scheduler.env,
                            free_agent_locations[agent_index],
                            scheduler.env->task_pool.at(
                                free_task_ids[task_index]),
                            room_portal_edge_adjustment_value,
                            room_portal_edge_radius,
                            room_portal_edge_component_mode_value,
                            room_portal_edge_approach_mode_value,
                            room_portal_edge_max_agent_portal_distance_value);
                    if (edge.room_portal_edge_adjustment != 0)
                    {
                        LORR_PROFILE_COUNT(
                            "combined.scheduler.room_portal_edge_adjusted");
                        LORR_PROFILE_ADD(
                            "combined.scheduler.room_portal_edge_adjustment_sum",
                            edge.room_portal_edge_adjustment);
                    }
                }
                if (room_cross_component_edge_aware)
                {
                    edge.room_cross_component_edge_penalty =
                        room_cross_component_edge_penalty_for(
                            *scheduler.env,
                            free_agent_locations[agent_index],
                            scheduler.env->task_pool.at(
                                free_task_ids[task_index]),
                            room_cross_component_edge_penalty_value);
                    if (edge.room_cross_component_edge_penalty != 0)
                    {
                        LORR_PROFILE_COUNT(
                            "combined.scheduler.room_cross_component_edge_penalized");
                        LORR_PROFILE_ADD(
                            "combined.scheduler.room_cross_component_edge_penalty_sum",
                            edge.room_cross_component_edge_penalty);
                    }
                }
                if (room_task_age_credit_aware)
                {
                    edge.room_task_age_credit =
                        task_age_credits[task_index];
                }
                if (random_task_age_credit_aware)
                {
                    edge.random_task_age_credit =
                        random_task_age_credits[task_index];
                }
                if (room_portal_popularity_aware &&
                    room_portal_popularity_near_tie_delta >= 0)
                {
                    const int best = agent_best[agent_index];
                    const int second_best = agent_second_best[agent_index];
                    edge.room_portal_popularity_eligible =
                        best < std::numeric_limits<int>::max() / 4 &&
                        second_best < std::numeric_limits<int>::max() / 4 &&
                        second_best - best <=
                            room_portal_popularity_near_tie_delta &&
                        edge.lower_bound - best <=
                            room_portal_popularity_near_tie_delta;
                }
                if (random_task_popularity_aware &&
                    random_task_popularity_near_tie_delta >= 0)
                {
                    const int best = agent_best[agent_index];
                    const int second_best = agent_second_best[agent_index];
                    edge.random_task_popularity_eligible =
                        best < std::numeric_limits<int>::max() / 4 &&
                        second_best < std::numeric_limits<int>::max() / 4 &&
                        second_best - best <=
                            random_task_popularity_near_tie_delta &&
                        edge.lower_bound - best <=
                            random_task_popularity_near_tie_delta;
                }
                if (room_release_priority_aware)
                {
                    const int portal_key = task_portal_keys[task_index];
                    bool credit_task = portal_key < 0;
                    if (!credit_task)
                    {
                        const auto active_it =
                            room_release_active_portal_counts.find(portal_key);
                        const int active_count =
                            active_it == room_release_active_portal_counts.end()
                                ? 0
                                : active_it->second;
                        credit_task =
                            active_count <= room_release_active_portal_limit;
                    }
                    if (credit_task && room_release_near_tie_delta >= 0)
                    {
                        const int best = agent_best[agent_index];
                        credit_task =
                            best < std::numeric_limits<int>::max() / 4 &&
                            edge.lower_bound - best <=
                                room_release_near_tie_delta;
                        if (!credit_task)
                            ++room_release_priority_near_tie_skipped_edges;
                    }
                    if (credit_task)
                    {
                        edge.room_release_priority_credit = room_release_credit;
                        ++room_release_priority_credited_edges;
                        LORR_PROFILE_COUNT(
                            "combined.scheduler.room_release_priority_credited");
                    }
                }
                if (warehouse_handoff_aware)
                {
                    edge.warehouse_handoff_edge_penalty =
                        warehouse_handoff_edge_penalty(
                            *scheduler.env,
                            free_agent_locations[agent_index],
                            scheduler.env->task_pool.at(
                                free_task_ids[task_index]),
                            warehouse_handoff_penalty_weight,
                            warehouse_handoff_boundary_margin);
                    if (edge.warehouse_handoff_edge_penalty > 0)
                    {
                        warehouse_handoff_penalized_edges += 1;
                        warehouse_handoff_edge_penalty_sum +=
                            edge.warehouse_handoff_edge_penalty;
                    }
                }
                edge.assignment_score =
                    clamp_score(
                        static_cast<long long>(edge.lower_bound) +
                        edge.congestion_penalty +
                        edge.room_portal_edge_adjustment +
                        edge.room_cross_component_edge_penalty -
                        edge.room_task_age_credit -
                        edge.random_task_age_credit -
                        edge.room_release_priority_credit +
                        edge.room_portal_popularity_penalty +
                        edge.random_task_popularity_penalty +
                        edge.warehouse_handoff_edge_penalty);
                edge.agent_regret =
                    agent_second_best[agent_index] == std::numeric_limits<int>::max()
                        ? std::numeric_limits<int>::max() / 4
                        : std::max(
                              0,
                              agent_second_best[agent_index] - edge.lower_bound);
                edge.task_exclusivity =
                    task_second_best[task_index] == std::numeric_limits<int>::max()
                        ? std::numeric_limits<int>::max() / 4
                        : std::max(
                              0,
                              task_second_best[task_index] - edge.lower_bound);
                return edge;
            };

        const int top_k = std::min<int>(
            scheduler_refined_task_top_k(*scheduler.env),
            static_cast<int>(free_task_ids.size()));
        std::vector<CandidateEdge> refined_candidates;
        refined_candidates.reserve(free_agent_ids.size() * std::max(1, top_k));

        {
            LORR_PROFILE_SCOPE("combined.scheduler.refined_frontier");
            for (std::size_t agent_index = 0; agent_index < free_agent_ids.size(); ++agent_index)
            {
                std::vector<int> top_task_indices =
                    top_k_task_indices_for_agent(scores, agent_index, top_k);
                for (int task_index : top_task_indices)
                {
                    CandidateEdge edge =
                        make_candidate_edge(
                            agent_index,
                            static_cast<std::size_t>(task_index));
                    refined_candidates.push_back(edge);
                    task_popularity[task_index] += 1;
                    if (room_portal_popularity_aware)
                    {
                        const int portal_key =
                            task_portal_keys[static_cast<std::size_t>(task_index)];
                        if (portal_key >= 0)
                            portal_popularity[portal_key] += 1;
                    }
                }
            }
        }

        for (CandidateEdge& edge : refined_candidates)
        {
            for (std::size_t task_index = 0; task_index < free_task_ids.size(); ++task_index)
            {
                if (free_task_ids[task_index] == edge.task_id)
                {
                    edge.task_popularity = task_popularity[task_index];
                    if (room_portal_popularity_aware)
                    {
                        const int portal_key = task_portal_keys[task_index];
                        if (portal_key >= 0 &&
                            edge.room_portal_popularity_eligible)
                        {
                            const auto popularity_it =
                                portal_popularity.find(portal_key);
                            const int popularity =
                                popularity_it == portal_popularity.end()
                                    ? 0
                                    : popularity_it->second;
                            edge.room_portal_popularity_penalty =
                                std::min(
                                    room_portal_popularity_max,
                                    std::max(0, popularity - 1) *
                                        room_portal_popularity_weight);
                        }
                        edge.assignment_score =
                            clamp_score(
                                static_cast<long long>(edge.lower_bound) +
                                edge.congestion_penalty +
                                edge.room_portal_edge_adjustment +
                                edge.room_cross_component_edge_penalty -
                                edge.room_task_age_credit -
                                edge.random_task_age_credit -
                                edge.room_release_priority_credit +
                                edge.room_portal_popularity_penalty +
                                edge.random_task_popularity_penalty +
                                edge.warehouse_handoff_edge_penalty);
                    }
                    if (random_task_popularity_aware &&
                        edge.random_task_popularity_eligible)
                    {
                        edge.random_task_popularity_penalty =
                            std::min(
                                random_task_popularity_max,
                                std::max(0, edge.task_popularity - 1) *
                                    random_task_popularity_weight);
                        if (edge.random_task_popularity_penalty > 0)
                        {
                            random_task_popularity_penalized_edges += 1;
                            random_task_popularity_penalty_sum +=
                                edge.random_task_popularity_penalty;
                        }
                        edge.assignment_score =
                            clamp_score(
                                static_cast<long long>(edge.lower_bound) +
                                edge.congestion_penalty +
                                edge.room_portal_edge_adjustment +
                                edge.room_cross_component_edge_penalty -
                                edge.room_task_age_credit -
                                edge.random_task_age_credit -
                                edge.room_release_priority_credit +
                                edge.room_portal_popularity_penalty +
                                edge.random_task_popularity_penalty +
                                edge.warehouse_handoff_edge_penalty);
                    }
                    break;
                }
            }
        }

        auto cmp = [
                       assignment_congestion_aware,
                       room_portal_edge_aware,
                       room_cross_component_edge_aware,
                       room_task_age_credit_aware,
                       random_task_age_credit_aware,
                       room_portal_popularity_aware,
                       random_task_popularity_aware,
                       room_release_priority_aware,
                       warehouse_handoff_aware](
                       const CandidateEdge& lhs,
                       const CandidateEdge& rhs) {
            if ((assignment_congestion_aware ||
                 room_portal_edge_aware ||
                 room_cross_component_edge_aware ||
                 room_task_age_credit_aware ||
                 random_task_age_credit_aware ||
                 room_portal_popularity_aware ||
                 random_task_popularity_aware ||
                 room_release_priority_aware ||
                 warehouse_handoff_aware) &&
                lhs.assignment_score != rhs.assignment_score)
            {
                return lhs.assignment_score < rhs.assignment_score;
            }
            if (lhs.lower_bound != rhs.lower_bound)
                return lhs.lower_bound < rhs.lower_bound;
            if (assignment_congestion_aware &&
                lhs.congestion_penalty != rhs.congestion_penalty)
            {
                return lhs.congestion_penalty < rhs.congestion_penalty;
            }
            if (room_portal_edge_aware &&
                lhs.room_portal_edge_adjustment !=
                    rhs.room_portal_edge_adjustment)
            {
                return lhs.room_portal_edge_adjustment <
                       rhs.room_portal_edge_adjustment;
            }
            if (room_cross_component_edge_aware &&
                lhs.room_cross_component_edge_penalty !=
                    rhs.room_cross_component_edge_penalty)
            {
                return lhs.room_cross_component_edge_penalty <
                       rhs.room_cross_component_edge_penalty;
            }
            if (room_task_age_credit_aware &&
                lhs.room_task_age_credit != rhs.room_task_age_credit)
            {
                return lhs.room_task_age_credit > rhs.room_task_age_credit;
            }
            if (random_task_age_credit_aware &&
                lhs.random_task_age_credit != rhs.random_task_age_credit)
            {
                return lhs.random_task_age_credit > rhs.random_task_age_credit;
            }
            if (room_release_priority_aware &&
                lhs.room_release_priority_credit !=
                    rhs.room_release_priority_credit)
            {
                return lhs.room_release_priority_credit >
                       rhs.room_release_priority_credit;
            }
            if (room_portal_popularity_aware &&
                lhs.room_portal_popularity_penalty !=
                    rhs.room_portal_popularity_penalty)
            {
                return lhs.room_portal_popularity_penalty <
                       rhs.room_portal_popularity_penalty;
            }
            if (random_task_popularity_aware &&
                lhs.random_task_popularity_penalty !=
                    rhs.random_task_popularity_penalty)
            {
                return lhs.random_task_popularity_penalty <
                       rhs.random_task_popularity_penalty;
            }
            if (warehouse_handoff_aware &&
                lhs.warehouse_handoff_edge_penalty !=
                    rhs.warehouse_handoff_edge_penalty)
            {
                return lhs.warehouse_handoff_edge_penalty <
                       rhs.warehouse_handoff_edge_penalty;
            }
            if (lhs.agent_regret != rhs.agent_regret)
                return lhs.agent_regret > rhs.agent_regret;
            if (lhs.task_exclusivity != rhs.task_exclusivity)
                return lhs.task_exclusivity > rhs.task_exclusivity;
            if (lhs.task_popularity != rhs.task_popularity)
                return lhs.task_popularity < rhs.task_popularity;
            if (lhs.agent_id != rhs.agent_id)
                return lhs.agent_id < rhs.agent_id;
            return lhs.task_id < rhs.task_id;
        };

        {
            LORR_PROFILE_SCOPE("combined.scheduler.sort_refined_candidates");
            std::sort(refined_candidates.begin(), refined_candidates.end(), cmp);
        }

        const bool assignment_diagnostics_requested =
            huge_instance_assignment_diagnostics_enabled(*scheduler.env);
        const int assignment_diagnostics_timestep =
            assignment_diagnostics_requested
                ? scheduler_observed_timestep(*scheduler.env)
                : 0;
        const int assignment_diagnostics_interval =
            assignment_diagnostics_requested
                ? huge_instance_assignment_diagnostics_interval(*scheduler.env)
                : 1;
        bool assignment_diagnostics_due = false;
        if (assignment_diagnostics_requested &&
            huge_instance_assignment_diagnostics_in_window(
                *scheduler.env, assignment_diagnostics_timestep) &&
            assignment_diagnostics_timestep % assignment_diagnostics_interval == 0)
        {
            int& last_timestep =
                iron_assignment_diagnostics_last_timestep[scheduler.env];
            if (last_timestep != assignment_diagnostics_timestep)
            {
                assignment_diagnostics_due = true;
                last_timestep = assignment_diagnostics_timestep;
            }
        }

        std::unordered_set<int> remaining_agents = free_agents;
        std::unordered_set<int> remaining_tasks = free_tasks;
        std::vector<CandidateEdge> selected_refined_candidates =
            assign_from_candidates_collect(
                refined_candidates,
                proposed_schedule,
                remaining_agents,
                remaining_tasks);
        if (room_portal_repair_aware)
        {
            std::unordered_map<int, int> free_task_index;
            free_task_index.reserve(free_task_ids.size());
            for (std::size_t task_index = 0;
                 task_index < free_task_ids.size();
                 ++task_index)
            {
                free_task_index.emplace(
                    free_task_ids[task_index],
                    static_cast<int>(task_index));
            }
            repair_room_portal_duplicate_assignments(
                refined_candidates,
                selected_refined_candidates,
                proposed_schedule,
                remaining_tasks,
                free_task_index,
                task_portal_keys,
                room_portal_repair_delta,
                room_portal_repair_swaps);
        }

        const int remaining_agents_after_refined =
            static_cast<int>(remaining_agents.size());
        const int remaining_tasks_after_refined =
            static_cast<int>(remaining_tasks.size());

        std::vector<CandidateEdge> fallback_candidates;
        fallback_candidates.reserve(remaining_agents.size() * remaining_tasks.size());
        for (std::size_t agent_index = 0; agent_index < free_agent_ids.size(); ++agent_index)
        {
            int agent_id = free_agent_ids[agent_index];
            if (remaining_agents.count(agent_id) == 0)
                continue;
            for (std::size_t task_index = 0; task_index < free_task_ids.size(); ++task_index)
            {
                int task_id = free_task_ids[task_index];
                if (remaining_tasks.count(task_id) == 0)
                    continue;

                CandidateEdge edge =
                    make_candidate_edge(agent_index, task_index);
                edge.task_popularity = task_popularity[task_index];
                if (random_task_popularity_aware &&
                    random_task_popularity_fallback &&
                    edge.random_task_popularity_eligible)
                {
                    edge.random_task_popularity_penalty =
                        std::min(
                            random_task_popularity_max,
                            std::max(0, edge.task_popularity - 1) *
                                random_task_popularity_weight);
                    if (edge.random_task_popularity_penalty > 0)
                    {
                        random_task_popularity_penalized_edges += 1;
                        random_task_popularity_penalty_sum +=
                            edge.random_task_popularity_penalty;
                    }
                    edge.assignment_score =
                        clamp_score(
                            static_cast<long long>(edge.lower_bound) +
                            edge.congestion_penalty +
                            edge.room_portal_edge_adjustment +
                            edge.room_cross_component_edge_penalty -
                            edge.room_task_age_credit -
                            edge.random_task_age_credit -
                            edge.room_release_priority_credit +
                            edge.room_portal_popularity_penalty +
                            edge.random_task_popularity_penalty +
                            edge.warehouse_handoff_edge_penalty);
                }
                fallback_candidates.push_back(edge);
            }
        }

        {
            LORR_PROFILE_SCOPE("combined.scheduler.sort_fallback_candidates");
            std::sort(fallback_candidates.begin(), fallback_candidates.end(), cmp);
        }
        std::vector<CandidateEdge> selected_fallback_candidates;
        if (assignment_diagnostics_due)
        {
            selected_fallback_candidates =
                assign_from_candidates_collect(
                    fallback_candidates,
                    proposed_schedule,
                    remaining_agents,
                    remaining_tasks);
        }
        else
        {
            assign_from_candidates(
                fallback_candidates,
                proposed_schedule,
                remaining_agents,
                remaining_tasks);
        }

        if (assignment_diagnostics_due)
        {
            struct AssignmentDiagnosticsStats
            {
                int selected_edges = 0;
                long long lower_bound_sum = 0;
                int lower_bound_max = 0;
                long long assignment_score_sum = 0;
                int assignment_score_max = 0;
                long long congestion_penalty_sum = 0;
                int congestion_penalty_max = 0;
                long long agent_regret_sum = 0;
                int agent_regret_max = 0;
                long long task_exclusivity_sum = 0;
                int task_exclusivity_max = 0;
                long long task_popularity_sum = 0;
                int task_popularity_max = 0;
                int high_regret_edges = 0;
                int high_exclusivity_edges = 0;
                int high_popularity_edges = 0;
            };
            auto add_assignment_diagnostics_edges =
                [](AssignmentDiagnosticsStats& stats,
                   const std::vector<CandidateEdge>& edges) {
                    for (const CandidateEdge& edge : edges)
                    {
                        ++stats.selected_edges;
                        stats.lower_bound_sum += edge.lower_bound;
                        stats.lower_bound_max =
                            std::max(stats.lower_bound_max, edge.lower_bound);
                        stats.assignment_score_sum += edge.assignment_score;
                        stats.assignment_score_max =
                            std::max(
                                stats.assignment_score_max,
                                edge.assignment_score);
                        stats.congestion_penalty_sum += edge.congestion_penalty;
                        stats.congestion_penalty_max =
                            std::max(
                                stats.congestion_penalty_max,
                                edge.congestion_penalty);
                        const int bounded_agent_regret =
                            std::min(edge.agent_regret, 1000000);
                        const int bounded_task_exclusivity =
                            std::min(edge.task_exclusivity, 1000000);
                        stats.agent_regret_sum += bounded_agent_regret;
                        stats.agent_regret_max =
                            std::max(
                                stats.agent_regret_max,
                                bounded_agent_regret);
                        stats.task_exclusivity_sum += bounded_task_exclusivity;
                        stats.task_exclusivity_max =
                            std::max(
                                stats.task_exclusivity_max,
                                bounded_task_exclusivity);
                        stats.task_popularity_sum += edge.task_popularity;
                        stats.task_popularity_max =
                            std::max(
                                stats.task_popularity_max,
                                edge.task_popularity);
                        if (bounded_agent_regret >= 20)
                            ++stats.high_regret_edges;
                        if (bounded_task_exclusivity >= 20)
                            ++stats.high_exclusivity_edges;
                        if (edge.task_popularity >= 8)
                            ++stats.high_popularity_edges;
                    }
                };
            AssignmentDiagnosticsStats assignment_stats;
            add_assignment_diagnostics_edges(
                assignment_stats, selected_refined_candidates);
            add_assignment_diagnostics_edges(
                assignment_stats, selected_fallback_candidates);
            const int final_remaining_agents =
                static_cast<int>(remaining_agents.size());
            const int final_remaining_tasks =
                static_cast<int>(remaining_tasks.size());
            const int matched_edges =
                static_cast<int>(free_agent_ids.size()) - final_remaining_agents;
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_agents",
                static_cast<int>(free_agent_ids.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_tasks",
                static_cast<int>(free_task_ids.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_refined_edges",
                static_cast<int>(refined_candidates.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_refined_selected",
                static_cast<int>(selected_refined_candidates.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_fallback_edges",
                static_cast<int>(fallback_candidates.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_fallback_selected",
                static_cast<int>(selected_fallback_candidates.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_remaining_tasks",
                final_remaining_tasks);
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_agent_regret_sum",
                static_cast<int>(std::min<long long>(
                    assignment_stats.agent_regret_sum,
                    std::numeric_limits<int>::max())));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_task_exclusivity_sum",
                static_cast<int>(std::min<long long>(
                    assignment_stats.task_exclusivity_sum,
                    std::numeric_limits<int>::max())));
            LORR_PROFILE_ADD(
                "combined.scheduler.iron_assignment_diag_task_popularity_sum",
                static_cast<int>(std::min<long long>(
                    assignment_stats.task_popularity_sum,
                    std::numeric_limits<int>::max())));
            if (scheduler_benchmark_diag_enabled())
            {
                std::cout
                    << "[LORR_IRON_ASSIGNMENT_DIAGNOSTIC]"
                    << " timestep=" << assignment_diagnostics_timestep
                    << " agents=" << static_cast<int>(free_agent_ids.size())
                    << " tasks=" << static_cast<int>(free_task_ids.size())
                    << " matched=" << matched_edges
                    << " refined_edges="
                    << static_cast<int>(refined_candidates.size())
                    << " refined_selected="
                    << static_cast<int>(selected_refined_candidates.size())
                    << " fallback_edges="
                    << static_cast<int>(fallback_candidates.size())
                    << " fallback_selected="
                    << static_cast<int>(selected_fallback_candidates.size())
                    << " remaining_agents_after_refined="
                    << remaining_agents_after_refined
                    << " remaining_tasks_after_refined="
                    << remaining_tasks_after_refined
                    << " remaining_agents_final=" << final_remaining_agents
                    << " remaining_tasks_final=" << final_remaining_tasks
                    << " lower_sum="
                    << assignment_stats.lower_bound_sum
                    << " lower_max="
                    << assignment_stats.lower_bound_max
                    << " score_sum="
                    << assignment_stats.assignment_score_sum
                    << " score_max="
                    << assignment_stats.assignment_score_max
                    << " congestion_penalty_sum="
                    << assignment_stats.congestion_penalty_sum
                    << " congestion_penalty_max="
                    << assignment_stats.congestion_penalty_max
                    << " agent_regret_sum="
                    << assignment_stats.agent_regret_sum
                    << " agent_regret_max="
                    << assignment_stats.agent_regret_max
                    << " high_regret_edges="
                    << assignment_stats.high_regret_edges
                    << " task_exclusivity_sum="
                    << assignment_stats.task_exclusivity_sum
                    << " task_exclusivity_max="
                    << assignment_stats.task_exclusivity_max
                    << " high_exclusivity_edges="
                    << assignment_stats.high_exclusivity_edges
                    << " task_popularity_sum="
                    << assignment_stats.task_popularity_sum
                    << " task_popularity_max="
                    << assignment_stats.task_popularity_max
                    << " high_popularity_edges="
                    << assignment_stats.high_popularity_edges
                    << " top_k=" << top_k
                    << std::endl;
            }
        }

        if (assignment_congestion_aware)
        {
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_tasks",
                static_cast<int>(free_task_ids.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_agents",
                static_cast<int>(free_agent_ids.size()));
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_task_penalty_tasks",
                assignment_task_congestion_penalty_tasks);
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_task_raw_sum",
                static_cast<int>(std::min<long long>(
                    assignment_task_congestion_raw_sum,
                    std::numeric_limits<int>::max())));
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_task_penalty_sum",
                static_cast<int>(std::min<long long>(
                    assignment_task_congestion_penalty_sum,
                    std::numeric_limits<int>::max())));
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_agent_raw_sum",
                static_cast<int>(std::min<long long>(
                    assignment_agent_congestion_raw_sum,
                    std::numeric_limits<int>::max())));
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_edges",
                assignment_congestion_edge_count);
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_penalized_edges",
                assignment_congestion_penalized_edges);
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_edge_penalty_sum",
                static_cast<int>(std::min<long long>(
                    assignment_congestion_edge_penalty_sum,
                    std::numeric_limits<int>::max())));
            LORR_PROFILE_ADD(
                "combined.scheduler.assignment_congestion_max_edge_penalty",
                assignment_congestion_max_edge_penalty_seen);
            if (scheduler_benchmark_diag_enabled())
            {
                const int observed_timestep =
                    scheduler_observed_timestep(*scheduler.env);
                std::cout
                    << "[LORR_ASSIGNMENT_CONGESTION_SCHEDULER]"
                    << " timestep=" << observed_timestep
                    << " agents=" << static_cast<int>(free_agent_ids.size())
                    << " tasks=" << static_cast<int>(free_task_ids.size())
                    << " refined_edges="
                    << static_cast<int>(refined_candidates.size())
                    << " fallback_edges="
                    << static_cast<int>(fallback_candidates.size())
                    << " penalized_edges="
                    << assignment_congestion_penalized_edges
                    << " edge_penalty_sum="
                    << assignment_congestion_edge_penalty_sum
                    << " max_edge_penalty="
                    << assignment_congestion_max_edge_penalty_seen
                    << " task_raw_sum="
                    << assignment_task_congestion_raw_sum
                    << " task_penalty_sum="
                    << assignment_task_congestion_penalty_sum
                    << " agent_raw_sum="
                    << assignment_agent_congestion_raw_sum
                    << " task_weight="
                    << assignment_congestion_task_weight
                    << " agent_weight="
                    << assignment_congestion_agent_weight
                    << " divisor="
                    << assignment_congestion_divisor
                    << " cap="
                    << assignment_congestion_max_penalty
                    << " bin_size="
                    << assignment_congestion_bin_size
                    << std::endl;
            }
        }
        if (warehouse_handoff_aware)
        {
            LORR_PROFILE_ADD(
                "combined.scheduler.warehouse_handoff_penalized_edges",
                warehouse_handoff_penalized_edges);
            LORR_PROFILE_ADD(
                "combined.scheduler.warehouse_handoff_edge_penalty_sum",
                static_cast<int>(std::min<long long>(
                    warehouse_handoff_edge_penalty_sum,
                    std::numeric_limits<int>::max())));
            if (scheduler_benchmark_diag_enabled())
            {
                const int observed_timestep =
                    scheduler_observed_timestep(*scheduler.env);
                std::cout
                    << "[LORR_WAREHOUSE_HANDOFF]"
                    << " timestep=" << observed_timestep
                    << " penalized_edges="
                    << warehouse_handoff_penalized_edges
                    << " penalty_sum="
                    << warehouse_handoff_edge_penalty_sum
                    << " weight="
                    << warehouse_handoff_penalty_weight
                    << " boundary_margin="
                    << warehouse_handoff_boundary_margin
                    << std::endl;
            }
        }
        if (random_task_popularity_aware)
        {
            LORR_PROFILE_ADD(
                "combined.scheduler.random_task_popularity_penalized_edges",
                random_task_popularity_penalized_edges);
            LORR_PROFILE_ADD(
                "combined.scheduler.random_task_popularity_penalty_sum",
                static_cast<int>(std::min<long long>(
                    random_task_popularity_penalty_sum,
                    std::numeric_limits<int>::max())));
            if (scheduler_benchmark_diag_enabled())
            {
                std::cout
                    << "[LORR_RANDOM_TASK_POPULARITY_SCHEDULER]"
                    << " timestep=" << random_task_popularity_timestep
                    << " weight=" << random_task_popularity_weight
                    << " cap=" << random_task_popularity_max
                    << " start=" << random_task_popularity_start
                    << " end=" << random_task_popularity_end
                    << " fallback="
                    << (random_task_popularity_fallback ? 1 : 0)
                    << " near_tie_delta="
                    << random_task_popularity_near_tie_delta
                    << " penalized_edges="
                    << random_task_popularity_penalized_edges
                    << " penalty_sum="
                    << random_task_popularity_penalty_sum
                    << std::endl;
            }
        }
        if (random_task_age_credit_aware)
        {
            LORR_PROFILE_ADD(
                "combined.scheduler.random_task_age_credit_tasks",
                random_task_age_credit_tasks);
            LORR_PROFILE_ADD(
                "combined.scheduler.random_task_age_credit_sum",
                static_cast<int>(std::min<long long>(
                    random_task_age_credit_sum,
                    std::numeric_limits<int>::max())));
            if (scheduler_benchmark_diag_enabled())
            {
                std::cout
                    << "[LORR_RANDOM_TASK_AGE_CREDIT_SCHEDULER]"
                    << " timestep=" << random_age_credit_timestep
                    << " divisor=" << random_age_credit_divisor
                    << " max=" << random_age_credit_max
                    << " start=" << random_age_credit_start
                    << " end=" << random_age_credit_end
                    << " credited_tasks=" << random_task_age_credit_tasks
                    << " credit_sum=" << random_task_age_credit_sum
                    << std::endl;
            }
        }
        if (room_release_priority_aware)
        {
            LORR_PROFILE_ADD(
                "combined.scheduler.room_release_priority_credited_edges",
                room_release_priority_credited_edges);
            LORR_PROFILE_ADD(
                "combined.scheduler.room_release_priority_near_tie_skipped_edges",
                room_release_priority_near_tie_skipped_edges);
            if (scheduler_benchmark_diag_enabled())
            {
                std::cout
                    << "[LORR_ROOM_RELEASE_PRIORITY_SCHEDULER]"
                    << " timestep=" << room_release_timestep
                    << " credit=" << room_release_credit
                    << " max_budget=" << room_release_max_budget
                    << " radius=" << room_release_radius
                    << " active_portal_limit="
                    << room_release_active_portal_limit
                    << " near_tie_delta="
                    << room_release_near_tie_delta
                    << " assignment_budget=" << assignment_budget
                    << " active_portals="
                    << static_cast<int>(
                           room_release_active_portal_counts.size())
                    << " credited_edges="
                    << room_release_priority_credited_edges
                    << " near_tie_skipped_edges="
                    << room_release_priority_near_tie_skipped_edges
                    << std::endl;
            }
        }

        free_agents = std::move(remaining_agents);
        free_tasks = std::move(remaining_tasks);
    }
}

} // namespace CombinedTrackScheduler
