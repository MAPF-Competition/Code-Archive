#include "combined_track_iron_architecture.hpp"

#include <algorithm>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include "Profile.h"
#include "combined_track_profile.h"

namespace CombinedTrackIronArchitecture {
namespace {

struct LongAdmissionOwnerRecord
{
    int agent_id = -1;
    int task_id = -1;
    int assigned_timestep = 0;
    int pickup_cost = 0;
    int remaining_cost = 0;
    int total_cost = 0;
    int initial_distance = -1;
    int last_distance = -1;
    int last_target_location = -1;
};

struct Bucket4RawOwnerProgressState
{
    int last_emit_timestep = -1;
};

std::unordered_map<const SharedEnvironment*, std::vector<LongAdmissionOwnerRecord>>
    long_admission_owner_records;
std::unordered_map<const SharedEnvironment*, std::vector<LongAdmissionOwnerRecord>>
    near_completion_owner_records;
std::unordered_map<const SharedEnvironment*, std::vector<LongAdmissionOwnerRecord>>
    bucket4_raw_owner_records;
std::unordered_map<const SharedEnvironment*, Bucket4RawOwnerProgressState>
    bucket4_raw_owner_progress_states;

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

bool explicitly_disabled(const char* name)
{
    const char* raw = std::getenv(name);
    return raw != nullptr && raw[0] != '\0' && std::string(raw) == "0";
}

int scene_env_int(
    const SharedEnvironment& env,
    const std::string& suffix,
    const char* global_name,
    int default_value)
{
    return CombinedTrackProfile::scene_scoped_env_int_or_default(
        env,
        suffix,
        env_int_or_default(global_name, default_value));
}

bool is_iron_harvest(const SharedEnvironment& env)
{
    return CombinedTrackProfile::scene_matches_profile(
        env,
        CombinedTrackProfile::SceneProfile::IronHarvest);
}

int cost_bucket(int cost)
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

int manhattan_distance(const SharedEnvironment& env, int lhs, int rhs)
{
    if (env.cols <= 0 || lhs < 0 || rhs < 0)
        return std::numeric_limits<int>::max() / 4;
    const int lhs_row = lhs / env.cols;
    const int lhs_col = lhs % env.cols;
    const int rhs_row = rhs / env.cols;
    const int rhs_col = rhs % env.cols;
    return std::abs(lhs_row - rhs_row) + std::abs(lhs_col - rhs_col);
}

int owner_current_target_location(
    const SharedEnvironment& env,
    int task_id)
{
    const auto task_it = env.task_pool.find(task_id);
    if (task_it == env.task_pool.end())
        return -1;
    const Task& task = task_it->second;
    if (task.idx_next_loc < 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return -1;
    }
    return task.locations[task.idx_next_loc];
}

int owner_current_distance(
    const SharedEnvironment& env,
    int agent_id,
    int task_id)
{
    if (agent_id < 0 ||
        agent_id >= static_cast<int>(env.curr_states.size()))
    {
        return -1;
    }
    const int target = owner_current_target_location(env, task_id);
    if (target < 0)
        return -1;
    const int distance =
        manhattan_distance(env, env.curr_states[agent_id].location, target);
    if (distance >= std::numeric_limits<int>::max() / 8)
        return -1;
    return distance;
}

} // namespace

bool enabled(const SharedEnvironment& env)
{
    if (!is_iron_harvest(env))
        return false;
    return scene_env_int(
               env,
               "IRON_GUIDANCE_RHPP_ARCHITECTURE_ENABLE",
               "LORR_IRON_GUIDANCE_RHPP_ARCHITECTURE_ENABLE",
               1) != 0;
}

bool planner_enabled_by_default(const SharedEnvironment& env)
{
    return enabled(env) && !explicitly_disabled("LORR_COMBINED_PLANNER_ENABLE");
}

bool scheduler_enabled_by_default(const SharedEnvironment& env)
{
    return enabled(env) && !explicitly_disabled("LORR_COMBINED_SCHEDULER_ENABLE");
}

int rolling_horizon_window(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            5000,
            scene_env_int(
                env,
                "IRON_GUIDANCE_RHPP_ROLLING_HORIZON_WINDOW",
                "LORR_IRON_GUIDANCE_RHPP_ROLLING_HORIZON_WINDOW",
                50)));
}

int rolling_horizon_replan_interval(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            256,
            scene_env_int(
                env,
                "IRON_GUIDANCE_RHPP_REPLAN_INTERVAL",
                "LORR_IRON_GUIDANCE_RHPP_REPLAN_INTERVAL",
                1)));
}

int assignment_congestion_weight(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            32,
            scene_env_int(
                env,
                "IRON_GUIDANCE_RHPP_ASSIGNMENT_CONGESTION_WEIGHT",
                "LORR_IRON_GUIDANCE_RHPP_ASSIGNMENT_CONGESTION_WEIGHT",
                1)));
}

int completion_congestion_start_timestep(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_env_int(
                env,
                "IRON_GUIDANCE_RHPP_COMPLETION_CONGESTION_START_TIMESTEP",
                "LORR_IRON_GUIDANCE_RHPP_COMPLETION_CONGESTION_START_TIMESTEP",
                0)));
}

bool default_fallback_safe_forward_repair_enabled(const SharedEnvironment& env)
{
    return enabled(env) &&
           scene_env_int(
               env,
               "IRON_GUIDANCE_RHPP_DEFAULT_FALLBACK_SAFE_FORWARD_REPAIR",
               "LORR_IRON_GUIDANCE_RHPP_DEFAULT_FALLBACK_SAFE_FORWARD_REPAIR",
               0) != 0;
}

int default_fallback_safe_forward_repair_budget(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            512,
            scene_env_int(
                env,
                "IRON_GUIDANCE_RHPP_DEFAULT_FALLBACK_SAFE_FORWARD_REPAIR_BUDGET",
                "LORR_IRON_GUIDANCE_RHPP_DEFAULT_FALLBACK_SAFE_FORWARD_REPAIR_BUDGET",
                8)));
}

int default_fallback_safe_forward_repair_min_distance(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_env_int(
                env,
                "IRON_GUIDANCE_RHPP_DEFAULT_FALLBACK_SAFE_FORWARD_REPAIR_MIN_DISTANCE",
                "LORR_IRON_GUIDANCE_RHPP_DEFAULT_FALLBACK_SAFE_FORWARD_REPAIR_MIN_DISTANCE",
                32)));
}

bool long_admission_owner_route_slot_enabled(const SharedEnvironment& env)
{
    return enabled(env) &&
           scene_env_int(
               env,
               "IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_ENABLE",
               "LORR_IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_ENABLE",
               0) != 0;
}

bool near_completion_owner_route_slot_enabled(const SharedEnvironment& env)
{
    return enabled(env) &&
           scene_env_int(
               env,
               "IRON_NEAR_COMPLETION_OWNER_ROUTE_SLOT_ENABLE",
               "LORR_IRON_NEAR_COMPLETION_OWNER_ROUTE_SLOT_ENABLE",
               0) != 0;
}

bool bucket4_raw_owner_route_slot_enabled(const SharedEnvironment& env)
{
    return enabled(env) &&
           scene_env_int(
               env,
               "IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_ENABLE",
               "LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_ENABLE",
               0) != 0;
}

bool bucket4_raw_owner_progress_diagnostics_enabled(
    const SharedEnvironment& env)
{
    return enabled(env) &&
           scene_env_int(
               env,
               "IRON_BUCKET4_RAW_OWNER_PROGRESS_DIAGNOSTICS_ENABLE",
               "LORR_IRON_BUCKET4_RAW_OWNER_PROGRESS_DIAGNOSTICS_ENABLE",
               0) != 0;
}

int bucket4_raw_owner_progress_diagnostics_interval(
    const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            5000,
            scene_env_int(
                env,
                "IRON_BUCKET4_RAW_OWNER_PROGRESS_DIAGNOSTICS_INTERVAL",
                "LORR_IRON_BUCKET4_RAW_OWNER_PROGRESS_DIAGNOSTICS_INTERVAL",
                1000)));
}

bool long_admission_owner_frontier_priority_enabled(
    const SharedEnvironment& env)
{
    return enabled(env) &&
           scene_env_int(
               env,
               "IRON_LONG_ADMISSION_OWNER_FRONTIER_PRIORITY_ENABLE",
               "LORR_IRON_LONG_ADMISSION_OWNER_FRONTIER_PRIORITY_ENABLE",
               0) != 0;
}

bool long_admission_owner_tracking_enabled(const SharedEnvironment& env)
{
    return long_admission_owner_route_slot_enabled(env) ||
           long_admission_owner_frontier_priority_enabled(env);
}

int long_admission_owner_route_slot_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_env_int(
                env,
                "IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_START_TIMESTEP",
                "LORR_IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_START_TIMESTEP",
                500)));
}

int long_admission_owner_frontier_priority_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_env_int(
                env,
                "IRON_LONG_ADMISSION_OWNER_FRONTIER_PRIORITY_START_TIMESTEP",
                "LORR_IRON_LONG_ADMISSION_OWNER_FRONTIER_PRIORITY_START_TIMESTEP",
                500)));
}

int long_admission_owner_frontier_priority_bonus(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            1000000,
            scene_env_int(
                env,
                "IRON_LONG_ADMISSION_OWNER_FRONTIER_PRIORITY_BONUS",
                "LORR_IRON_LONG_ADMISSION_OWNER_FRONTIER_PRIORITY_BONUS",
                100000)));
}

int long_admission_owner_route_slot_ttl(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            5000,
            scene_env_int(
                env,
                "IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_TTL",
                "LORR_IRON_LONG_ADMISSION_OWNER_ROUTE_SLOT_TTL",
                400)));
}

int near_completion_owner_route_slot_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_env_int(
                env,
                "IRON_NEAR_COMPLETION_OWNER_ROUTE_SLOT_START_TIMESTEP",
                "LORR_IRON_NEAR_COMPLETION_OWNER_ROUTE_SLOT_START_TIMESTEP",
                500)));
}

int near_completion_owner_route_slot_ttl(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            5000,
            scene_env_int(
                env,
                "IRON_NEAR_COMPLETION_OWNER_ROUTE_SLOT_TTL",
                "LORR_IRON_NEAR_COMPLETION_OWNER_ROUTE_SLOT_TTL",
                300)));
}

int bucket4_raw_owner_route_slot_start_timestep(
    const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            20000,
            scene_env_int(
                env,
                "IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_START_TIMESTEP",
                "LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_START_TIMESTEP",
                500)));
}

int bucket4_raw_owner_route_slot_ttl(const SharedEnvironment& env)
{
    return std::max(
        1,
        std::min(
            5000,
            scene_env_int(
                env,
                "IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_TTL",
                "LORR_IRON_BUCKET4_RAW_OWNER_ROUTE_SLOT_TTL",
                500)));
}

int near_completion_owner_max_total_cost(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_env_int(
                env,
                "IRON_NEAR_COMPLETION_OWNER_MAX_TOTAL_COST",
                "LORR_IRON_NEAR_COMPLETION_OWNER_MAX_TOTAL_COST",
                300)));
}

int near_completion_owner_max_remaining_cost(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_env_int(
                env,
                "IRON_NEAR_COMPLETION_OWNER_MAX_REMAINING_COST",
                "LORR_IRON_NEAR_COMPLETION_OWNER_MAX_REMAINING_COST",
                300)));
}

int bucket4_raw_owner_max_total_cost(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_env_int(
                env,
                "IRON_BUCKET4_RAW_OWNER_MAX_TOTAL_COST",
                "LORR_IRON_BUCKET4_RAW_OWNER_MAX_TOTAL_COST",
                448)));
}

int bucket4_raw_owner_max_remaining_cost(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            4096,
            scene_env_int(
                env,
                "IRON_BUCKET4_RAW_OWNER_MAX_REMAINING_COST",
                "LORR_IRON_BUCKET4_RAW_OWNER_MAX_REMAINING_COST",
                448)));
}

int long_admission_owner_min_total_bucket(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            7,
            scene_env_int(
                env,
                "IRON_LONG_ADMISSION_OWNER_MIN_TOTAL_BUCKET",
                "LORR_IRON_LONG_ADMISSION_OWNER_MIN_TOTAL_BUCKET",
                5)));
}

int long_admission_owner_min_remaining_bucket(const SharedEnvironment& env)
{
    return std::max(
        0,
        std::min(
            7,
            scene_env_int(
                env,
                "IRON_LONG_ADMISSION_OWNER_MIN_REMAINING_BUCKET",
                "LORR_IRON_LONG_ADMISSION_OWNER_MIN_REMAINING_BUCKET",
                5)));
}

void prune_long_admission_owners(
    const SharedEnvironment& env,
    int timestep)
{
    auto state_it = long_admission_owner_records.find(&env);
    if (state_it == long_admission_owner_records.end())
        return;
    const int ttl = long_admission_owner_route_slot_ttl(env);
    std::vector<LongAdmissionOwnerRecord>& records = state_it->second;
    records.erase(
        std::remove_if(
            records.begin(),
            records.end(),
            [&](const LongAdmissionOwnerRecord& record) {
                return record.agent_id < 0 ||
                       record.task_id < 0 ||
                       timestep - record.assigned_timestep > ttl;
            }),
        records.end());
}

void record_long_admission_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id,
    int pickup_cost,
    int remaining_cost,
    int total_cost)
{
    if (!long_admission_owner_tracking_enabled(env))
    {
        return;
    }
    int start_timestep = std::numeric_limits<int>::max();
    if (long_admission_owner_route_slot_enabled(env))
    {
        start_timestep =
            std::min(start_timestep, long_admission_owner_route_slot_start_timestep(env));
    }
    if (long_admission_owner_frontier_priority_enabled(env))
    {
        start_timestep =
            std::min(start_timestep, long_admission_owner_frontier_priority_start_timestep(env));
    }
    if (timestep < start_timestep)
        return;
    const int total_bucket = cost_bucket(total_cost);
    const int remaining_bucket = cost_bucket(remaining_cost);
    if (total_bucket < long_admission_owner_min_total_bucket(env) ||
        remaining_bucket < long_admission_owner_min_remaining_bucket(env))
    {
        return;
    }

    prune_long_admission_owners(env, timestep);
    std::vector<LongAdmissionOwnerRecord>& records =
        long_admission_owner_records[&env];
    for (LongAdmissionOwnerRecord& record : records)
    {
        if (record.agent_id == agent_id)
        {
            record.task_id = task_id;
            record.assigned_timestep = timestep;
            record.pickup_cost = pickup_cost;
            record.remaining_cost = remaining_cost;
            record.total_cost = total_cost;
            LORR_PROFILE_COUNT(
                "combined.iron_architecture.long_admission_owner_updated");
            return;
        }
    }

    records.push_back(
        LongAdmissionOwnerRecord{
            agent_id,
            task_id,
            timestep,
            pickup_cost,
            remaining_cost,
            total_cost});
    LORR_PROFILE_COUNT(
        "combined.iron_architecture.long_admission_owner_recorded");
}

bool is_long_admission_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id)
{
    if (!long_admission_owner_tracking_enabled(env))
        return false;
    prune_long_admission_owners(env, timestep);
    const auto state_it = long_admission_owner_records.find(&env);
    if (state_it == long_admission_owner_records.end())
        return false;
    for (const LongAdmissionOwnerRecord& record : state_it->second)
    {
        if (record.agent_id == agent_id && record.task_id == task_id)
            return true;
    }
    return false;
}

void prune_near_completion_owners(
    const SharedEnvironment& env,
    int timestep)
{
    auto state_it = near_completion_owner_records.find(&env);
    if (state_it == near_completion_owner_records.end())
        return;
    const int ttl = near_completion_owner_route_slot_ttl(env);
    std::vector<LongAdmissionOwnerRecord>& records = state_it->second;
    records.erase(
        std::remove_if(
            records.begin(),
            records.end(),
            [&](const LongAdmissionOwnerRecord& record) {
                return record.agent_id < 0 ||
                       record.task_id < 0 ||
                       timestep - record.assigned_timestep > ttl;
            }),
        records.end());
}

void record_near_completion_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id,
    int pickup_cost,
    int remaining_cost,
    int total_cost)
{
    if (!near_completion_owner_route_slot_enabled(env))
        return;
    if (timestep < near_completion_owner_route_slot_start_timestep(env))
        return;
    if (total_cost > near_completion_owner_max_total_cost(env) ||
        remaining_cost > near_completion_owner_max_remaining_cost(env))
    {
        return;
    }

    prune_near_completion_owners(env, timestep);
    std::vector<LongAdmissionOwnerRecord>& records =
        near_completion_owner_records[&env];
    for (LongAdmissionOwnerRecord& record : records)
    {
        if (record.agent_id == agent_id)
        {
            record.task_id = task_id;
            record.assigned_timestep = timestep;
            record.pickup_cost = pickup_cost;
            record.remaining_cost = remaining_cost;
            record.total_cost = total_cost;
            LORR_PROFILE_COUNT(
                "combined.iron_architecture.near_completion_owner_updated");
            return;
        }
    }

    records.push_back(
        LongAdmissionOwnerRecord{
            agent_id,
            task_id,
            timestep,
            pickup_cost,
            remaining_cost,
            total_cost});
    LORR_PROFILE_COUNT(
        "combined.iron_architecture.near_completion_owner_recorded");
}

bool is_near_completion_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id)
{
    if (!near_completion_owner_route_slot_enabled(env))
        return false;
    prune_near_completion_owners(env, timestep);
    const auto state_it = near_completion_owner_records.find(&env);
    if (state_it == near_completion_owner_records.end())
        return false;
    for (const LongAdmissionOwnerRecord& record : state_it->second)
    {
        if (record.agent_id == agent_id && record.task_id == task_id)
            return true;
    }
    return false;
}

void prune_bucket4_raw_owners(
    const SharedEnvironment& env,
    int timestep)
{
    auto state_it = bucket4_raw_owner_records.find(&env);
    if (state_it == bucket4_raw_owner_records.end())
        return;
    const int ttl = bucket4_raw_owner_route_slot_ttl(env);
    std::vector<LongAdmissionOwnerRecord>& records = state_it->second;
    records.erase(
        std::remove_if(
            records.begin(),
            records.end(),
            [&](const LongAdmissionOwnerRecord& record) {
                return record.agent_id < 0 ||
                       record.task_id < 0 ||
                       timestep - record.assigned_timestep > ttl;
            }),
        records.end());
}

void record_bucket4_raw_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id,
    int pickup_cost,
    int remaining_cost,
    int total_cost)
{
    if (!bucket4_raw_owner_route_slot_enabled(env) &&
        !bucket4_raw_owner_progress_diagnostics_enabled(env))
        return;
    if (timestep < bucket4_raw_owner_route_slot_start_timestep(env))
        return;
    const int total_bucket = cost_bucket(total_cost);
    const int remaining_bucket = cost_bucket(remaining_cost);
    if (total_bucket != 4 && remaining_bucket != 4)
        return;
    const int max_total_cost = bucket4_raw_owner_max_total_cost(env);
    const int max_remaining_cost = bucket4_raw_owner_max_remaining_cost(env);
    if (max_total_cost > 0 && total_cost > max_total_cost)
        return;
    if (max_remaining_cost > 0 && remaining_cost > max_remaining_cost)
        return;

    prune_bucket4_raw_owners(env, timestep);
    std::vector<LongAdmissionOwnerRecord>& records =
        bucket4_raw_owner_records[&env];
    const int current_target = owner_current_target_location(env, task_id);
    const int current_distance =
        owner_current_distance(env, agent_id, task_id);
    for (LongAdmissionOwnerRecord& record : records)
    {
        if (record.agent_id == agent_id)
        {
            record.task_id = task_id;
            record.assigned_timestep = timestep;
            record.pickup_cost = pickup_cost;
            record.remaining_cost = remaining_cost;
            record.total_cost = total_cost;
            record.initial_distance = current_distance;
            record.last_distance = current_distance;
            record.last_target_location = current_target;
            LORR_PROFILE_COUNT(
                "combined.iron_architecture.bucket4_raw_owner_updated");
            return;
        }
    }

    records.push_back(
        LongAdmissionOwnerRecord{
            agent_id,
            task_id,
            timestep,
            pickup_cost,
            remaining_cost,
            total_cost,
            current_distance,
            current_distance,
            current_target});
    LORR_PROFILE_COUNT(
        "combined.iron_architecture.bucket4_raw_owner_recorded");
}

bool is_bucket4_raw_owner(
    const SharedEnvironment& env,
    int timestep,
    int agent_id,
    int task_id)
{
    if (!bucket4_raw_owner_route_slot_enabled(env))
        return false;
    prune_bucket4_raw_owners(env, timestep);
    const auto state_it = bucket4_raw_owner_records.find(&env);
    if (state_it == bucket4_raw_owner_records.end())
        return false;
    for (const LongAdmissionOwnerRecord& record : state_it->second)
    {
        if (record.agent_id == agent_id && record.task_id == task_id)
            return true;
    }
    return false;
}

void emit_bucket4_raw_owner_progress_diagnostics_if_due(
    const SharedEnvironment& env,
    int timestep)
{
    if (!bucket4_raw_owner_progress_diagnostics_enabled(env))
        return;
    const int interval = bucket4_raw_owner_progress_diagnostics_interval(env);
    Bucket4RawOwnerProgressState& state =
        bucket4_raw_owner_progress_states[&env];
    if (state.last_emit_timestep >= 0 &&
        timestep - state.last_emit_timestep < interval)
    {
        return;
    }
    state.last_emit_timestep = timestep;

    prune_bucket4_raw_owners(env, timestep);
    auto state_it = bucket4_raw_owner_records.find(&env);
    std::vector<LongAdmissionOwnerRecord>* records =
        state_it == bucket4_raw_owner_records.end() ? nullptr : &state_it->second;

    int records_count = 0;
    int completed = 0;
    int still_assigned = 0;
    int changed_owner = 0;
    int missing_agent = 0;
    int missing_task = 0;
    int improving = 0;
    int flat = 0;
    int worse = 0;
    int target_changed = 0;
    int no_previous_distance = 0;
    int age_ge_500 = 0;
    int age_ge_1000 = 0;
    long long assigned_distance_sum = 0;
    long long current_distance_sum = 0;
    long long improvement_sum = 0;

    if (records != nullptr)
    {
        records_count = static_cast<int>(records->size());
        for (LongAdmissionOwnerRecord& record : *records)
        {
            const int age = timestep - record.assigned_timestep;
            if (age >= 500)
                age_ge_500 += 1;
            if (age >= 1000)
                age_ge_1000 += 1;
            if (record.agent_id < 0 ||
                record.agent_id >= static_cast<int>(env.curr_states.size()) ||
                record.agent_id >=
                    static_cast<int>(env.curr_task_schedule.size()))
            {
                missing_agent += 1;
                continue;
            }
            const auto task_it = env.task_pool.find(record.task_id);
            if (task_it == env.task_pool.end() ||
                task_it->second.idx_next_loc >=
                    static_cast<int>(task_it->second.locations.size()))
            {
                completed += 1;
                continue;
            }
            if (env.curr_task_schedule[record.agent_id] != record.task_id)
            {
                changed_owner += 1;
                continue;
            }
            const int target = owner_current_target_location(env, record.task_id);
            const int current_distance =
                owner_current_distance(env, record.agent_id, record.task_id);
            if (target < 0 || current_distance < 0)
            {
                missing_task += 1;
                continue;
            }
            still_assigned += 1;
            assigned_distance_sum += std::max(0, record.initial_distance);
            current_distance_sum += current_distance;
            if (record.last_distance < 0)
            {
                no_previous_distance += 1;
                record.last_distance = current_distance;
                record.last_target_location = target;
                continue;
            }
            if (record.last_target_location != target)
            {
                target_changed += 1;
                record.last_distance = current_distance;
                record.last_target_location = target;
                continue;
            }
            const int interval_improvement =
                record.last_distance - current_distance;
            improvement_sum += interval_improvement;
            if (interval_improvement > 0)
                improving += 1;
            else if (interval_improvement == 0)
                flat += 1;
            else
                worse += 1;
            record.last_distance = current_distance;
            record.last_target_location = target;
        }
    }

    LORR_PROFILE_ADD(
        "combined.iron_architecture.bucket4_raw_owner_progress_records",
        records_count);
    LORR_PROFILE_ADD(
        "combined.iron_architecture.bucket4_raw_owner_progress_completed",
        completed);
    LORR_PROFILE_ADD(
        "combined.iron_architecture.bucket4_raw_owner_progress_still_assigned",
        still_assigned);
    LORR_PROFILE_ADD(
        "combined.iron_architecture.bucket4_raw_owner_progress_changed_owner",
        changed_owner);
    LORR_PROFILE_ADD(
        "combined.iron_architecture.bucket4_raw_owner_progress_improving",
        improving);
    LORR_PROFILE_ADD(
        "combined.iron_architecture.bucket4_raw_owner_progress_flat",
        flat);
    LORR_PROFILE_ADD(
        "combined.iron_architecture.bucket4_raw_owner_progress_worse",
        worse);
    LORR_PROFILE_ADD(
        "combined.iron_architecture.bucket4_raw_owner_progress_target_changed",
        target_changed);

    std::cout << "[LORR_IRON_BUCKET4_RAW_OWNER_PROGRESS]"
              << " timestep=" << timestep
              << " records=" << records_count
              << " completed=" << completed
              << " still_assigned=" << still_assigned
              << " changed_owner=" << changed_owner
              << " missing_agent=" << missing_agent
              << " missing_task=" << missing_task
              << " improving=" << improving
              << " flat=" << flat
              << " worse=" << worse
              << " target_changed=" << target_changed
              << " no_previous_distance=" << no_previous_distance
              << " age_ge_500=" << age_ge_500
              << " age_ge_1000=" << age_ge_1000
              << " assigned_distance_sum=" << assigned_distance_sum
              << " current_distance_sum=" << current_distance_sum
              << " improvement_sum=" << improvement_sum
              << std::endl;
}

const char* lane_name()
{
    return "iron_guidance_rhpp_v0";
}

void record_planner_entry(const SharedEnvironment& env)
{
    if (!enabled(env))
        return;
    LORR_PROFILE_COUNT("combined.planner.iron_guidance_rhpp_architecture_enabled");
    LORR_PROFILE_ADD(
        "combined.planner.iron_guidance_rhpp_window",
        rolling_horizon_window(env));
    LORR_PROFILE_ADD(
        "combined.planner.iron_guidance_rhpp_replan_interval",
        rolling_horizon_replan_interval(env));
    if (default_fallback_safe_forward_repair_enabled(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_guidance_rhpp_default_fallback_safe_forward_repair_enabled");
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_default_fallback_safe_forward_repair_budget",
            default_fallback_safe_forward_repair_budget(env));
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_default_fallback_safe_forward_repair_min_distance",
            default_fallback_safe_forward_repair_min_distance(env));
    }
    if (long_admission_owner_route_slot_enabled(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_guidance_rhpp_long_admission_owner_route_slot_enabled");
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_long_admission_owner_ttl",
            long_admission_owner_route_slot_ttl(env));
    }
    if (near_completion_owner_route_slot_enabled(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_guidance_rhpp_near_completion_owner_route_slot_enabled");
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_near_completion_owner_ttl",
            near_completion_owner_route_slot_ttl(env));
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_near_completion_owner_max_total_cost",
            near_completion_owner_max_total_cost(env));
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_near_completion_owner_max_remaining_cost",
            near_completion_owner_max_remaining_cost(env));
    }
    if (bucket4_raw_owner_route_slot_enabled(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_guidance_rhpp_bucket4_raw_owner_route_slot_enabled");
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_bucket4_raw_owner_ttl",
            bucket4_raw_owner_route_slot_ttl(env));
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_bucket4_raw_owner_max_total_cost",
            bucket4_raw_owner_max_total_cost(env));
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_bucket4_raw_owner_max_remaining_cost",
            bucket4_raw_owner_max_remaining_cost(env));
    }
    if (long_admission_owner_frontier_priority_enabled(env))
    {
        LORR_PROFILE_COUNT(
            "combined.planner.iron_guidance_rhpp_long_admission_owner_frontier_priority_enabled");
        LORR_PROFILE_ADD(
            "combined.planner.iron_guidance_rhpp_long_admission_owner_frontier_priority_bonus",
            long_admission_owner_frontier_priority_bonus(env));
    }
}

void record_scheduler_entry(const SharedEnvironment& env)
{
    if (!enabled(env))
        return;
    LORR_PROFILE_COUNT("combined.scheduler.iron_guidance_rhpp_architecture_enabled");
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_guidance_rhpp_assignment_congestion_weight",
        assignment_congestion_weight(env));
    LORR_PROFILE_ADD(
        "combined.scheduler.iron_guidance_rhpp_completion_congestion_start_timestep",
        completion_congestion_start_timestep(env));
    if (long_admission_owner_route_slot_enabled(env))
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_guidance_rhpp_long_admission_owner_route_slot_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_guidance_rhpp_long_admission_owner_min_total_bucket",
            long_admission_owner_min_total_bucket(env));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_guidance_rhpp_long_admission_owner_min_remaining_bucket",
            long_admission_owner_min_remaining_bucket(env));
    }
    if (near_completion_owner_route_slot_enabled(env))
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_guidance_rhpp_near_completion_owner_route_slot_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_guidance_rhpp_near_completion_owner_max_total_cost",
            near_completion_owner_max_total_cost(env));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_guidance_rhpp_near_completion_owner_max_remaining_cost",
            near_completion_owner_max_remaining_cost(env));
    }
    if (bucket4_raw_owner_route_slot_enabled(env))
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_guidance_rhpp_bucket4_raw_owner_route_slot_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_guidance_rhpp_bucket4_raw_owner_max_total_cost",
            bucket4_raw_owner_max_total_cost(env));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_guidance_rhpp_bucket4_raw_owner_max_remaining_cost",
            bucket4_raw_owner_max_remaining_cost(env));
    }
    if (long_admission_owner_frontier_priority_enabled(env))
    {
        LORR_PROFILE_COUNT(
            "combined.scheduler.iron_guidance_rhpp_long_admission_owner_frontier_priority_enabled");
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_guidance_rhpp_long_admission_owner_min_total_bucket",
            long_admission_owner_min_total_bucket(env));
        LORR_PROFILE_ADD(
            "combined.scheduler.iron_guidance_rhpp_long_admission_owner_min_remaining_bucket",
            long_admission_owner_min_remaining_bucket(env));
    }
}

} // namespace CombinedTrackIronArchitecture
