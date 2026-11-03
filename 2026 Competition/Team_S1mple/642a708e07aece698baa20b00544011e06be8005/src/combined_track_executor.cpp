#include "combined_track_executor.h"

#include <algorithm>
#include <cassert>
#include <cctype>
#include <climits>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <sstream>
#include <string>

#include "combined_track_cuda.h"
#include "combined_track_profile.h"
#include "default_executor.h"
#include "Profile.h"

namespace CombinedTrackExecutor {
namespace {

bool has_valid_system_state(const Executor& executor)
{
    return executor.env != nullptr &&
           executor.env->num_of_agents >= 0 &&
           executor.env->system_states.size() ==
               static_cast<std::size_t>(executor.env->num_of_agents);
}

void rebuild_idle_dependency_state(Executor& executor)
{
    if (executor.env == nullptr)
        return;

    executor.tpg.clear();
    executor.tpg.resize(executor.env->map.size());
    executor.previous_locations.assign(executor.env->num_of_agents, -1);

    if (!has_valid_system_state(executor))
        return;

    for (int agent_id = 0; agent_id < executor.env->num_of_agents; ++agent_id)
    {
        const int location = executor.env->system_states[agent_id].location;
        if (location < 0 || location >= static_cast<int>(executor.tpg.size()))
            continue;
        executor.tpg[location].push_back(agent_id);
        executor.previous_locations[agent_id] = location;
    }
}

bool has_pending_staged_actions(const Executor& executor)
{
    if (executor.env == nullptr ||
        executor.env->staged_actions.size() !=
            static_cast<std::size_t>(executor.env->num_of_agents))
    {
        return false;
    }

    for (const auto& actions : executor.env->staged_actions)
    {
        if (!actions.empty())
            return true;
    }
    return false;
}

bool env_flag_enabled(const char* name, bool default_value)
{
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0')
        return default_value;
    return std::string(value) != "0";
}

std::string lower_copy(std::string value)
{
    std::transform(
        value.begin(),
        value.end(),
        value.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return value;
}

bool token_list_contains(const std::string& raw, const std::string& needle)
{
    std::stringstream stream(raw);
    std::string token;
    while (std::getline(stream, token, ','))
    {
        token = lower_copy(token);
        token.erase(
            std::remove_if(
                token.begin(),
                token.end(),
                [](unsigned char c) { return std::isspace(c) != 0; }),
            token.end());
        if (token == needle)
            return true;
    }
    return false;
}

bool official_default_restore_profile(const std::string& profile)
{
    const char* raw =
        std::getenv("LORR_OFFICIAL_DEFAULT_EXECUTOR_RESTORE_PROFILES");
    if (raw != nullptr && raw[0] != '\0')
    {
        const std::string profiles = lower_copy(raw);
        if (token_list_contains(profiles, "none") ||
            token_list_contains(profiles, "off"))
        {
            return false;
        }
        if (token_list_contains(profiles, "all") ||
            token_list_contains(profiles, profile))
        {
            return true;
        }
        if (profile == "warehouse" &&
            (token_list_contains(profiles, "fulfill") ||
             token_list_contains(profiles, "sortation")))
        {
            return true;
        }
        if (profile == "iron_harvest" &&
            (token_list_contains(profiles, "iron") ||
             token_list_contains(profiles, "harvest")))
        {
            return true;
        }
        return false;
    }

    return profile == "city" ||
           profile == "warehouse" ||
           profile == "iron_harvest" ||
           profile == "maze" ||
           profile == "random" ||
           profile == "room";
}

bool official_default_executor_restore_enabled(const Executor& executor)
{
    if (executor.env == nullptr)
        return false;
    if (!env_flag_enabled("LORR_OFFICIAL_DEFAULT_EXECUTOR_RESTORE_ENABLE", true))
        return false;
    return official_default_restore_profile(
        CombinedTrackProfile::classify_scene(*executor.env).profile_name);
}

bool combined_executor_enabled(const Executor& executor)
{
    if (executor.env == nullptr)
        return false;
    if (!CombinedTrackProfile::component_enabled(
        *executor.env,
        "LORR_COMBINED_EXECUTOR_ENABLE",
        CombinedTrackProfile::Component::Executor))
    {
        return false;
    }

    const CombinedTrackProfile::SceneClassification scene =
        CombinedTrackProfile::classify_scene(*executor.env);
    if (scene.profile == CombinedTrackProfile::SceneProfile::Warehouse)
    {
        return env_flag_enabled(
            "LORR_WAREHOUSE_EXPERIMENTAL_EXECUTOR_ENABLE",
            false);
    }
    if (scene.profile == CombinedTrackProfile::SceneProfile::IronHarvest)
    {
        return env_flag_enabled(
            "LORR_IRON_HARVEST_EXPERIMENTAL_EXECUTOR_ENABLE",
            false);
    }
    if (scene.profile == CombinedTrackProfile::SceneProfile::Game)
    {
        if (env_flag_enabled("LORR_GAME_EXPERIMENTAL_EXECUTOR_ENABLE", false))
            return true;
        return env_flag_enabled("LORR_ORZ_EXPERIMENTAL_EXECUTOR_ENABLE", false);
    }
    return true;
}

bool env_override_int(const char* name, int& value)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return false;

    char* end = nullptr;
    const long parsed = std::strtol(raw, &end, 10);
    if (end == raw)
        return false;

    value = static_cast<int>(parsed);
    return true;
}

bool executor_boundary_trace_matches(int timestep)
{
    int exact_timestep = -1;
    int begin_timestep = -1;
    int end_timestep = -1;
    env_override_int("LORR_EXECUTOR_BOUNDARY_TRACE_TIMESTEP", exact_timestep);
    env_override_int("LORR_EXECUTOR_BOUNDARY_TRACE_TIMESTEP_BEGIN", begin_timestep);
    env_override_int("LORR_EXECUTOR_BOUNDARY_TRACE_TIMESTEP_END", end_timestep);

    const bool exact_enabled = exact_timestep >= 0;
    const bool range_enabled = begin_timestep >= 0 && end_timestep >= 0;
    if (!exact_enabled && !range_enabled &&
        !env_flag_enabled("LORR_EXECUTOR_BOUNDARY_TRACE_ENABLE", false))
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

void mix_executor_trace_value(std::uint64_t& hash, int value)
{
    const std::uint64_t mixed =
        static_cast<std::uint64_t>(static_cast<std::uint32_t>(value));
    hash ^= mixed + 0x9e3779b97f4a7c15ULL + (hash << 6) + (hash >> 2);
}

int executor_action_trace_value(Action action)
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

std::uint64_t hash_executor_actions(
    const std::vector<std::vector<Action>>& actions)
{
    std::uint64_t hash = 1469598103934665603ULL;
    mix_executor_trace_value(hash, static_cast<int>(actions.size()));
    for (std::size_t agent = 0; agent < actions.size(); ++agent)
    {
        mix_executor_trace_value(hash, static_cast<int>(agent));
        mix_executor_trace_value(hash, static_cast<int>(actions[agent].size()));
        for (Action action : actions[agent])
        {
            mix_executor_trace_value(hash, executor_action_trace_value(action));
        }
    }
    return hash;
}

std::uint64_t hash_executor_states(const std::vector<State>& states)
{
    std::uint64_t hash = 1469598103934665603ULL;
    mix_executor_trace_value(hash, static_cast<int>(states.size()));
    for (std::size_t agent = 0; agent < states.size(); ++agent)
    {
        const State& state = states[agent];
        mix_executor_trace_value(hash, static_cast<int>(agent));
        mix_executor_trace_value(hash, state.location);
        mix_executor_trace_value(hash, state.orientation);
        mix_executor_trace_value(hash, state.timestep);
        mix_executor_trace_value(hash, state.delay.inDelay ? 1 : 0);
    }
    return hash;
}

std::uint64_t hash_executor_previous_locations(
    const std::vector<int>& previous_locations)
{
    std::uint64_t hash = 1469598103934665603ULL;
    mix_executor_trace_value(hash, static_cast<int>(previous_locations.size()));
    for (std::size_t agent = 0; agent < previous_locations.size(); ++agent)
    {
        mix_executor_trace_value(hash, static_cast<int>(agent));
        mix_executor_trace_value(hash, previous_locations[agent]);
    }
    return hash;
}

std::uint64_t hash_executor_commands(
    const std::vector<ExecutionCommand>& commands)
{
    std::uint64_t hash = 1469598103934665603ULL;
    mix_executor_trace_value(hash, static_cast<int>(commands.size()));
    for (std::size_t agent = 0; agent < commands.size(); ++agent)
    {
        mix_executor_trace_value(hash, static_cast<int>(agent));
        mix_executor_trace_value(hash, commands[agent] == ExecutionCommand::GO ? 1 : 0);
    }
    return hash;
}

int count_executor_nonwait_actions(const std::vector<std::vector<Action>>& actions)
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

int count_executor_go_commands(const std::vector<ExecutionCommand>& commands)
{
    int count = 0;
    for (ExecutionCommand command : commands)
    {
        if (command == ExecutionCommand::GO)
            count += 1;
    }
    return count;
}

void emit_executor_boundary_trace(
    const Executor& executor,
    const char* phase,
    const std::vector<std::vector<Action>>* plan,
    const std::vector<std::vector<Action>>* staged_actions,
    const std::vector<ExecutionCommand>* commands,
    int appended_nonwait,
    int throttle_skips,
    int throttle_agents)
{
    if (executor.env == nullptr ||
        !executor_boundary_trace_matches(executor.env->system_timestep))
    {
        return;
    }

    const std::uint64_t plan_hash =
        plan != nullptr ? hash_executor_actions(*plan) : 0;
    const std::uint64_t staged_hash =
        staged_actions != nullptr ? hash_executor_actions(*staged_actions) : 0;
    const std::uint64_t system_hash =
        hash_executor_states(executor.env->system_states);
    const std::uint64_t predicted_hash =
        hash_executor_states(executor.predicted_states);
    const std::uint64_t previous_hash =
        hash_executor_previous_locations(executor.previous_locations);
    const std::uint64_t command_hash =
        commands != nullptr ? hash_executor_commands(*commands) : 0;
    const int plan_nonwait =
        plan != nullptr ? count_executor_nonwait_actions(*plan) : 0;
    const int staged_nonwait =
        staged_actions != nullptr ? count_executor_nonwait_actions(*staged_actions) : 0;
    const int go_commands =
        commands != nullptr ? count_executor_go_commands(*commands) : 0;

    std::cout << "[LORR_EXECUTOR_BOUNDARY_TRACE]"
              << " timestep=" << executor.env->system_timestep
              << " phase=" << phase
              << " plan_hash=" << plan_hash
              << " plan_nonwait=" << plan_nonwait
              << " staged_hash=" << staged_hash
              << " staged_nonwait=" << staged_nonwait
              << " system_hash=" << system_hash
              << " predicted_hash=" << predicted_hash
              << " previous_hash=" << previous_hash
              << " command_hash=" << command_hash
              << " go_commands=" << go_commands
              << " appended_nonwait=" << appended_nonwait
              << " throttle_skips=" << throttle_skips
              << " throttle_agents=" << throttle_agents
              << std::endl;
}

int large_instance_staged_action_cap(const Executor& executor)
{
    if (!combined_executor_enabled(executor))
        return 0;

    if (executor.env == nullptr)
        return 0;

    const bool huge_instance =
        executor.env->num_of_agents >= 5000 &&
        executor.env->map.size() >= 1000000;
    int value = huge_instance ? 6 : 0;
    env_override_int("LORR_HUGE_STAGED_ACTION_CAP", value);
    if (!env_flag_enabled("LORR_HUGE_STAGED_ACTION_CAP_ENABLE", true))
        return 0;
    if (value < 0)
        value = 0;
    if (value > 64)
        value = 64;
    return value;
}

int executor_trace_agent()
{
    int value = -1;
    env_override_int("LORR_EXECUTOR_TRACE_AGENT", value);
    return value;
}

void emit_executor_agent_trace(
    const Executor& executor,
    int agent_id,
    const char* reason,
    int next_location = -1,
    int blocker_id = -1)
{
    if (agent_id != executor_trace_agent())
        return;
    if (executor.env == nullptr ||
        agent_id < 0 ||
        agent_id >= static_cast<int>(executor.env->system_states.size()))
    {
        return;
    }

    const State& state = executor.env->system_states[agent_id];
    const std::size_t staged_count =
        agent_id < static_cast<int>(executor.env->staged_actions.size())
            ? executor.env->staged_actions[agent_id].size()
            : 0;
    std::cout << "[LORR_EXECUTOR_TRACE]"
              << " timestep=" << executor.env->system_timestep
              << " agent=" << agent_id
              << " reason=" << reason
              << " location=" << state.location
              << " orientation=" << state.orientation
              << " next_location=" << next_location
              << " blocker=" << blocker_id
              << " staged_count=" << staged_count
              << std::endl;
}

bool dependency_state_ready(const Executor& executor)
{
    if (executor.env == nullptr)
        return false;
    if (executor.previous_locations.size() !=
        static_cast<std::size_t>(executor.env->num_of_agents))
    {
        return false;
    }
    if (executor.tpg.size() != executor.env->map.size())
        return false;

    for (int agent_id = 0; agent_id < executor.env->num_of_agents; ++agent_id)
    {
        const int previous_location = executor.previous_locations[agent_id];
        if (previous_location < 0 ||
            previous_location >= static_cast<int>(executor.tpg.size()))
        {
            return false;
        }
        if (executor.tpg[previous_location].empty() ||
            executor.tpg[previous_location].front() != agent_id)
        {
            return false;
        }
    }

    return true;
}

bool validate_grid_move(
    const SharedEnvironment& env,
    int location,
    int next_location)
{
    if (location < 0 ||
        location >= static_cast<int>(env.map.size()) ||
        next_location < 0 ||
        next_location >= static_cast<int>(env.map.size()))
    {
        return false;
    }
    if (env.map[location] == 1 || env.map[next_location] == 1)
        return false;

    const int row = location / env.cols;
    const int col = location % env.cols;
    const int next_row = next_location / env.cols;
    const int next_col = next_location % env.cols;
    return std::abs(row - next_row) + std::abs(col - next_col) == 1;
}

bool try_staged_forward_next_location(
    const Executor& executor,
    int agent_id,
    int& next_location)
{
    if (executor.env == nullptr ||
        agent_id < 0 ||
        agent_id >= static_cast<int>(executor.env->system_states.size()))
    {
        return false;
    }

    const State& state = executor.env->system_states[agent_id];
    if (state.orientation < 0 || state.orientation >= 4)
        return false;

    const int moves[4] = {1, executor.env->cols, -1, -executor.env->cols};
    next_location = state.location + moves[state.orientation];
    return validate_grid_move(*executor.env, state.location, next_location);
}

void remove_agent_from_tpg_location(
    Executor& executor,
    int location,
    int agent_id)
{
    if (location < 0 || location >= static_cast<int>(executor.tpg.size()))
        return;
    auto& agents = executor.tpg[location];
    for (auto it = agents.begin(); it != agents.end(); ++it)
    {
        if (*it == agent_id)
        {
            agents.erase(it);
            return;
        }
    }
}

} // namespace

void initialize(Executor& executor, int preprocess_time_limit)
{
    LORR_PROFILE_SCOPE("combined.executor.initialize");
    if (official_default_executor_restore_enabled(executor))
    {
        LORR_PROFILE_COUNT("combined.executor.official_default_restore_initialize");
        DefaultPlanner::execute_initialize(preprocess_time_limit, executor.env);
        return;
    }

    if (combined_executor_enabled(executor))
        CombinedTrackCuda::initialize_runtime(*executor.env);
    executor.tpg.resize(executor.env->map.size());
    executor.previous_locations.resize(executor.env->num_of_agents, -1);
    if (executor.process_plan_type == APPEND_WINDOW)
    {
        executor.window_size =
            executor.env->min_planner_communication_time /
            (executor.env->action_time * executor.env->max_counter);
        if (executor.window_size < 1)
            executor.window_size = 1;
    }
    else if (executor.process_plan_type == APPEND_ONE)
    {
        executor.window_size = 1;
    }
    else
    {
        executor.window_size = INT_MAX;
    }
    if (combined_executor_enabled(executor))
        CombinedTrackCuda::score_executor_frontier(*executor.env, executor.window_size);
}

vector<State> process_new_plan(
    Executor& executor,
    int sync_time_limit,
    Plan& plan_struct,
    vector<vector<Action>>& staged_actions)
{
    LORR_PROFILE_SCOPE("combined.executor.process_new_plan");
    if (official_default_executor_restore_enabled(executor))
    {
        LORR_PROFILE_COUNT("combined.executor.official_default_restore_process_new_plan");
        return DefaultPlanner::execute_process_new_plan(
            sync_time_limit,
            plan_struct,
            staged_actions,
            executor.env);
    }

    (void) sync_time_limit;
    if (executor.predicted_states.size() != executor.env->num_of_agents)
    {
        executor.predicted_states = executor.env->system_states;
    }

    auto curr_states = executor.predicted_states;

    if (executor.env->system_timestep == 0)
    {
        for (int i = 0; i < executor.env->num_of_agents; i++)
        {
            executor.tpg[executor.env->curr_states[i].location].push_back(i);
            executor.previous_locations[i] = executor.env->system_states[i].location;
        }
    }

    if (combined_executor_enabled(executor))
        CombinedTrackCuda::score_executor_frontier(*executor.env, executor.window_size);

    int moves[4] = {1, executor.env->cols, -1, -executor.env->cols};
    std::vector<std::vector<Action>> plan = plan_struct.actions;
    const int staged_action_cap = large_instance_staged_action_cap(executor);
    std::vector<int> staged_action_counts(staged_actions.size(), 0);
    std::vector<char> staged_action_throttled(staged_actions.size(), 0);
    int initial_staged_nonwait = 0;
    int initial_staged_at_cap_agents = 0;
    int initial_staged_max = 0;
    int appended_nonwait = 0;
    int throttle_skips = 0;
    int throttle_agents = 0;
    emit_executor_boundary_trace(
        executor,
        "process_new_plan_begin",
        &plan,
        &staged_actions,
        nullptr,
        0,
        0,
        0);
    if (staged_action_cap > 0)
    {
        for (std::size_t agent = 0; agent < staged_actions.size(); ++agent)
        {
            int count = 0;
            for (Action action : staged_actions[agent])
            {
                if (action != Action::W && action != Action::NA)
                    count += 1;
            }
            staged_action_counts[agent] = count;
            initial_staged_nonwait += count;
            initial_staged_max = std::max(initial_staged_max, count);
            if (count >= staged_action_cap)
                initial_staged_at_cap_agents += 1;
        }
    }

    for (int timestep = 0; timestep < plan[0].size(); timestep++)
    {
        for (int i = 0; i < plan.size(); i++)
        {
            Action action = plan[i][timestep];
            if (staged_action_cap > 0 &&
                i < static_cast<int>(staged_action_counts.size()) &&
                action != Action::NA &&
                action != Action::W &&
                staged_action_counts[i] >= staged_action_cap)
            {
                if (!staged_action_throttled[i])
                {
                    staged_action_throttled[i] = 1;
                    throttle_agents += 1;
                }
                throttle_skips += 1;
                action = Action::W;
            }

            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            if (action == Action::FW)
            {
                new_location = new_location + moves[curr_states[i].orientation];
                executor.tpg[new_location].push_back(i);
            }
            else if (action == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            }
            else if (action == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
            }
            executor.predicted_states[i].location = new_location;
            executor.predicted_states[i].orientation = new_orientation;
            executor.predicted_states[i].timestep += 1;
            curr_states[i] = executor.predicted_states[i];
            if (action != Action::NA && action != Action::W)
            {
                staged_actions[i].push_back(action);
                if (i < static_cast<int>(staged_action_counts.size()))
                    staged_action_counts[i] += 1;
                appended_nonwait += 1;
            }
        }
    }
    LORR_PROFILE_ADD("combined.executor.staged_action_cap", staged_action_cap);
    LORR_PROFILE_ADD("combined.executor.staged_action_throttle_skips", throttle_skips);
    LORR_PROFILE_ADD("combined.executor.staged_action_throttle_agents", throttle_agents);
    if (staged_action_cap > 0)
    {
        std::cout << "[LORR_EXECUTOR_STAGED_ACTION]"
                  << " cap=" << staged_action_cap
                  << " initial_nonwait=" << initial_staged_nonwait
                  << " initial_at_cap_agents=" << initial_staged_at_cap_agents
                  << " initial_max=" << initial_staged_max
                  << " appended_nonwait=" << appended_nonwait
                  << " throttle_skips=" << throttle_skips
                  << " throttle_agents=" << throttle_agents
                  << std::endl;
    }
    emit_executor_boundary_trace(
        executor,
        "process_new_plan_end",
        &plan,
        &staged_actions,
        nullptr,
        appended_nonwait,
        throttle_skips,
        throttle_agents);
    return executor.predicted_states;
}

void next_command(
    Executor& executor,
    int exec_time_limit,
    std::vector<ExecutionCommand>& agent_command)
{
    LORR_PROFILE_SCOPE("combined.executor.next_command");
    if (official_default_executor_restore_enabled(executor))
    {
        LORR_PROFILE_COUNT("combined.executor.official_default_restore_next_command");
        DefaultPlanner::execute_next_command(
            exec_time_limit,
            agent_command,
            executor.env);
        return;
    }

    (void) exec_time_limit;
    agent_command.assign(executor.env->num_of_agents, ExecutionCommand::STOP);

    if (!has_valid_system_state(executor))
        return;

    if (executor.env->staged_actions.size() !=
        static_cast<std::size_t>(executor.env->num_of_agents))
    {
        executor.env->staged_actions.resize(executor.env->num_of_agents);
    }

    if (!dependency_state_ready(executor))
    {
        rebuild_idle_dependency_state(executor);
    }

    if (!has_pending_staged_actions(executor))
    {
        emit_executor_boundary_trace(
            executor,
            "next_command_no_pending",
            nullptr,
            &executor.env->staged_actions,
            &agent_command,
            0,
            0,
            0);
        return;
    }

    emit_executor_boundary_trace(
        executor,
        "next_command_begin",
        nullptr,
        &executor.env->staged_actions,
        &agent_command,
        0,
        0,
        0);

    for (int i = 0; i < executor.env->system_states.size(); i++)
    {
        int prev_location = executor.previous_locations[i];
        int curr_location = executor.env->system_states[i].location;
        if (prev_location < 0 ||
            prev_location >= static_cast<int>(executor.tpg.size()) ||
            executor.tpg[prev_location].empty() ||
            executor.tpg[prev_location].front() != i)
        {
            rebuild_idle_dependency_state(executor);
            prev_location = executor.previous_locations[i];
            if (prev_location < 0 ||
                prev_location >= static_cast<int>(executor.tpg.size()) ||
                executor.tpg[prev_location].empty() ||
                executor.tpg[prev_location].front() != i)
            {
                emit_executor_boundary_trace(
                    executor,
                    "next_command_rebuild_failed",
                    nullptr,
                    &executor.env->staged_actions,
                    &agent_command,
                    0,
                    0,
                    0);
                return;
            }
        }
        if (prev_location != curr_location && executor.tpg[prev_location].front() == i)
        {
            executor.tpg[prev_location].pop_front();
            executor.previous_locations[i] = curr_location;
        }
    }

    vector<bool> decided(executor.env->num_of_agents, false);
    for (int i = 0; i < executor.env->system_states.size(); i++)
    {
        if (!decided[i])
            mcp(executor, i, decided, agent_command);
    }
    emit_executor_boundary_trace(
        executor,
        "next_command_end",
        nullptr,
        &executor.env->staged_actions,
        &agent_command,
        0,
        0,
        0);
}

bool mcp(
    Executor& executor,
    int agent_id,
    vector<bool>& curr_decision,
    std::vector<ExecutionCommand>& agent_command)
{
    LORR_PROFILE_COUNT("combined.executor.mcp.calls");
    if (executor.env->staged_actions[agent_id].empty())
    {
        emit_executor_agent_trace(executor, agent_id, "empty_staged");
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    else if (executor.env->staged_actions[agent_id].front() != Action::FW)
    {
        emit_executor_agent_trace(executor, agent_id, "turn_or_wait_action");
        agent_command[agent_id] = ExecutionCommand::GO;
        curr_decision[agent_id] = true;
        return false;
    }
    else
    {
        int next_location = -1;
        if (!try_staged_forward_next_location(executor, agent_id, next_location))
        {
            LORR_PROFILE_COUNT("combined.executor.discard_invalid_staged_forward");
            emit_executor_agent_trace(
                executor, agent_id, "invalid_staged_forward", next_location);
            if (!executor.env->staged_actions[agent_id].empty())
                executor.env->staged_actions[agent_id].erase(
                    executor.env->staged_actions[agent_id].begin());
            remove_agent_from_tpg_location(executor, next_location, agent_id);
            agent_command[agent_id] = ExecutionCommand::STOP;
            curr_decision[agent_id] = true;
            return false;
        }

        if (executor.tpg[next_location].empty() || executor.tpg[next_location].front() == agent_id)
        {
            emit_executor_agent_trace(
                executor, agent_id, "forward_go", next_location);
            agent_command[agent_id] = ExecutionCommand::GO;
            curr_decision[agent_id] = true;
            return true;
        }
        else
        {
            const int blocker_id = executor.tpg[next_location].front();
            emit_executor_agent_trace(
                executor, agent_id, "forward_blocked", next_location, blocker_id);
            agent_command[agent_id] = ExecutionCommand::STOP;
            curr_decision[agent_id] = true;
            return false;
        }
    }
}

} // namespace CombinedTrackExecutor
