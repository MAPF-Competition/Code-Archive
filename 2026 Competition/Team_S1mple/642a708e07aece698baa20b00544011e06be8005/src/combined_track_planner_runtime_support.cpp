#include "combined_track_planner_runtime_support.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <iostream>
#include <vector>

#include "Profile.h"
#include "combined_track_profile.h"
#include "const.h"
#include "pibt.h"

namespace CombinedTrackPlanner {

bool env_flag_enabled(const char* name, bool default_value)
{
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0')
        return default_value;
    return std::string(value) != "0";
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

std::string uppercase_env_token(std::string value)
{
    std::replace(value.begin(), value.end(), '-', '_');
    std::transform(
        value.begin(),
        value.end(),
        value.begin(),
        [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return value;
}

std::vector<std::string> scoped_env_keys(
    const SharedEnvironment& env,
    const std::string& suffix)
{
    const std::string normalized_suffix = uppercase_env_token(suffix);
    std::vector<std::string> keys;
    const std::string official_profile_instance =
        CombinedTrackProfile::scene_official_profile_instance_name(env);
    const std::string official_instance =
        CombinedTrackProfile::scene_official_instance_name(env);
    if (!official_profile_instance.empty())
    {
        keys.push_back(
            "LORR_" + uppercase_env_token(official_profile_instance) + "_" +
            normalized_suffix);
    }
    if (!official_instance.empty())
    {
        keys.push_back(
            "LORR_" + uppercase_env_token(official_instance) + "_" +
            normalized_suffix);
    }
    keys.insert(keys.end(), {
        "LORR_" +
            uppercase_env_token(CombinedTrackProfile::scene_profile_instance_name(env)) +
            "_" + normalized_suffix,
        "LORR_" +
            uppercase_env_token(CombinedTrackProfile::scene_instance_name(env)) +
            "_" + normalized_suffix,
        "LORR_" +
            uppercase_env_token(CombinedTrackProfile::scene_map_token(env)) +
            "_" + normalized_suffix,
        "LORR_" +
            uppercase_env_token(CombinedTrackProfile::scene_profile_agent_scale_name(env)) +
            "_" + normalized_suffix,
        "LORR_" +
            uppercase_env_token(CombinedTrackProfile::scene_profile_name(env)) +
            "_" + normalized_suffix,
        "LORR_" +
            uppercase_env_token(CombinedTrackProfile::scene_agent_scale_name(env)) +
            "_" + normalized_suffix,
    });
    return keys;
}

bool env_scoped_flag_enabled(
    const SharedEnvironment& env,
    const std::string& suffix,
    bool default_value)
{
    for (const std::string& key : scoped_env_keys(env, suffix))
    {
        const char* raw = std::getenv(key.c_str());
        if (raw != nullptr && raw[0] != '\0')
            return std::string(raw) != "0";
    }
    return default_value;
}

bool env_scoped_override_int(
    const SharedEnvironment& env,
    const std::string& suffix,
    int& value)
{
    for (const std::string& key : scoped_env_keys(env, suffix))
    {
        if (env_override_int(key.c_str(), value))
            return true;
    }
    return false;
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

namespace {

bool is_sparse_open_map_name(const std::string& map_name)
{
    return CombinedTrackProfile::map_name_matches_sparse_open_family(map_name);
}

bool planner_debug_markers_enabled()
{
    if (env_flag_enabled("LORR_DEBUG_DIAGNOSTICS", false))
        return true;
    return env_flag_enabled("LORR_CUDA_DEBUG_MARKERS", false);
}

State rollout_next_state_simple_for_default(
    const State& state,
    Action action,
    const SharedEnvironment& env)
{
    State next = state;
    next.timestep = state.timestep + 1;

    if (action == Action::CR)
    {
        next.orientation = (state.orientation + 1) % 4;
        return next;
    }
    if (action == Action::CCR)
    {
        next.orientation = (state.orientation + 3) % 4;
        return next;
    }
    if (action != Action::FW)
        return next;

    int delta = 0;
    if (state.orientation == 0)
        delta = 1;
    else if (state.orientation == 1)
        delta = env.cols;
    else if (state.orientation == 2)
        delta = -1;
    else if (state.orientation == 3)
        delta = -env.cols;

    const int next_location = state.location + delta;
    if (next_location >= 0 &&
        next_location < static_cast<int>(env.map.size()) &&
        DefaultPlanner::validateMove(state.location, next_location, &env))
    {
        next.location = next_location;
    }
    return next;
}

bool try_forward_next_location_for_default(
    const SharedEnvironment& env,
    const State& state,
    int& next_location)
{
    if (state.location < 0 ||
        state.location >= static_cast<int>(env.map.size()) ||
        state.orientation < 0 ||
        state.orientation >= 4)
    {
        return false;
    }

    int delta = 0;
    if (state.orientation == 0)
        delta = 1;
    else if (state.orientation == 1)
        delta = env.cols;
    else if (state.orientation == 2)
        delta = -1;
    else if (state.orientation == 3)
        delta = -env.cols;

    next_location = state.location + delta;
    return next_location >= 0 &&
           next_location < static_cast<int>(env.map.size()) &&
           next_location != state.location &&
           DefaultPlanner::validateMove(state.location, next_location, &env);
}

bool room_portal_yield_postprocess_enabled(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return false;
    }
    if (!env_flag_enabled("LORR_ROOM_PORTAL_YIELD_POSTPROCESS_ENABLE", false))
        return false;

    int start_timestep = 0;
    env_override_int("LORR_ROOM_PORTAL_YIELD_POSTPROCESS_START_TIMESTEP", start_timestep);
    int end_timestep = 0;
    env_override_int("LORR_ROOM_PORTAL_YIELD_POSTPROCESS_END_TIMESTEP", end_timestep);
    if (env.curr_timestep < start_timestep)
        return false;
    return end_timestep <= 0 || env.curr_timestep <= end_timestep;
}

int room_portal_yield_radius()
{
    int radius = 1;
    env_override_int("LORR_ROOM_PORTAL_YIELD_POSTPROCESS_RADIUS", radius);
    return std::max(0, std::min(4, radius));
}

int room_portal_yield_max_yields()
{
    int max_yields = 8;
    env_override_int("LORR_ROOM_PORTAL_YIELD_POSTPROCESS_MAX_YIELDS", max_yields);
    return std::max(0, max_yields);
}

int room_portal_yield_max_agents_per_portal()
{
    int max_agents = 1;
    env_override_int("LORR_ROOM_PORTAL_YIELD_POSTPROCESS_MAX_AGENTS_PER_PORTAL", max_agents);
    return std::max(1, max_agents);
}

int room_portal_yield_agent_cooldown()
{
    int cooldown = 0;
    env_override_int("LORR_ROOM_PORTAL_YIELD_POSTPROCESS_AGENT_COOLDOWN", cooldown);
    return std::max(0, cooldown);
}

bool room_portal_yield_conflict_only_enabled()
{
    return env_flag_enabled(
        "LORR_ROOM_PORTAL_YIELD_POSTPROCESS_CONFLICT_ONLY",
        true);
}

bool room_portal_yield_target_conflict_enabled()
{
    return env_flag_enabled(
        "LORR_ROOM_PORTAL_YIELD_POSTPROCESS_TARGET_CONFLICT_ENABLE",
        true);
}

bool room_portal_yield_edge_swap_enabled()
{
    return env_flag_enabled(
        "LORR_ROOM_PORTAL_YIELD_POSTPROCESS_EDGE_SWAP_ENABLE",
        true);
}

bool room_portal_yield_stationary_blocked_enabled()
{
    return env_flag_enabled(
        "LORR_ROOM_PORTAL_YIELD_POSTPROCESS_STATIONARY_BLOCKED_ENABLE",
        false);
}

bool room_portal_yield_traversable_cell(const SharedEnvironment& env, int location)
{
    return location >= 0 &&
           location < static_cast<int>(env.map.size()) &&
           env.map[location] == 0;
}

int room_portal_yield_neighbor(
    const SharedEnvironment& env,
    int location,
    int direction)
{
    const int row = location / env.cols;
    const int col = location % env.cols;
    if (direction == 0)
        return col + 1 < env.cols ? location + 1 : -1;
    if (direction == 1)
        return row + 1 < env.rows ? location + env.cols : -1;
    if (direction == 2)
        return col > 0 ? location - 1 : -1;
    return row > 0 ? location - env.cols : -1;
}

bool room_portal_yield_open_neighbor(
    const SharedEnvironment& env,
    int location,
    int direction)
{
    return room_portal_yield_traversable_cell(
        env,
        room_portal_yield_neighbor(env, location, direction));
}

bool room_portal_yield_portal_cell(const SharedEnvironment& env, int location)
{
    if (!room_portal_yield_traversable_cell(env, location))
        return false;

    const bool east = room_portal_yield_open_neighbor(env, location, 0);
    const bool south = room_portal_yield_open_neighbor(env, location, 1);
    const bool west = room_portal_yield_open_neighbor(env, location, 2);
    const bool north = room_portal_yield_open_neighbor(env, location, 3);
    const int open_neighbors =
        static_cast<int>(east) + static_cast<int>(south) +
        static_cast<int>(west) + static_cast<int>(north);

    if (open_neighbors == 2 && ((east && west) || (north && south)))
        return true;
    return open_neighbors == 1;
}

int room_portal_yield_find_portal_key(
    const SharedEnvironment& env,
    int location,
    int radius,
    int& distance)
{
    distance = -1;
    if (!room_portal_yield_traversable_cell(env, location))
        return -1;

    std::vector<int> frontier;
    std::vector<int> distances;
    std::vector<int> visited;
    frontier.push_back(location);
    distances.push_back(0);
    visited.push_back(location);

    for (std::size_t index = 0; index < frontier.size(); ++index)
    {
        const int current = frontier[index];
        const int current_distance = distances[index];
        if (room_portal_yield_portal_cell(env, current))
        {
            distance = current_distance;
            return current;
        }
        if (current_distance >= radius)
            continue;

        for (int direction = 0; direction < 4; ++direction)
        {
            const int next = room_portal_yield_neighbor(env, current, direction);
            if (!room_portal_yield_traversable_cell(env, next))
                continue;
            if (std::find(visited.begin(), visited.end(), next) != visited.end())
                continue;
            visited.push_back(next);
            frontier.push_back(next);
            distances.push_back(current_distance + 1);
        }
    }
    return -1;
}

int room_portal_yield_l1_distance(
    const SharedEnvironment& env,
    int location,
    int portal_key)
{
    if (location < 0 || portal_key < 0 || env.cols <= 0)
        return 1000000;
    return std::abs(location / env.cols - portal_key / env.cols) +
           std::abs(location % env.cols - portal_key % env.cols);
}

struct RoomPortalYieldCandidate
{
    int agent = -1;
    int from = -1;
    int to = -1;
    int portal_key = -1;
    int from_portal_distance = 1000000;
    int to_portal_distance = 1000000;
};

bool room_portal_yield_candidate_less(
    const RoomPortalYieldCandidate& left,
    const RoomPortalYieldCandidate& right)
{
    if (left.from_portal_distance != right.from_portal_distance)
        return left.from_portal_distance < right.from_portal_distance;
    if (left.to_portal_distance != right.to_portal_distance)
        return left.to_portal_distance < right.to_portal_distance;
    return left.agent < right.agent;
}

bool room_portal_yield_candidate_should_win(
    const RoomPortalYieldCandidate& left,
    const RoomPortalYieldCandidate& right)
{
    return room_portal_yield_candidate_less(left, right);
}

int apply_room_portal_yield_postprocess(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    if (!room_portal_yield_postprocess_enabled(env))
        return 0;

    const int radius = room_portal_yield_radius();
    const int max_yields = room_portal_yield_max_yields();
    if (max_yields <= 0)
        return 0;

    const int max_agents_per_portal = room_portal_yield_max_agents_per_portal();
    const int agent_cooldown = room_portal_yield_agent_cooldown();
    const int agent_count =
        std::min<int>(env.num_of_agents, static_cast<int>(actions.size()));
    const bool conflict_only = room_portal_yield_conflict_only_enabled();
    const bool target_conflict_enabled =
        room_portal_yield_target_conflict_enabled();
    const bool edge_swap_enabled = room_portal_yield_edge_swap_enabled();
    const bool stationary_blocked_enabled =
        room_portal_yield_stationary_blocked_enabled();
    std::vector<RoomPortalYieldCandidate> candidates;
    std::unordered_map<int, std::vector<int>> by_portal;
    std::unordered_map<int, std::vector<int>> by_target;
    std::unordered_map<int, int> occupant_by_location;
    std::vector<int> candidate_by_agent(agent_count, -1);
    for (int agent = 0; agent < agent_count; ++agent)
    {
        if (agent >= static_cast<int>(env.curr_states.size()))
            break;
        occupant_by_location[env.curr_states[agent].location] = agent;
    }

    for (int agent = 0; agent < agent_count; ++agent)
    {
        if (agent >= static_cast<int>(env.curr_states.size()) ||
            actions[agent].empty() ||
            actions[agent][0] != Action::FW)
        {
            continue;
        }

        int next_location = -1;
        if (!try_forward_next_location_for_default(
                env,
                env.curr_states[agent],
                next_location))
        {
            continue;
        }

        int to_distance = -1;
        int portal_key = room_portal_yield_find_portal_key(
            env,
            next_location,
            radius,
            to_distance);
        if (portal_key < 0)
        {
            int from_distance = -1;
            portal_key = room_portal_yield_find_portal_key(
                env,
                env.curr_states[agent].location,
                radius,
                from_distance);
            to_distance = room_portal_yield_l1_distance(
                env,
                next_location,
                portal_key);
        }
        if (portal_key < 0)
            continue;

        RoomPortalYieldCandidate candidate;
        candidate.agent = agent;
        candidate.from = env.curr_states[agent].location;
        candidate.to = next_location;
        candidate.portal_key = portal_key;
        candidate.from_portal_distance = room_portal_yield_l1_distance(
            env,
            candidate.from,
            portal_key);
        candidate.to_portal_distance =
            to_distance >= 0
                ? to_distance
                : room_portal_yield_l1_distance(env, candidate.to, portal_key);
        by_portal[portal_key].push_back(static_cast<int>(candidates.size()));
        by_target[candidate.to].push_back(static_cast<int>(candidates.size()));
        candidate_by_agent[agent] = static_cast<int>(candidates.size());
        candidates.push_back(candidate);
    }

    int yields = 0;
    int contested_portals = 0;
    int target_conflicts = 0;
    int edge_swap_conflicts = 0;
    int stationary_blocked_conflicts = 0;
    int cooldown_skips = 0;
    std::vector<char> yielded(candidates.size(), 0);
    static std::vector<int> last_yield_timestep_by_agent;
    static int last_yield_seen_timestep = -1;
    if (env.curr_timestep <= last_yield_seen_timestep ||
        static_cast<int>(last_yield_timestep_by_agent.size()) != agent_count)
    {
        last_yield_timestep_by_agent.assign(agent_count, -1000000);
    }
    last_yield_seen_timestep = env.curr_timestep;
    auto mark_yield = [&](int candidate_index) {
        if (candidate_index < 0 ||
            candidate_index >= static_cast<int>(candidates.size()) ||
            yielded[candidate_index] ||
            yields >= max_yields)
        {
            return false;
        }
        const int agent = candidates[candidate_index].agent;
        if (agent_cooldown > 0 &&
            agent >= 0 &&
            agent < static_cast<int>(last_yield_timestep_by_agent.size()) &&
            env.curr_timestep - last_yield_timestep_by_agent[agent] <= agent_cooldown)
        {
            cooldown_skips += 1;
            return false;
        }
        actions[agent][0] = Action::W;
        yielded[candidate_index] = 1;
        if (agent >= 0 &&
            agent < static_cast<int>(last_yield_timestep_by_agent.size()))
        {
            last_yield_timestep_by_agent[agent] = env.curr_timestep;
        }
        yields += 1;
        return true;
    };

    if (conflict_only)
    {
        if (target_conflict_enabled)
        {
            for (auto& entry : by_target)
            {
                std::vector<int>& indices = entry.second;
                if (indices.size() <= 1)
                    continue;
                target_conflicts += 1;
                std::sort(
                    indices.begin(),
                    indices.end(),
                    [&](int lhs, int rhs) {
                        return room_portal_yield_candidate_less(
                            candidates[lhs],
                            candidates[rhs]);
                    });
                for (std::size_t offset = 1;
                     offset < indices.size() && yields < max_yields;
                     ++offset)
                {
                    mark_yield(indices[offset]);
                }
                if (yields >= max_yields)
                    break;
            }
        }

        for (int index = 0;
             index < static_cast<int>(candidates.size()) && yields < max_yields;
             ++index)
        {
            if (yielded[index])
                continue;

            const RoomPortalYieldCandidate& candidate = candidates[index];
            auto occupant_it = occupant_by_location.find(candidate.to);
            if (occupant_it == occupant_by_location.end())
                continue;
            const int occupant_agent = occupant_it->second;
            if (occupant_agent == candidate.agent)
                continue;

            const int occupant_candidate_index =
                occupant_agent >= 0 && occupant_agent < agent_count
                    ? candidate_by_agent[occupant_agent]
                    : -1;
            if (occupant_candidate_index >= 0)
            {
                const RoomPortalYieldCandidate& occupant_candidate =
                    candidates[occupant_candidate_index];
                if (edge_swap_enabled && occupant_candidate.to == candidate.from)
                {
                    edge_swap_conflicts += 1;
                    const int loser =
                        room_portal_yield_candidate_should_win(
                            candidate,
                            occupant_candidate)
                            ? occupant_candidate_index
                            : index;
                    mark_yield(loser);
                }
                continue;
            }

            if (stationary_blocked_enabled &&
                occupant_agent >= 0 &&
                occupant_agent < static_cast<int>(actions.size()) &&
                !actions[occupant_agent].empty() &&
                actions[occupant_agent][0] != Action::FW)
            {
                stationary_blocked_conflicts += 1;
                mark_yield(index);
            }
        }
    }
    else
    {
        for (auto& entry : by_portal)
        {
            std::vector<int>& indices = entry.second;
            if (static_cast<int>(indices.size()) <= max_agents_per_portal)
                continue;

            contested_portals += 1;
            std::sort(
                indices.begin(),
                indices.end(),
                [&](int lhs, int rhs) {
                    return room_portal_yield_candidate_less(
                        candidates[lhs],
                        candidates[rhs]);
                });

            for (int offset = max_agents_per_portal;
                 offset < static_cast<int>(indices.size()) && yields < max_yields;
                 ++offset)
            {
                mark_yield(indices[offset]);
            }
            if (yields >= max_yields)
                break;
        }
    }

    if (!candidates.empty())
    {
        LORR_PROFILE_COUNT("combined.planner.room_portal_yield_postprocess_enabled");
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_candidates",
            static_cast<int>(candidates.size()));
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_contested_portals",
            contested_portals);
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_yields",
            yields);
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_conflict_only",
            conflict_only ? 1 : 0);
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_target_conflicts",
            target_conflicts);
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_edge_swap_conflicts",
            edge_swap_conflicts);
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_stationary_blocked",
            stationary_blocked_conflicts);
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_cooldown_skips",
            cooldown_skips);
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_target_enabled",
            target_conflict_enabled ? 1 : 0);
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_edge_swap_enabled",
            edge_swap_enabled ? 1 : 0);
        LORR_PROFILE_ADD(
            "combined.planner.room_portal_yield_postprocess_stationary_enabled",
            stationary_blocked_enabled ? 1 : 0);
    }
    return yields;
}

}  // namespace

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

bool external_planner_enabled()
{
    return env_flag_enabled("LORR_EXTERNAL_PLANNER_ENABLE", false);
}

bool external_planner_enabled(const SharedEnvironment& env)
{
    return env_scoped_flag_enabled(
        env,
        "EXTERNAL_PLANNER_ENABLE",
        external_planner_enabled());
}

bool planner_benchmark_diag_enabled()
{
    return env_flag_enabled("LORR_ENTRY_TIMING_STDOUT", false);
}

bool planner_frontier_score_enabled()
{
    return env_flag_enabled(
        "LORR_PLANNER_FRONTIER_SCORE_ENABLE",
        external_planner_enabled());
}

int arbitration_rollout_apply_steps()
{
    int value = 4;
    env_override_int("LORR_EPIBT_MACRO_ROLLOUT_APPLY_STEPS", value);
    return std::max(1, std::min(4, value));
}

int arbitration_rollout_admission_steps()
{
    int value = 2;
    env_override_int("LORR_EPIBT_MACRO_ROLLOUT_ADMISSION_STEPS", value);
    return std::max(1, std::min(4, value));
}

bool arbitration_actionful_preserved_or_supported_by_accepted_yield(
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

bool arbitration_proposal_metrics_no_regression_with_gain(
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

int arbitration_secondary_low_quality_min_combined_accepted_gain()
{
    int value = 20;
    env_override_int("LORR_EPIBT_MACRO_LOW_QUALITY_MIN_COMBINED_ACCEPTED_GAIN", value);
    return std::max(0, value);
}

int arbitration_secondary_low_quality_min_combined_blocked_reduction()
{
    int value = 40;
    env_override_int("LORR_EPIBT_MACRO_LOW_QUALITY_MIN_COMBINED_BLOCKED_REDUCTION", value);
    return std::max(0, value);
}

bool arena_cheap_mode_enabled()
{
    return env_flag_enabled("LORR_EXTERNAL_PLANNER_ENABLE_ARENA_CHEAP_MODE", false);
}

bool arena_episode_cooldown_enabled()
{
    return env_flag_enabled("LORR_EXTERNAL_PLANNER_ENABLE_ARENA_EPISODE_COOLDOWN", false);
}

bool room_windowed_primary_subset_repair_enabled(const SharedEnvironment& env)
{
    if (!CombinedTrackProfile::scene_matches_profile(
            env,
            CombinedTrackProfile::SceneProfile::Room))
    {
        return false;
    }
    const bool default_enabled = false;
    return env_scoped_flag_enabled(
        env,
        "ROOM_WINDOWED_PRIMARY_SUBSET_REPAIR_ENABLE",
        env_flag_enabled(
            "LORR_ROOM_WINDOWED_PRIMARY_SUBSET_REPAIR_ENABLE",
            default_enabled));
}

bool city_default_planner_flow_budget_cap_enabled(const SharedEnvironment& env)
{
    if (CombinedTrackProfile::scene_profile_name(env) != "city" ||
        env.map.size() < 32768)
    {
        return false;
    }

    return env_scoped_flag_enabled(
        env,
        "CITY_PLANNER_FLOW_BUDGET_CAP_ENABLE",
        env_flag_enabled("LORR_CITY_PLANNER_FLOW_BUDGET_CAP_ENABLE", false));
}

void planner_debug_marker(const char* stage)
{
    if (!planner_debug_markers_enabled())
        return;
    std::cerr << "[LORR_PLANNER_MARK] " << stage << std::endl;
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
    env_scoped_override_int(env, "CITY_PLANNER_FLOW_BUDGET_CAP_MS", value);
    if (value < 0)
        return -1;
    return std::min(2000, value);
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

int sanitize_default_pipeline_actions(
    const SharedEnvironment& env,
    std::vector<std::vector<Action>>& actions)
{
    apply_room_portal_yield_postprocess(env, actions);

    const int agent_count =
        std::min<int>(env.num_of_agents, static_cast<int>(actions.size()));
    int sanitized = 0;
    for (int agent = 0; agent < agent_count; ++agent)
    {
        if (agent >= static_cast<int>(env.curr_states.size()))
            break;

        State simulated_state = env.curr_states[agent];
        for (Action& action : actions[agent])
        {
            if (action == Action::FW)
            {
                int next_location = -1;
                if (!try_forward_next_location_for_default(
                        env,
                        simulated_state,
                        next_location))
                {
                    action = Action::W;
                    sanitized += 1;
                    simulated_state = rollout_next_state_simple_for_default(
                        simulated_state,
                        Action::W,
                        env);
                    continue;
                }
            }
            simulated_state = rollout_next_state_simple_for_default(
                simulated_state,
                action,
                env);
        }
    }
    return sanitized;
}

}  // namespace CombinedTrackPlanner
