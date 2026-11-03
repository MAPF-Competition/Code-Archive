// Default scheduler baseline implementation.
//
// Keeps persistent sets of free agents and free tasks across timesteps, then
// greedily matches each free agent to the task with minimum heuristic distance
// makespan. This is intentionally simple and serves as a reference scheduler.

#include "scheduler.h"

#include <algorithm>
#include <cctype>
#include <climits>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "Profile.h"

namespace DefaultPlanner{

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

bool default_planner_branch_entry_blocked_mouth_recent(
    int mouth,
    int timestep);

namespace {

enum class SchedulerSceneProfile
{
    Unknown,
    Warehouse,
    Room,
    Maze,
    Random,
    City,
    Game,
};

struct TaskTopologyCreditConfig
{
    int pickup_dead_end_credit = 0;
    int dropoff_dead_end_credit = 0;
    int pickup_corridor_credit = 0;
    int dropoff_corridor_credit = 0;
    int pickup_dead_end_max_agent_distance = 0;
    int pickup_dead_end_nearby_agent_radius = 0;
    int pickup_dead_end_max_nearby_agents = -1;
    int pickup_branch_pressure_penalty = 0;
    int pickup_branch_pressure_max_depth = 0;
    int pickup_branch_pressure_radius = 0;
    int pickup_branch_pressure_min_agents = 0;
    int pickup_branch_pressure_far_agent_min_distance = 0;
    int pickup_branch_pressure_near_agent_credit = 0;
    int pickup_branch_pressure_near_agent_max_distance = 0;
    int pickup_branch_pressure_diagnostics_enable = 0;
    int pickup_branch_same_component_credit = 0;
    int pickup_branch_cross_mouth_penalty = 0;
    int pickup_branch_component_max_depth = 0;
    int pickup_branch_same_component_max_agents = -1;
    int pickup_branch_outsider_defer_min_agents = 0;
    int pickup_branch_outsider_defer_max_depth = 0;
    int pickup_branch_outsider_defer_mouth_radius = 0;
    int pickup_branch_outsider_defer_min_mouth_agents = 0;
    int pickup_branch_outsider_defer_far_agent_min_distance = 0;
    int pickup_branch_outsider_defer_max_raw_cost_delta = -1;
    int pickup_branch_outsider_defer_alternative_mode = 0;
    int pickup_branch_blocked_mouth_penalty = 0;
    int pickup_branch_blocked_mouth_max_depth = 0;
    int pickup_branch_blocked_mouth_far_agent_min_distance = 0;
    int assignment_diagnostics_enable = 0;
    int assignment_diagnostics_interval = 0;
    int task_topology_max_raw_cost_delta = -1;
    int start_timestep = 0;
    int end_timestep = 0;

    bool enabled() const
    {
        return pickup_dead_end_credit != 0 ||
               dropoff_dead_end_credit != 0 ||
               pickup_corridor_credit != 0 ||
               dropoff_corridor_credit != 0 ||
               pickup_branch_pressure_penalty != 0 ||
               pickup_branch_pressure_near_agent_credit != 0 ||
               pickup_branch_pressure_diagnostics_enable != 0 ||
               pickup_branch_same_component_credit != 0 ||
               pickup_branch_cross_mouth_penalty != 0 ||
               pickup_branch_outsider_defer_min_agents > 0 ||
               pickup_branch_outsider_defer_min_mouth_agents > 0 ||
               pickup_branch_blocked_mouth_penalty != 0 ||
               assignment_diagnostics_enable != 0;
    }
};

struct TaskSelectionResult
{
    int selected_task_id = -1;
    int selected_score = INT_MAX;
    int selected_raw_makespan = INT_MAX;
    int raw_task_id = -1;
    int raw_score = INT_MAX;
};

struct TaskAssignmentDiagnostics
{
    int timestep = -1;
    int interval = 100;
    std::int64_t schedule_calls = 0;
    std::int64_t free_agents_sum = 0;
    std::int64_t free_tasks_sum = 0;
    std::int64_t selections = 0;
    std::int64_t changed = 0;
    std::int64_t changed_raw_cost_delta_sum = 0;
    std::int64_t from_dead_end = 0;
    std::int64_t from_corridor = 0;
    std::int64_t from_junction = 0;
    std::int64_t to_dead_end = 0;
    std::int64_t to_corridor = 0;
    std::int64_t to_junction = 0;
};

bool env_flag_enabled(const char* name, bool default_value)
{
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0')
        return default_value;
    return std::string(value) != "0";
}

int env_int_or_default(const char* name, int default_value)
{
    const char* value = std::getenv(name);
    if (value == nullptr || value[0] == '\0')
        return default_value;
    char* parse_end = nullptr;
    const long parsed = std::strtol(value, &parse_end, 10);
    if (parse_end == value)
        return default_value;
    return static_cast<int>(std::max<long>(
        std::numeric_limits<int>::min(),
        std::min<long>(parsed, std::numeric_limits<int>::max())));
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

std::string identifier_token(std::string value)
{
    for (char& ch : value)
    {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isalnum(uch))
            ch = static_cast<char>(std::tolower(uch));
        else
            ch = '_';
    }
    value.erase(
        std::unique(value.begin(), value.end(), [](char lhs, char rhs) {
            return lhs == '_' && rhs == '_';
        }),
        value.end());
    while (!value.empty() && value.front() == '_')
        value.erase(value.begin());
    while (!value.empty() && value.back() == '_')
        value.pop_back();
    return value;
}

std::string uppercase_token(std::string value)
{
    value = identifier_token(std::move(value));
    std::transform(
        value.begin(),
        value.end(),
        value.begin(),
        [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });
    return value;
}

std::string forced_official_instance_name()
{
    const char* raw = std::getenv("LORR_COMBINED_OFFICIAL_INSTANCE");
    if (raw == nullptr || raw[0] == '\0')
        return "";
    return identifier_token(raw);
}

SchedulerSceneProfile detect_scene_profile(const std::string& map_token)
{
    if (map_token.find("warehouse") != std::string::npos ||
        map_token.find("sortation") != std::string::npos ||
        map_token.find("fulfill") != std::string::npos)
        return SchedulerSceneProfile::Warehouse;
    if (map_token.find("room") != std::string::npos)
        return SchedulerSceneProfile::Room;
    if (map_token.find("maze") != std::string::npos)
        return SchedulerSceneProfile::Maze;
    if (map_token.find("random") != std::string::npos)
        return SchedulerSceneProfile::Random;
    if (map_token.find("boston") != std::string::npos ||
        map_token.find("bos") != std::string::npos ||
        map_token.find("city") != std::string::npos)
        return SchedulerSceneProfile::City;
    if (map_token.find("orz") != std::string::npos ||
        map_token.find("game") != std::string::npos)
        return SchedulerSceneProfile::Game;
    return SchedulerSceneProfile::Unknown;
}

std::string scene_profile_token(SchedulerSceneProfile profile)
{
    switch (profile)
    {
    case SchedulerSceneProfile::Warehouse:
        return "warehouse";
    case SchedulerSceneProfile::Room:
        return "room";
    case SchedulerSceneProfile::Maze:
        return "maze";
    case SchedulerSceneProfile::Random:
        return "random";
    case SchedulerSceneProfile::City:
        return "city";
    case SchedulerSceneProfile::Game:
        return "game";
    case SchedulerSceneProfile::Unknown:
        return "";
    }
    return "";
}

std::string detect_official_instance_name_from_map_token(
    const std::string& map_token)
{
    for (const std::string& token :
         {
             "fulfill_a",
             "fulfill_b",
             "fulfill_c",
             "room_a",
             "room_b",
             "maze_a",
             "maze_b",
             "rand_a",
             "bos",
             "orz",
         })
    {
        if (map_token.find(token) != std::string::npos)
            return token;
    }
    return "";
}

std::string infer_official_instance_name(
    SchedulerSceneProfile profile,
    const std::string& map_token,
    int num_agents)
{
    if (profile == SchedulerSceneProfile::Random &&
        map_token.find("random") != std::string::npos)
        return "rand_a";
    if (profile == SchedulerSceneProfile::City &&
        (map_token.find("boston") != std::string::npos ||
         map_token.find("bos") != std::string::npos))
        return "bos";
    if (profile == SchedulerSceneProfile::Game &&
        (map_token.find("orz") != std::string::npos ||
         map_token.find("game") != std::string::npos))
        return "orz";
    if (num_agents <= 0)
        return "";
    if (profile == SchedulerSceneProfile::Warehouse)
    {
        if (map_token.find("fulfill_a") != std::string::npos)
            return "fulfill_a";
        if (map_token.find("fulfill_b") != std::string::npos)
            return "fulfill_b";
        if (map_token.find("fulfill_c") != std::string::npos)
            return "fulfill_c";
        if (num_agents >= 4500)
            return "fulfill_b";
        if (num_agents >= 2200)
            return "fulfill_a";
        return "fulfill_c";
    }
    if (profile == SchedulerSceneProfile::Room)
    {
        if (num_agents >= 200)
            return "room_b";
        return "room_a";
    }
    if (profile == SchedulerSceneProfile::Maze)
    {
        if (num_agents >= 80)
            return "maze_b";
        return "maze_a";
    }
    return "";
}

std::string official_instance_name(SharedEnvironment* env)
{
    const std::string forced_official = forced_official_instance_name();
    if (!forced_official.empty())
        return forced_official;
    if (env == nullptr)
        return "";
    const std::string map_token = identifier_token(lower_copy(env->map_name));
    const std::string exact_official =
        detect_official_instance_name_from_map_token(map_token);
    if (!exact_official.empty())
        return exact_official;
    return infer_official_instance_name(
        detect_scene_profile(map_token),
        map_token,
        env->num_of_agents);
}

int scene_scoped_env_int_or_default(
    SharedEnvironment* env,
    const std::string& suffix,
    int default_value)
{
    if (env == nullptr)
        return default_value;
    const std::string map_token = identifier_token(lower_copy(env->map_name));
    std::vector<std::string> prefixes;
    const std::string forced_official = forced_official_instance_name();
    if (!forced_official.empty())
    {
        const SchedulerSceneProfile profile = detect_scene_profile(map_token);
        const std::string profile_token = scene_profile_token(profile);
        if (!profile_token.empty())
            prefixes.push_back(profile_token + "_" + forced_official);
        prefixes.push_back(forced_official);
    }
    const SchedulerSceneProfile profile = detect_scene_profile(map_token);
    const std::string profile_token = scene_profile_token(profile);
    std::string inferred_official =
        detect_official_instance_name_from_map_token(map_token);
    if (inferred_official.empty())
    {
        inferred_official =
            infer_official_instance_name(
                profile,
                map_token,
                env->num_of_agents);
    }
    if (!inferred_official.empty() && inferred_official != forced_official)
    {
        if (!profile_token.empty())
            prefixes.push_back(profile_token + "_" + inferred_official);
        prefixes.push_back(inferred_official);
    }
    if (!map_token.empty())
    {
        prefixes.push_back(map_token + "_a" + std::to_string(env->num_of_agents));
        prefixes.push_back(map_token);
    }
    if (!profile_token.empty())
    {
        prefixes.push_back(profile_token + "_a" + std::to_string(env->num_of_agents));
        prefixes.push_back(profile_token);
    }

    const std::string normalized_suffix = uppercase_token(suffix);
    for (const std::string& prefix : prefixes)
    {
        const std::string key =
            "LORR_" + uppercase_token(prefix) + "_" + normalized_suffix;
        if (std::getenv(key.c_str()) != nullptr)
            return env_int_or_default(key.c_str(), default_value);
    }
    return default_value;
}

bool maze_sorted_default_scheduler_enabled(const SharedEnvironment* env)
{
    if (env == nullptr ||
        lower_copy(env->map_name).find("maze") == std::string::npos)
    {
        return false;
    }
    return env_flag_enabled("LORR_MAZE_SORTED_DEFAULT_SCHEDULER_ENABLE", false);
}

int default_scheduler_order_mode(SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    if (maze_sorted_default_scheduler_enabled(env))
        return 1;
    const std::string official_instance = official_instance_name(env);
    const bool fulfill_startup_stable_order =
        official_instance == "fulfill_a" ||
        official_instance == "fulfill_c";
    const int start_timestep = std::max(
        0,
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_ORDER_START_TIMESTEP",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_ORDER_START_TIMESTEP",
                0)));
    const int end_timestep = std::max(
        0,
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_ORDER_END_TIMESTEP",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_ORDER_END_TIMESTEP",
                fulfill_startup_stable_order ? 1000 : 0)));
    if (env->curr_timestep < start_timestep ||
        (end_timestep > 0 && env->curr_timestep >= end_timestep))
    {
        return 0;
    }
    const int global_mode =
        env_int_or_default(
            "LORR_DEFAULT_SCHEDULER_ORDER_MODE",
            fulfill_startup_stable_order ? 2 : 0);
    const int mode = std::max(
        0,
        std::min(
            6,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_ORDER_MODE",
                global_mode)));
    // The best-makespan modes perform an agent x task pre-scan. They are kept
    // only for the existing maze diagnostic path because large warehouse
    // instances can spend the whole planning budget before moving.
    if (mode != 2 && mode != 4 && mode != 5 && mode != 6)
        return 0;
    return mode;
}

int default_scheduler_task_tie_mode(SharedEnvironment* env)
{
    if (env == nullptr)
        return 0;
    return std::max(
        0,
        std::min(
            2,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_TASK_TIE_MODE",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_TASK_TIE_MODE",
                    0))));
}

int task_makespan_for_agent(
    SharedEnvironment* env,
    int agent_id,
    int task_id)
{
    int dist = 0;
    int c_loc = env->curr_states.at(agent_id).location;
    for (int loc : env->task_pool[task_id].locations)
    {
        const int leg = DefaultPlanner::get_h(env, c_loc, loc);
        if (leg >= INT_MAX - dist)
            return INT_MAX;
        dist += leg;
        c_loc = loc;
    }
    return dist;
}

int task_pickup_distance_for_agent(
    SharedEnvironment* env,
    int agent_id,
    int task_id)
{
    if (task_id < 0 ||
        task_id >= static_cast<int>(env->task_pool.size()) ||
        env->task_pool[task_id].locations.empty())
    {
        return INT_MAX;
    }
    const int c_loc = env->curr_states.at(agent_id).location;
    return DefaultPlanner::get_h(
        env,
        c_loc,
        env->task_pool[task_id].locations.front());
}

bool traversable_location(SharedEnvironment* env, int loc)
{
    return env != nullptr &&
           loc >= 0 &&
           loc < static_cast<int>(env->map.size()) &&
           env->map[loc] == 0;
}

int traversable_degree(SharedEnvironment* env, int loc)
{
    if (!traversable_location(env, loc) || env->cols <= 0 || env->rows <= 0)
        return 0;
    const int row = loc / env->cols;
    const int col = loc % env->cols;
    const int neighbors[4] = {
        row > 0 ? loc - env->cols : -1,
        row + 1 < env->rows ? loc + env->cols : -1,
        col > 0 ? loc - 1 : -1,
        col + 1 < env->cols ? loc + 1 : -1,
    };
    int degree = 0;
    for (int neighbor : neighbors)
    {
        if (traversable_location(env, neighbor))
            degree += 1;
    }
    return degree;
}

int grid_manhattan_distance(SharedEnvironment* env, int lhs, int rhs)
{
    if (env == nullptr || env->cols <= 0 || lhs < 0 || rhs < 0)
        return INT_MAX;
    return std::abs(lhs / env->cols - rhs / env->cols) +
           std::abs(lhs % env->cols - rhs % env->cols);
}

int count_agents_near_location(
    SharedEnvironment* env,
    int loc,
    int radius,
    int stop_after)
{
    if (env == nullptr || radius < 0 || loc < 0)
        return 0;
    int count = 0;
    for (const auto& state : env->curr_states)
    {
        if (grid_manhattan_distance(env, state.location, loc) <= radius)
        {
            count += 1;
            if (stop_after >= 0 && count > stop_after)
                break;
        }
    }
    return count;
}

std::vector<int> traversable_neighbors(SharedEnvironment* env, int loc)
{
    std::vector<int> neighbors;
    if (!traversable_location(env, loc) || env->cols <= 0 || env->rows <= 0)
        return neighbors;
    const int row = loc / env->cols;
    const int col = loc % env->cols;
    const int candidates[4] = {
        row > 0 ? loc - env->cols : -1,
        row + 1 < env->rows ? loc + env->cols : -1,
        col > 0 ? loc - 1 : -1,
        col + 1 < env->cols ? loc + 1 : -1,
    };
    for (int candidate : candidates)
    {
        if (traversable_location(env, candidate))
            neighbors.push_back(candidate);
    }
    return neighbors;
}

int branch_mouth_location(
    SharedEnvironment* env,
    int start,
    int max_depth)
{
    if (env == nullptr ||
        max_depth <= 0 ||
        !traversable_location(env, start))
    {
        return -1;
    }

    const int start_degree = traversable_degree(env, start);
    if (start_degree >= 3)
        return start;
    if (start_degree <= 0)
        return -1;

    std::vector<int> distance(env->map.size(), -1);
    std::vector<int> frontier;
    frontier.reserve(static_cast<std::size_t>(max_depth + 1) * 2);
    distance[start] = 0;
    frontier.push_back(start);

    for (std::size_t index = 0; index < frontier.size(); ++index)
    {
        const int current = frontier[index];
        const int depth = distance[current];
        if (depth >= max_depth)
            continue;
        const std::vector<int> neighbors = traversable_neighbors(env, current);
        for (int neighbor : neighbors)
        {
            if (neighbor < 0 ||
                neighbor >= static_cast<int>(distance.size()) ||
                distance[neighbor] >= 0)
                continue;
            const int degree = traversable_degree(env, neighbor);
            if (degree >= 3)
                return neighbor;
            if (degree <= 0 || degree > 2)
                continue;
            distance[neighbor] = depth + 1;
            frontier.push_back(neighbor);
        }
    }
    return -1;
}

bool branch_component_contains_location(
    SharedEnvironment* env,
    int branch_start,
    int target,
    int max_depth)
{
    if (env == nullptr ||
        max_depth <= 0 ||
        !traversable_location(env, branch_start) ||
        !traversable_location(env, target))
    {
        return false;
    }
    if (branch_start == target)
        return true;
    if (traversable_degree(env, branch_start) > 2)
        return false;

    std::vector<int> distance(env->map.size(), -1);
    std::vector<int> frontier;
    frontier.reserve(static_cast<std::size_t>(max_depth + 1) * 2);
    distance[branch_start] = 0;
    frontier.push_back(branch_start);

    for (std::size_t index = 0; index < frontier.size(); ++index)
    {
        const int current = frontier[index];
        const int depth = distance[current];
        if (depth >= max_depth)
            continue;
        for (int neighbor : traversable_neighbors(env, current))
        {
            if (neighbor < 0 ||
                neighbor >= static_cast<int>(distance.size()) ||
                distance[neighbor] >= 0 ||
                traversable_degree(env, neighbor) > 2)
            {
                continue;
            }
            if (neighbor == target)
                return true;
            distance[neighbor] = depth + 1;
            frontier.push_back(neighbor);
        }
    }
    return false;
}

int count_agents_in_branch_component(
    SharedEnvironment* env,
    int branch_start,
    int max_depth,
    int stop_after)
{
    if (env == nullptr ||
        max_depth <= 0 ||
        !traversable_location(env, branch_start) ||
        traversable_degree(env, branch_start) > 2)
    {
        return 0;
    }

    std::vector<char> in_component(env->map.size(), 0);
    std::vector<int> distance(env->map.size(), -1);
    std::vector<int> frontier;
    frontier.reserve(static_cast<std::size_t>(max_depth + 1) * 2);
    distance[branch_start] = 0;
    in_component[branch_start] = 1;
    frontier.push_back(branch_start);

    for (std::size_t index = 0; index < frontier.size(); ++index)
    {
        const int current = frontier[index];
        const int depth = distance[current];
        if (depth >= max_depth)
            continue;
        for (int neighbor : traversable_neighbors(env, current))
        {
            if (neighbor < 0 ||
                neighbor >= static_cast<int>(distance.size()) ||
                distance[neighbor] >= 0 ||
                traversable_degree(env, neighbor) > 2)
            {
                continue;
            }
            distance[neighbor] = depth + 1;
            in_component[neighbor] = 1;
            frontier.push_back(neighbor);
        }
    }

    int agents = 0;
    for (const auto& state : env->curr_states)
    {
        if (state.location >= 0 &&
            state.location < static_cast<int>(in_component.size()) &&
            in_component[state.location])
        {
            agents += 1;
            if (stop_after >= 0 && agents > stop_after)
                break;
        }
    }
    return agents;
}

TaskTopologyCreditConfig default_scheduler_task_topology_config(
    SharedEnvironment* env)
{
    TaskTopologyCreditConfig config;
    if (env == nullptr)
        return config;
    config.pickup_dead_end_credit =
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_PICKUP_DEAD_END_CREDIT",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_PICKUP_DEAD_END_CREDIT",
                0));
    config.dropoff_dead_end_credit =
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_DROPOFF_DEAD_END_CREDIT",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_DROPOFF_DEAD_END_CREDIT",
                0));
    config.pickup_corridor_credit =
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_PICKUP_CORRIDOR_CREDIT",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_PICKUP_CORRIDOR_CREDIT",
                0));
    config.dropoff_corridor_credit =
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_DROPOFF_CORRIDOR_CREDIT",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_DROPOFF_CORRIDOR_CREDIT",
                0));
    config.pickup_dead_end_max_agent_distance =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_DEAD_END_MAX_AGENT_DISTANCE",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_DEAD_END_MAX_AGENT_DISTANCE",
                    0)));
    config.pickup_dead_end_nearby_agent_radius =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_DEAD_END_NEARBY_AGENT_RADIUS",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_DEAD_END_NEARBY_AGENT_RADIUS",
                    0)));
    config.pickup_dead_end_max_nearby_agents =
        std::max(
            -1,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_DEAD_END_MAX_NEARBY_AGENTS",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_DEAD_END_MAX_NEARBY_AGENTS",
                    -1)));
    config.pickup_branch_pressure_penalty =
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_PENALTY",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_PENALTY",
                0));
    config.pickup_branch_pressure_max_depth =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_MAX_DEPTH",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_MAX_DEPTH",
                    0)));
    config.pickup_branch_pressure_radius =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_RADIUS",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_RADIUS",
                    0)));
    config.pickup_branch_pressure_min_agents =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_MIN_AGENTS",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_MIN_AGENTS",
                    0)));
    config.pickup_branch_pressure_far_agent_min_distance =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_FAR_AGENT_MIN_DISTANCE",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_FAR_AGENT_MIN_DISTANCE",
                    0)));
    config.pickup_branch_pressure_near_agent_credit =
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_NEAR_AGENT_CREDIT",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_NEAR_AGENT_CREDIT",
                0));
    config.pickup_branch_pressure_near_agent_max_distance =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_NEAR_AGENT_MAX_DISTANCE",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_NEAR_AGENT_MAX_DISTANCE",
                    0)));
    config.pickup_branch_pressure_diagnostics_enable =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_DIAGNOSTICS_ENABLE",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_PRESSURE_DIAGNOSTICS_ENABLE",
                    0)));
    config.pickup_branch_same_component_credit =
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_PICKUP_BRANCH_SAME_COMPONENT_CREDIT",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_SAME_COMPONENT_CREDIT",
                0));
    config.pickup_branch_cross_mouth_penalty =
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_PICKUP_BRANCH_CROSS_MOUTH_PENALTY",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_CROSS_MOUTH_PENALTY",
                0));
    config.pickup_branch_component_max_depth =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_COMPONENT_MAX_DEPTH",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_COMPONENT_MAX_DEPTH",
                    0)));
    config.pickup_branch_same_component_max_agents =
        std::max(
            -1,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_SAME_COMPONENT_MAX_AGENTS",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_SAME_COMPONENT_MAX_AGENTS",
                    -1)));
    config.pickup_branch_outsider_defer_min_agents =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MIN_AGENTS",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MIN_AGENTS",
                    0)));
    config.pickup_branch_outsider_defer_max_depth =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MAX_DEPTH",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MAX_DEPTH",
                    0)));
    config.pickup_branch_outsider_defer_mouth_radius =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MOUTH_RADIUS",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MOUTH_RADIUS",
                    0)));
    config.pickup_branch_outsider_defer_min_mouth_agents =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MIN_MOUTH_AGENTS",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MIN_MOUTH_AGENTS",
                    0)));
    config.pickup_branch_outsider_defer_far_agent_min_distance =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_FAR_AGENT_MIN_DISTANCE",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_FAR_AGENT_MIN_DISTANCE",
                    0)));
    config.pickup_branch_outsider_defer_max_raw_cost_delta =
        std::max(
            -1,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MAX_RAW_COST_DELTA",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_MAX_RAW_COST_DELTA",
                    -1)));
    config.pickup_branch_outsider_defer_alternative_mode =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_ALTERNATIVE_MODE",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_OUTSIDER_DEFER_ALTERNATIVE_MODE",
                    0)));
    config.pickup_branch_blocked_mouth_penalty =
        scene_scoped_env_int_or_default(
            env,
            "DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_PENALTY",
            env_int_or_default(
                "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_PENALTY",
                0));
    config.pickup_branch_blocked_mouth_max_depth =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_MAX_DEPTH",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_MAX_DEPTH",
                    0)));
    config.pickup_branch_blocked_mouth_far_agent_min_distance =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_FAR_AGENT_MIN_DISTANCE",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_PICKUP_BRANCH_BLOCKED_MOUTH_FAR_AGENT_MIN_DISTANCE",
                    0)));
    config.assignment_diagnostics_enable =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_ENABLE",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_ENABLE",
                    0)));
    config.assignment_diagnostics_interval =
        std::max(
            1,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_INTERVAL",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS_INTERVAL",
                    100)));
    config.task_topology_max_raw_cost_delta =
        std::max(
            -1,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_TASK_TOPOLOGY_MAX_RAW_COST_DELTA",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_TASK_TOPOLOGY_MAX_RAW_COST_DELTA",
                    -1)));
    config.start_timestep =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_TASK_TOPOLOGY_CREDIT_START_TIMESTEP",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_TASK_TOPOLOGY_CREDIT_START_TIMESTEP",
                    0)));
    config.end_timestep =
        std::max(
            0,
            scene_scoped_env_int_or_default(
                env,
                "DEFAULT_SCHEDULER_TASK_TOPOLOGY_CREDIT_END_TIMESTEP",
                env_int_or_default(
                    "LORR_DEFAULT_SCHEDULER_TASK_TOPOLOGY_CREDIT_END_TIMESTEP",
                    0)));
    return config;
}

bool default_scheduler_defer_branch_pickup_for_outsider(
    SharedEnvironment* env,
    int agent_id,
    int task_id,
    const TaskTopologyCreditConfig& config)
{
    if (env == nullptr ||
        config.pickup_branch_outsider_defer_min_agents <= 0 ||
        config.pickup_branch_outsider_defer_max_depth <= 0 ||
        task_id < 0 ||
        task_id >= static_cast<int>(env->task_pool.size()) ||
        env->task_pool[task_id].locations.empty())
    {
        return false;
    }

    const int pickup = env->task_pool[task_id].locations.front();
    const int pickup_degree = traversable_degree(env, pickup);
    if (pickup_degree <= 0 || pickup_degree > 2)
        return false;
    const int mouth =
        branch_mouth_location(
            env,
            pickup,
            config.pickup_branch_outsider_defer_max_depth);
    if (mouth < 0)
    {
        return false;
    }

    const int agent_location =
        agent_id >= 0 &&
        agent_id < static_cast<int>(env->curr_states.size())
            ? env->curr_states[agent_id].location
            : -1;
    if (branch_component_contains_location(
            env,
            pickup,
            agent_location,
            config.pickup_branch_outsider_defer_max_depth))
    {
        return false;
    }

    if (count_agents_in_branch_component(
            env,
            pickup,
            config.pickup_branch_outsider_defer_max_depth,
            config.pickup_branch_outsider_defer_min_agents - 1) <
        config.pickup_branch_outsider_defer_min_agents)
    {
        return false;
    }

    if (config.pickup_branch_outsider_defer_min_mouth_agents > 0)
    {
        const int radius =
            std::max(0, config.pickup_branch_outsider_defer_mouth_radius);
        if (count_agents_near_location(
                env,
                mouth,
                radius,
                config.pickup_branch_outsider_defer_min_mouth_agents - 1) <
            config.pickup_branch_outsider_defer_min_mouth_agents)
        {
            return false;
        }
    }

    if (config.pickup_branch_outsider_defer_far_agent_min_distance > 0 &&
        grid_manhattan_distance(env, agent_location, mouth) <
            config.pickup_branch_outsider_defer_far_agent_min_distance)
    {
        return false;
    }

    return true;
}

int task_pickup_branch_mouth_location(
    SharedEnvironment* env,
    int task_id,
    int max_depth)
{
    if (env == nullptr ||
        max_depth <= 0 ||
        task_id < 0 ||
        task_id >= static_cast<int>(env->task_pool.size()) ||
        env->task_pool[task_id].locations.empty())
    {
        return -1;
    }
    const int pickup = env->task_pool[task_id].locations.front();
    const int pickup_degree = traversable_degree(env, pickup);
    if (pickup_degree <= 0 || pickup_degree > 2)
    {
        return -1;
    }
    return branch_mouth_location(env, pickup, max_depth);
}

bool default_scheduler_deferred_branch_alternative_allowed(
    SharedEnvironment* env,
    int raw_task_id,
    int alternative_task_id,
    const TaskTopologyCreditConfig& config)
{
    if (env == nullptr ||
        config.pickup_branch_outsider_defer_alternative_mode <= 0 ||
        raw_task_id < 0 ||
        alternative_task_id < 0 ||
        alternative_task_id >= static_cast<int>(env->task_pool.size()) ||
        env->task_pool[alternative_task_id].locations.empty())
    {
        return true;
    }

    const int raw_mouth =
        task_pickup_branch_mouth_location(
            env,
            raw_task_id,
            config.pickup_branch_outsider_defer_max_depth);
    if (raw_mouth < 0)
        return true;

    const int alternative_pickup =
        env->task_pool[alternative_task_id].locations.front();
    const int alternative_degree =
        traversable_degree(env, alternative_pickup);
    if (alternative_degree <= 0)
        return false;
    if (alternative_degree >= 3)
        return true;

    const int alternative_mouth =
        branch_mouth_location(
            env,
            alternative_pickup,
            config.pickup_branch_outsider_defer_max_depth);
    if (alternative_mouth < 0)
        return true;

    if (config.pickup_branch_outsider_defer_alternative_mode == 1)
        return alternative_mouth == raw_mouth;

    return false;
}

int default_scheduler_task_topology_credit(
    SharedEnvironment* env,
    int agent_id,
    int task_id,
    const TaskTopologyCreditConfig& config)
{
    if (env == nullptr ||
        !config.enabled() ||
        env->curr_timestep < config.start_timestep ||
        (config.end_timestep > 0 &&
         env->curr_timestep >= config.end_timestep) ||
        task_id < 0 ||
        task_id >= static_cast<int>(env->task_pool.size()) ||
        env->task_pool[task_id].locations.empty())
    {
        return 0;
    }

    const auto& locations = env->task_pool[task_id].locations;
    const int pickup = locations.front();
    const int dropoff = locations.back();
    const int pickup_degree = traversable_degree(env, pickup);
    const int dropoff_degree = traversable_degree(env, dropoff);

    int credit = 0;
    if (pickup_degree == 1)
    {
        if (config.pickup_dead_end_max_agent_distance <= 0 ||
            task_pickup_distance_for_agent(env, agent_id, task_id) <=
                config.pickup_dead_end_max_agent_distance)
        {
            const bool nearby_gate_enabled =
                config.pickup_dead_end_max_nearby_agents >= 0;
            if (!nearby_gate_enabled ||
                count_agents_near_location(
                    env,
                    pickup,
                    config.pickup_dead_end_nearby_agent_radius,
                    config.pickup_dead_end_max_nearby_agents) <=
                    config.pickup_dead_end_max_nearby_agents)
            {
                credit += config.pickup_dead_end_credit;
            }
        }
    }
    else if (pickup_degree == 2)
        credit += config.pickup_corridor_credit;
    if (dropoff_degree == 1)
        credit += config.dropoff_dead_end_credit;
    else if (dropoff_degree == 2)
        credit += config.dropoff_corridor_credit;
    if ((config.pickup_branch_same_component_credit != 0 ||
         config.pickup_branch_cross_mouth_penalty > 0) &&
        config.pickup_branch_component_max_depth > 0 &&
        pickup_degree > 0 &&
        pickup_degree <= 2 &&
        branch_mouth_location(
            env,
            pickup,
            config.pickup_branch_component_max_depth) >= 0)
    {
        const bool branch_occupancy_gate_enabled =
            config.pickup_branch_same_component_max_agents >= 0;
        const bool branch_occupancy_allowed =
            !branch_occupancy_gate_enabled ||
            count_agents_in_branch_component(
                env,
                pickup,
                config.pickup_branch_component_max_depth,
                config.pickup_branch_same_component_max_agents) <=
                config.pickup_branch_same_component_max_agents;
        const int agent_location =
            agent_id >= 0 &&
            agent_id < static_cast<int>(env->curr_states.size())
                ? env->curr_states[agent_id].location
                : -1;
        if (branch_component_contains_location(
                env,
                pickup,
                agent_location,
                config.pickup_branch_component_max_depth))
        {
            if (branch_occupancy_allowed)
                credit += config.pickup_branch_same_component_credit;
        }
        else
        {
            credit -= config.pickup_branch_cross_mouth_penalty;
        }
    }
    if ((config.pickup_branch_pressure_penalty > 0 ||
         config.pickup_branch_pressure_near_agent_credit > 0 ||
         config.pickup_branch_pressure_diagnostics_enable > 0) &&
        config.pickup_branch_pressure_max_depth > 0 &&
        pickup_degree > 0 &&
        pickup_degree <= 2)
    {
        const bool branch_diagnostics =
            config.pickup_branch_pressure_diagnostics_enable > 0;
        if (branch_diagnostics)
            RuntimeProfile::add_counter(
                "defaultSchedulerBranchPressureConsidered");
        const int mouth =
            branch_mouth_location(
                env,
                pickup,
                config.pickup_branch_pressure_max_depth);
        if (mouth >= 0)
        {
            if (branch_diagnostics)
                RuntimeProfile::add_counter(
                    "defaultSchedulerBranchPressureMouthFound");
            const int nearby_agents =
                count_agents_near_location(
                    env,
                    mouth,
                    config.pickup_branch_pressure_radius,
                    config.pickup_branch_pressure_min_agents);
            if (branch_diagnostics)
                RuntimeProfile::add_counter(
                    "defaultSchedulerBranchPressureNearbyAgentsSum",
                    nearby_agents);
            if (nearby_agents >= config.pickup_branch_pressure_min_agents)
            {
                if (branch_diagnostics)
                    RuntimeProfile::add_counter(
                        "defaultSchedulerBranchPressureCrowded");
                const int agent_location =
                    agent_id >= 0 &&
                    agent_id < static_cast<int>(env->curr_states.size())
                        ? env->curr_states[agent_id].location
                        : -1;
                const int agent_mouth_distance =
                    grid_manhattan_distance(env, agent_location, mouth);
                if (branch_diagnostics && agent_mouth_distance < INT_MAX)
                    RuntimeProfile::add_counter(
                        "defaultSchedulerBranchPressureAgentMouthDistanceSum",
                        agent_mouth_distance);
                if (config.pickup_branch_pressure_near_agent_credit > 0 &&
                    config.pickup_branch_pressure_near_agent_max_distance > 0 &&
                    agent_mouth_distance <=
                        config.pickup_branch_pressure_near_agent_max_distance)
                {
                    if (branch_diagnostics)
                        RuntimeProfile::add_counter(
                            "defaultSchedulerBranchPressureNearCreditHits");
                    credit += config.pickup_branch_pressure_near_agent_credit;
                }
                if (config.pickup_branch_pressure_penalty > 0 &&
                    (config.pickup_branch_pressure_far_agent_min_distance <= 0 ||
                         agent_mouth_distance >=
                         config.pickup_branch_pressure_far_agent_min_distance))
                {
                    if (branch_diagnostics)
                        RuntimeProfile::add_counter(
                            "defaultSchedulerBranchPressureFarPenaltyHits");
                    credit -= config.pickup_branch_pressure_penalty;
                }
            }
        }
        else if (branch_diagnostics)
        {
            RuntimeProfile::add_counter(
                "defaultSchedulerBranchPressureNoMouth");
        }
    }
    if (config.pickup_branch_blocked_mouth_penalty > 0 &&
        config.pickup_branch_blocked_mouth_max_depth > 0 &&
        pickup_degree > 0 &&
        pickup_degree <= 2)
    {
        const int mouth =
            branch_mouth_location(
                env,
                pickup,
                config.pickup_branch_blocked_mouth_max_depth);
        if (mouth >= 0 &&
            default_planner_branch_entry_blocked_mouth_recent(
                mouth,
                env == nullptr ? 0 : env->curr_timestep))
        {
            const int agent_location =
                agent_id >= 0 &&
                agent_id < static_cast<int>(env->curr_states.size())
                    ? env->curr_states[agent_id].location
                    : -1;
            const int agent_mouth_distance =
                grid_manhattan_distance(env, agent_location, mouth);
            if (config.pickup_branch_blocked_mouth_far_agent_min_distance <= 0 ||
                agent_mouth_distance >=
                    config.pickup_branch_blocked_mouth_far_agent_min_distance)
            {
                RuntimeProfile::add_counter(
                    "defaultSchedulerBranchBlockedMouthPenaltyHits");
                credit -= config.pickup_branch_blocked_mouth_penalty;
            }
        }
    }
    return credit;
}

int adjusted_task_score(
    SharedEnvironment* env,
    int agent_id,
    int task_id,
    int task_makespan,
    const TaskTopologyCreditConfig& topology_credit_config)
{
    if (task_makespan == INT_MAX)
        return INT_MAX;
    if (default_scheduler_defer_branch_pickup_for_outsider(
            env,
            agent_id,
            task_id,
            topology_credit_config))
    {
        return INT_MAX;
    }
    const int credit =
        default_scheduler_task_topology_credit(
            env,
            agent_id,
            task_id,
            topology_credit_config);
    if (credit == 0)
        return task_makespan;
    if (credit > 0)
        return std::max(0, task_makespan - credit);
    if (task_makespan >= INT_MAX + credit)
        return INT_MAX;
    return task_makespan - credit;
}

bool task_candidate_better(
    SharedEnvironment* env,
    int agent_id,
    int task_id,
    int task_makespan,
    int best_task_id,
    int best_makespan,
    int tie_mode,
    bool stable_task_id_tie)
{
    if (task_makespan < best_makespan)
        return true;
    if (task_makespan > best_makespan || best_task_id < 0)
        return false;

    if (tie_mode == 1 || tie_mode == 2)
    {
        const int task_pickup =
            task_pickup_distance_for_agent(env, agent_id, task_id);
        const int best_pickup =
            task_pickup_distance_for_agent(env, agent_id, best_task_id);
        if (task_pickup != best_pickup)
        {
            if (tie_mode == 1)
                return task_pickup < best_pickup;
            return task_pickup > best_pickup;
        }
    }

    return stable_task_id_tie && task_id < best_task_id;
}

TaskAssignmentDiagnostics& task_assignment_diagnostics()
{
    static TaskAssignmentDiagnostics diagnostics;
    return diagnostics;
}

void flush_task_assignment_diagnostics_if_due(
    TaskAssignmentDiagnostics& diagnostics)
{
    if (diagnostics.timestep < 0 ||
        diagnostics.schedule_calls == 0)
    {
        return;
    }

    const std::int64_t changed_ratio_milli =
        diagnostics.selections == 0
            ? 0
            : diagnostics.changed * 1000 / diagnostics.selections;
    std::cout << "[LORR_DEFAULT_SCHEDULER_TASK_ASSIGNMENT_DIAGNOSTICS]"
              << " timestep=" << diagnostics.timestep
              << " schedule_calls=" << diagnostics.schedule_calls
              << " free_agents_mean="
              << diagnostics.free_agents_sum / diagnostics.schedule_calls
              << " free_tasks_mean="
              << diagnostics.free_tasks_sum / diagnostics.schedule_calls
              << " selections=" << diagnostics.selections
              << " changed=" << diagnostics.changed
              << " changed_ratio_milli=" << changed_ratio_milli
              << " changed_raw_cost_delta_sum="
              << diagnostics.changed_raw_cost_delta_sum
              << " from_dead_end=" << diagnostics.from_dead_end
              << " from_corridor=" << diagnostics.from_corridor
              << " from_junction=" << diagnostics.from_junction
              << " to_dead_end=" << diagnostics.to_dead_end
              << " to_corridor=" << diagnostics.to_corridor
              << " to_junction=" << diagnostics.to_junction
              << std::endl;
}

void reset_task_assignment_diagnostics(
    TaskAssignmentDiagnostics& diagnostics,
    int timestep,
    int interval)
{
    diagnostics = TaskAssignmentDiagnostics{};
    diagnostics.timestep = timestep;
    diagnostics.interval = std::max(1, interval);
}

int task_assignment_diagnostics_bucket(
    int timestep,
    const TaskTopologyCreditConfig& config)
{
    const int interval = std::max(1, config.assignment_diagnostics_interval);
    return (std::max(0, timestep) / interval) * interval;
}

void advance_task_assignment_diagnostics(
    SharedEnvironment* env,
    const TaskTopologyCreditConfig& config)
{
    if (env == nullptr || config.assignment_diagnostics_enable <= 0)
        return;
    TaskAssignmentDiagnostics& diagnostics =
        task_assignment_diagnostics();
    const int bucket =
        task_assignment_diagnostics_bucket(env->curr_timestep, config);
    if (diagnostics.timestep != bucket)
    {
        flush_task_assignment_diagnostics_if_due(diagnostics);
        reset_task_assignment_diagnostics(
            diagnostics,
            bucket,
            config.assignment_diagnostics_interval);
    }
    diagnostics.schedule_calls += 1;
    diagnostics.free_agents_sum +=
        static_cast<std::int64_t>(free_agents.size());
    diagnostics.free_tasks_sum +=
        static_cast<std::int64_t>(free_tasks.size());
    if (diagnostics.schedule_calls >= diagnostics.interval)
    {
        flush_task_assignment_diagnostics_if_due(diagnostics);
        reset_task_assignment_diagnostics(
            diagnostics,
            bucket,
            config.assignment_diagnostics_interval);
    }
}

int task_pickup_degree(SharedEnvironment* env, int task_id)
{
    if (env == nullptr ||
        task_id < 0 ||
        task_id >= static_cast<int>(env->task_pool.size()) ||
        env->task_pool[task_id].locations.empty())
    {
        return 0;
    }
    return traversable_degree(env, env->task_pool[task_id].locations.front());
}

void add_degree_bucket(
    int degree,
    std::int64_t& dead_end,
    std::int64_t& corridor,
    std::int64_t& junction)
{
    if (degree == 1)
        dead_end += 1;
    else if (degree == 2)
        corridor += 1;
    else if (degree >= 3)
        junction += 1;
}

void record_task_assignment_diagnostics(
    SharedEnvironment* env,
    const TaskSelectionResult& selection,
    const TaskTopologyCreditConfig& config)
{
    if (env == nullptr || selection.selected_task_id < 0)
        return;

    TaskAssignmentDiagnostics& diagnostics =
        task_assignment_diagnostics();
    const int bucket =
        task_assignment_diagnostics_bucket(env->curr_timestep, config);
    if (diagnostics.timestep != bucket)
    {
        flush_task_assignment_diagnostics_if_due(diagnostics);
        reset_task_assignment_diagnostics(
            diagnostics,
            bucket,
            config.assignment_diagnostics_interval);
    }

    diagnostics.selections += 1;
    RuntimeProfile::add_counter("defaultSchedulerTaskAssignmentSelections");
    if (selection.raw_task_id == selection.selected_task_id)
        return;

    diagnostics.changed += 1;
    RuntimeProfile::add_counter("defaultSchedulerTaskAssignmentChanged");
    if (selection.raw_score < INT_MAX &&
        selection.selected_raw_makespan < INT_MAX)
    {
        diagnostics.changed_raw_cost_delta_sum +=
            selection.selected_raw_makespan - selection.raw_score;
        RuntimeProfile::add_counter(
            "defaultSchedulerTaskAssignmentChangedRawCostDeltaSum",
            selection.selected_raw_makespan - selection.raw_score);
    }

    add_degree_bucket(
        task_pickup_degree(env, selection.raw_task_id),
        diagnostics.from_dead_end,
        diagnostics.from_corridor,
        diagnostics.from_junction);
    add_degree_bucket(
        task_pickup_degree(env, selection.selected_task_id),
        diagnostics.to_dead_end,
        diagnostics.to_corridor,
        diagnostics.to_junction);

    const auto record_pickup_degree =
        [env](const char* prefix, int task_id) {
            const int degree = task_pickup_degree(env, task_id);
            if (degree == 1)
                RuntimeProfile::add_counter(
                    (std::string(prefix) + "DeadEnd").c_str());
            else if (degree == 2)
                RuntimeProfile::add_counter(
                    (std::string(prefix) + "Corridor").c_str());
            else if (degree >= 3)
                RuntimeProfile::add_counter(
                    (std::string(prefix) + "Junction").c_str());
        };

    record_pickup_degree(
        "defaultSchedulerTaskAssignmentChangedFrom",
        selection.raw_task_id);
    record_pickup_degree(
        "defaultSchedulerTaskAssignmentChangedTo",
        selection.selected_task_id);
}

TaskSelectionResult select_best_task_for_agent(
    SharedEnvironment* env,
    int agent_id,
    int task_tie_mode,
    bool stable_task_id_tie,
    const TaskTopologyCreditConfig& topology_credit_config,
    TimePoint endtime,
    bool check_timeout)
{
    TaskSelectionResult selection;
    const bool raw_delta_gate_enabled =
        topology_credit_config.task_topology_max_raw_cost_delta >= 0;
    if (raw_delta_gate_enabled)
    {
        for (int task_id : free_tasks)
        {
            const int dist = task_makespan_for_agent(env, agent_id, task_id);
            if (task_candidate_better(
                    env,
                    agent_id,
                    task_id,
                    dist,
                    selection.raw_task_id,
                    selection.raw_score,
                    task_tie_mode,
                    stable_task_id_tie))
            {
                selection.raw_task_id = task_id;
                selection.raw_score = dist;
            }
        }
    }

    int count = 0;
    for (int task_id : free_tasks)
    {
        if (check_timeout &&
            count % 10 == 0 &&
            std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        const int dist = task_makespan_for_agent(env, agent_id, task_id);
        if (!raw_delta_gate_enabled &&
            task_candidate_better(
                env,
                agent_id,
                task_id,
                dist,
                selection.raw_task_id,
                selection.raw_score,
                task_tie_mode,
                stable_task_id_tie))
        {
            selection.raw_task_id = task_id;
            selection.raw_score = dist;
        }

        const int score =
            adjusted_task_score(
                env,
                agent_id,
                task_id,
                dist,
                topology_credit_config);
        if (topology_credit_config.task_topology_max_raw_cost_delta >= 0 &&
            score < dist &&
            selection.raw_score < INT_MAX &&
            static_cast<long long>(dist) >
                static_cast<long long>(selection.raw_score) +
                    topology_credit_config.task_topology_max_raw_cost_delta)
        {
            count++;
            continue;
        }
        if (task_candidate_better(
                env,
                agent_id,
                task_id,
                score,
                selection.selected_task_id,
                selection.selected_score,
                task_tie_mode,
                stable_task_id_tie))
        {
            selection.selected_task_id = task_id;
            selection.selected_score = score;
            selection.selected_raw_makespan = dist;
        }
        count++;
    }
    const bool raw_branch_pickup_deferred =
        selection.raw_task_id >= 0 &&
        selection.raw_task_id != selection.selected_task_id &&
        default_scheduler_defer_branch_pickup_for_outsider(
            env,
            agent_id,
            selection.raw_task_id,
            topology_credit_config);
    if (raw_branch_pickup_deferred)
    {
        bool restore_raw_task = false;
        if (topology_credit_config.pickup_branch_outsider_defer_max_raw_cost_delta >= 0)
        {
            const long long max_allowed_selected_raw =
                static_cast<long long>(selection.raw_score) +
                topology_credit_config.pickup_branch_outsider_defer_max_raw_cost_delta;
            restore_raw_task =
                selection.selected_raw_makespan == INT_MAX ||
                static_cast<long long>(selection.selected_raw_makespan) >
                    max_allowed_selected_raw;
        }
        if (!default_scheduler_deferred_branch_alternative_allowed(
                env,
                selection.raw_task_id,
                selection.selected_task_id,
                topology_credit_config))
        {
            restore_raw_task = true;
        }
        if (restore_raw_task)
        {
            selection.selected_task_id = selection.raw_task_id;
            selection.selected_score = selection.raw_score;
            selection.selected_raw_makespan = selection.raw_score;
        }
    }
    return selection;
}

std::vector<int> ordered_free_agents(
    SharedEnvironment* env,
    int order_mode,
    const TaskTopologyCreditConfig& topology_credit_config)
{
    struct AgentCandidate
    {
        int agent_id = -1;
        int best_makespan = INT_MAX;
    };

    std::vector<AgentCandidate> candidates;
    candidates.reserve(free_agents.size());
    for (int agent_id : free_agents)
    {
        if (order_mode == 2 || order_mode == 4)
        {
            candidates.push_back(AgentCandidate{agent_id, 0});
            continue;
        }
        if (order_mode == 5 || order_mode == 6)
        {
            const int location =
                agent_id >= 0 &&
                agent_id < static_cast<int>(env->curr_states.size())
                    ? env->curr_states[agent_id].location
                    : INT_MAX;
            candidates.push_back(AgentCandidate{agent_id, location});
            continue;
        }
        int best = INT_MAX;
        for (int task_id : free_tasks)
        {
            const int makespan =
                task_makespan_for_agent(env, agent_id, task_id);
            best = std::min(
                best,
                adjusted_task_score(
                    env,
                    agent_id,
                    task_id,
                    makespan,
                    topology_credit_config));
        }
        candidates.push_back(AgentCandidate{agent_id, best});
    }

    std::sort(
        candidates.begin(),
        candidates.end(),
        [order_mode](const AgentCandidate& lhs, const AgentCandidate& rhs) {
            if (order_mode == 2)
                return lhs.agent_id < rhs.agent_id;
            if (order_mode == 4)
                return lhs.agent_id > rhs.agent_id;
            if (order_mode == 5 && lhs.best_makespan != rhs.best_makespan)
                return lhs.best_makespan < rhs.best_makespan;
            if (order_mode == 6 && lhs.best_makespan != rhs.best_makespan)
                return lhs.best_makespan > rhs.best_makespan;
            if (order_mode == 5 || order_mode == 6)
                return lhs.agent_id < rhs.agent_id;
            if (order_mode == 3 && lhs.best_makespan != rhs.best_makespan)
                return lhs.best_makespan > rhs.best_makespan;
            if (lhs.best_makespan != rhs.best_makespan)
                return lhs.best_makespan < rhs.best_makespan;
            return lhs.agent_id < rhs.agent_id;
        });

    std::vector<int> ordered_agents;
    ordered_agents.reserve(candidates.size());
    for (const AgentCandidate& candidate : candidates)
        ordered_agents.push_back(candidate.agent_id);
    return ordered_agents;
}

bool assign_best_task_for_agent(
    SharedEnvironment* env,
    int agent_id,
    std::vector<int>& proposed_schedule,
    int task_tie_mode,
    const TaskTopologyCreditConfig& topology_credit_config)
{
    assert(env->curr_task_schedule[agent_id] == -1);

    const TaskSelectionResult selection =
        select_best_task_for_agent(
            env,
            agent_id,
            task_tie_mode,
            true,
            topology_credit_config,
            TimePoint::max(),
            false);
    if (topology_credit_config.assignment_diagnostics_enable > 0)
        record_task_assignment_diagnostics(
            env,
            selection,
            topology_credit_config);

    if (selection.selected_task_id == -1)
    {
        proposed_schedule[agent_id] = -1;
        return false;
    }

    proposed_schedule[agent_id] = selection.selected_task_id;
    free_agents.erase(agent_id);
    free_tasks.erase(selection.selected_task_id);
    return true;
}

} // namespace

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    // cout<<"schedule initialise limit" << preprocess_time_limit<<endl;
    // DefaultPlanner::init_heuristics(env);
    mt.seed(0);
    return;
}

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule,  SharedEnvironment* env)
{
    //use at most half of time_limit to compute schedule, -10 for timing error tolerance
    //so that the remainning time are left for path planner
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);
    // cout<<"schedule plan limit" << time_limit <<endl;

    // the default scheduler keep track of all the free agents and unassigned (=free) tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    const int order_mode = default_scheduler_order_mode(env);
    const int task_tie_mode = default_scheduler_task_tie_mode(env);
    const TaskTopologyCreditConfig topology_credit_config =
        default_scheduler_task_topology_config(env);
    advance_task_assignment_diagnostics(env, topology_credit_config);
    if (order_mode > 0)
    {
        for (int agent_id :
             ordered_free_agents(env, order_mode, topology_credit_config))
        {
            if (std::chrono::steady_clock::now() > endtime)
                break;
            if (free_agents.find(agent_id) == free_agents.end())
                continue;
            assign_best_task_for_agent(
                env,
                agent_id,
                proposed_schedule,
                task_tie_mode,
                topology_credit_config);
        }
        return;
    }

    clock_t start = clock();

    // iterate over the free agents to decide which task to assign to each of them
    std::unordered_set<int>::iterator it = free_agents.begin();
    while (it != free_agents.end())
    {
        //keep assigning until timeout
        if (std::chrono::steady_clock::now() > endtime)
        {
            break;
        }
        int i = *it;

        assert(env->curr_task_schedule[i] == -1);

        const TaskSelectionResult selection =
            select_best_task_for_agent(
                env,
                i,
                task_tie_mode,
                task_tie_mode > 0,
                topology_credit_config,
                endtime,
                true);
        if (topology_credit_config.assignment_diagnostics_enable > 0)
            record_task_assignment_diagnostics(
                env,
                selection,
                topology_credit_config);

        // assign the best free task to the agent i (assuming one exists)
        if (selection.selected_task_id != -1){
            proposed_schedule[i] = selection.selected_task_id;
            it = free_agents.erase(it);
            free_tasks.erase(selection.selected_task_id);
        }
        // nothing to assign
        else{
            proposed_schedule[i] = -1;
            it++;
        }
    }
    // #ifndef NDEBUG
    // cout << "Time Usage: " <<  ((float)(clock() - start))/CLOCKS_PER_SEC <<endl;
    // cout << "new free agents: " << env->new_freeagents.size() << " new tasks: "<< env->new_tasks.size() <<  endl;
    // cout << "free agents: " << free_agents.size() << " free tasks: " << free_tasks.size() << endl;
    // #endif
    return;
}
}
