#pragma once

#include "SharedEnv.h"

#include <algorithm>
#include <cctype>
#include <string>

namespace CombinedTrackProfile {

enum class Component
{
    Scheduler,
    Planner,
    Executor,
};

enum class SceneProfile
{
    Official,
    Warehouse,
    IronHarvest,
    City,
    Game,
    Maze,
    Random,
    Room,
};

enum class AgentScale
{
    Tiny,
    Small,
    Medium,
    Large,
    Huge,
};

struct SceneClassification
{
    SceneProfile profile = SceneProfile::Official;
    std::string profile_name;
    AgentScale agent_scale = AgentScale::Tiny;
    std::string agent_scale_name;
    std::string map_name_lower;
    std::string map_token;
    std::string official_instance_name;
    std::string official_profile_instance_name;
    std::string instance_name;
    std::string profile_instance_name;
    bool huge_instance = false;
    int traversable_cells = 0;
    int dead_end_cells = 0;
    int corridor_cells = 0;
    int straight_corridor_cells = 0;
    int turn_corridor_cells = 0;
    int junction_cells = 0;
    int dead_end_ratio_permille = 0;
    int corridor_ratio_permille = 0;
    int straight_corridor_ratio_permille = 0;
    int turn_corridor_ratio_permille = 0;
    int junction_ratio_permille = 0;
    bool narrow_corridor_topology = false;
    bool junction_dense_topology = false;
};

struct ScenePolicy
{
    SceneClassification scene;
    bool experimental_profile_default_disabled = false;
    bool default_scheduler_enabled = false;
    bool default_planner_enabled = false;
    bool default_executor_enabled = false;
};

SceneClassification classify_scene(const SharedEnvironment& env);
ScenePolicy scene_policy(const SharedEnvironment& env);
std::string scene_profile_name(const SharedEnvironment& env);
std::string scene_agent_scale_name(const SharedEnvironment& env);
std::string scene_profile_agent_scale_name(const SharedEnvironment& env);
std::string scene_map_token(const SharedEnvironment& env);
std::string scene_official_instance_name(const SharedEnvironment& env);
std::string scene_official_profile_instance_name(const SharedEnvironment& env);
std::string scene_instance_name(const SharedEnvironment& env);
std::string scene_profile_instance_name(const SharedEnvironment& env);
int scene_scoped_env_int_or_default(
    const SharedEnvironment& env,
    const std::string& suffix,
    int default_value);
bool scene_matches_profile(const SharedEnvironment& env, SceneProfile profile);
bool scene_matches_agent_scale(const SharedEnvironment& env, AgentScale scale);
bool scene_matches_narrow_corridor_topology(const SharedEnvironment& env);
bool scene_matches_junction_dense_topology(const SharedEnvironment& env);
bool component_enabled(
    const SharedEnvironment& env,
    const char* component_env_name,
    Component component);

inline SceneProfile classify_map_name(const std::string& map_name)
{
    std::string lower = map_name;
    std::transform(
        lower.begin(),
        lower.end(),
        lower.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (lower.find("warehouse") != std::string::npos ||
        lower.find("sortation") != std::string::npos ||
        lower.find("fulfill") != std::string::npos)
    {
        return SceneProfile::Warehouse;
    }
    if (lower.find("scene_mp") != std::string::npos ||
        lower.find("iron") != std::string::npos ||
        lower.find("harvest") != std::string::npos)
    {
        return SceneProfile::IronHarvest;
    }
    if (lower.find("boston") != std::string::npos ||
        lower.find("city") != std::string::npos)
    {
        return SceneProfile::City;
    }
    if (lower.find("orz") != std::string::npos ||
        lower.find("game") != std::string::npos)
    {
        return SceneProfile::Game;
    }
    if (lower.find("maze") != std::string::npos)
        return SceneProfile::Maze;
    if (lower.find("random") != std::string::npos)
        return SceneProfile::Random;
    if (lower.find("room") != std::string::npos)
        return SceneProfile::Room;
    return SceneProfile::Official;
}

inline std::string normalize_scene_map_name(std::string map_name)
{
    std::transform(
        map_name.begin(),
        map_name.end(),
        map_name.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return map_name;
}

inline bool map_name_matches_generic_open_family(const std::string& map_name)
{
    const std::string lower = normalize_scene_map_name(map_name);
    return lower.find("generic_open") != std::string::npos;
}

inline bool map_name_matches_sparse_open_family(const std::string& map_name)
{
    const std::string lower = normalize_scene_map_name(map_name);
    return lower.find("sparse_open") != std::string::npos ||
           (lower.find("generic_open") != std::string::npos &&
            lower.find("sparse") != std::string::npos);
}

inline bool map_name_matches_city_like_family(const std::string& map_name)
{
    const std::string lower = normalize_scene_map_name(map_name);
    return classify_map_name(lower) == SceneProfile::City ||
           lower.find("paris") != std::string::npos;
}

inline bool map_name_matches_arena_like_family(const std::string& map_name)
{
    const std::string lower = normalize_scene_map_name(map_name);
    return classify_map_name(lower) == SceneProfile::Game ||
           lower.find("brc") != std::string::npos;
}

inline bool map_name_matches_topology_like_family(const std::string& map_name)
{
    const std::string lower = normalize_scene_map_name(map_name);
    return lower.find("topology") != std::string::npos;
}

inline bool scene_matches_generic_open_family(const SharedEnvironment& env)
{
    return map_name_matches_generic_open_family(env.map_name);
}

inline bool scene_matches_sparse_open_family(const SharedEnvironment& env)
{
    return map_name_matches_sparse_open_family(env.map_name);
}

inline bool scene_matches_city_like_family(const SharedEnvironment& env)
{
    return map_name_matches_city_like_family(env.map_name);
}

inline bool scene_matches_arena_like_family(const SharedEnvironment& env)
{
    return map_name_matches_arena_like_family(env.map_name);
}

inline bool scene_matches_topology_like_family(const SharedEnvironment& env)
{
    return map_name_matches_topology_like_family(env.map_name);
}

} // namespace CombinedTrackProfile
