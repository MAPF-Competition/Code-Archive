#include "combined_track_profile.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace CombinedTrackProfile {
namespace {

struct SceneClassificationCacheEntry
{
    std::string map_name;
    int num_agents = -1;
    int rows = -1;
    int cols = -1;
    std::size_t map_size = 0;
    std::string forced_profile;
    std::string forced_official_instance;
    SceneClassification scene;
};

std::unordered_map<const SharedEnvironment*, SceneClassificationCacheEntry>
    scene_classification_cache;
std::mutex scene_classification_cache_mutex;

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
    value = lower_copy(value);
    std::string token;
    token.reserve(value.size());
    bool last_was_separator = false;
    for (unsigned char raw : value)
    {
        if (std::isalnum(raw) != 0)
        {
            token.push_back(static_cast<char>(raw));
            last_was_separator = false;
            continue;
        }
        if (!token.empty() && !last_was_separator)
        {
            token.push_back('_');
            last_was_separator = true;
        }
    }
    while (!token.empty() && token.back() == '_')
        token.pop_back();
    if (token.empty())
        return "unknown_map";
    return token;
}

std::string uppercase_token(std::string value)
{
    std::transform(
        value.begin(),
        value.end(),
        value.begin(),
        [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
    return value;
}

bool env_flag(const char* name, bool& value)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return false;
    value = std::string(raw) != "0";
    return true;
}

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
        if (identifier_token(token) == identifier_token(needle))
            return true;
    }
    return false;
}

const char* scene_profile_token(SceneProfile profile)
{
    switch (profile)
    {
    case SceneProfile::Official:
        return "official";
    case SceneProfile::Warehouse:
        return "warehouse";
    case SceneProfile::IronHarvest:
        return "iron_harvest";
    case SceneProfile::City:
        return "city";
    case SceneProfile::Game:
        return "game";
    case SceneProfile::Maze:
        return "maze";
    case SceneProfile::Random:
        return "random";
    case SceneProfile::Room:
        return "room";
    }
    return "official";
}

const char* agent_scale_token(AgentScale scale)
{
    switch (scale)
    {
    case AgentScale::Tiny:
        return "tiny";
    case AgentScale::Small:
        return "small";
    case AgentScale::Medium:
        return "medium";
    case AgentScale::Large:
        return "large";
    case AgentScale::Huge:
        return "huge";
    }
    return "tiny";
}

AgentScale classify_agent_scale(int num_agents)
{
    if (num_agents >= 5000)
        return AgentScale::Huge;
    if (num_agents >= 1000)
        return AgentScale::Large;
    if (num_agents >= 400)
        return AgentScale::Medium;
    if (num_agents >= 200)
        return AgentScale::Small;
    return AgentScale::Tiny;
}

SceneProfile detect_scene_profile(const std::string& map_name)
{
    if (map_name.find("warehouse") != std::string::npos ||
        map_name.find("sortation") != std::string::npos ||
        map_name.find("fulfill") != std::string::npos)
    {
        return SceneProfile::Warehouse;
    }
    if (map_name.find("scene_mp") != std::string::npos ||
        map_name.find("iron") != std::string::npos ||
        map_name.find("harvest") != std::string::npos)
    {
        return SceneProfile::IronHarvest;
    }
    if (map_name.find("boston") != std::string::npos ||
        map_name.find("city") != std::string::npos)
    {
        return SceneProfile::City;
    }
    if (map_name.find("orz") != std::string::npos ||
        map_name.find("game") != std::string::npos)
    {
        return SceneProfile::Game;
    }
    if (map_name.find("maze") != std::string::npos)
        return SceneProfile::Maze;
    if (map_name.find("random") != std::string::npos)
        return SceneProfile::Random;
    if (map_name.find("room") != std::string::npos)
        return SceneProfile::Room;
    return SceneProfile::Official;
}

SceneProfile forced_scene_profile(const std::string& forced)
{
    if (forced == "warehouse" ||
        forced == "fulfill" ||
        forced == "sortation")
    {
        return SceneProfile::Warehouse;
    }
    if (forced == "iron_harvest" ||
        forced == "iron" ||
        forced == "harvest")
    {
        return SceneProfile::IronHarvest;
    }
    if (forced == "city")
        return SceneProfile::City;
    if (forced == "game" || forced == "orz")
        return SceneProfile::Game;
    if (forced == "maze")
        return SceneProfile::Maze;
    if (forced == "random")
        return SceneProfile::Random;
    if (forced == "room")
        return SceneProfile::Room;
    return SceneProfile::Official;
}

bool token_list_contains_profile_alias(
    const std::string& raw,
    SceneProfile profile)
{
    const std::string canonical = scene_profile_token(profile);
    if (token_list_contains(raw, canonical))
        return true;
    if (profile == SceneProfile::Warehouse)
    {
        return token_list_contains(raw, "fulfill") ||
               token_list_contains(raw, "sortation");
    }
    if (profile == SceneProfile::IronHarvest)
    {
        return token_list_contains(raw, "iron") ||
               token_list_contains(raw, "harvest");
    }
    if (profile == SceneProfile::Game)
        return token_list_contains(raw, "orz");
    return false;
}

const char* experimental_allowlist_env()
{
    return "LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST";
}

const char* component_name(Component component)
{
    switch (component)
    {
    case Component::Scheduler:
        return "scheduler";
    case Component::Planner:
        return "planner";
    case Component::Executor:
        return "executor";
    }
    return "";
}

std::string env_string(const char* name)
{
    const char* raw = std::getenv(name);
    if (raw == nullptr || raw[0] == '\0')
        return "";
    return std::string(raw);
}

std::string forced_official_instance_name()
{
    const std::string forced = env_string("LORR_COMBINED_OFFICIAL_INSTANCE");
    if (forced.empty())
        return "";
    return identifier_token(forced);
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
    SceneProfile profile,
    const std::string& map_token,
    int num_agents)
{
    if (profile == SceneProfile::Random &&
        map_token.find("random") != std::string::npos)
    {
        return "rand_a";
    }
    if (num_agents <= 0)
        return "";
    if (profile == SceneProfile::Warehouse &&
        (map_token.find("warehouse") != std::string::npos ||
         map_token.find("sortation") != std::string::npos ||
         map_token.find("fulfill") != std::string::npos))
    {
        if (num_agents >= 4500)
            return "fulfill_b";
        if (num_agents >= 2200)
            return "fulfill_a";
        return "fulfill_c";
    }
    if (profile == SceneProfile::Room &&
        map_token.find("room") != std::string::npos)
    {
        if (num_agents >= 200)
            return "room_b";
        return "room_a";
    }
    if (profile == SceneProfile::City &&
        (map_token.find("boston") != std::string::npos ||
         map_token.find("bos") != std::string::npos))
    {
        return "bos";
    }
    if (profile == SceneProfile::Game &&
        (map_token.find("orz") != std::string::npos ||
         map_token.find("game") != std::string::npos))
    {
        return "orz";
    }
    if (profile == SceneProfile::Maze &&
        map_token.find("maze") != std::string::npos)
    {
        if (num_agents >= 80)
            return "maze_b";
        return "maze_a";
    }
    return "";
}

bool experimental_profile_default_disabled(SceneProfile profile)
{
    return profile == SceneProfile::Warehouse ||
           profile == SceneProfile::IronHarvest ||
           profile == SceneProfile::Game;
}

int ratio_permille(int numerator, int denominator)
{
    if (numerator <= 0 || denominator <= 0)
        return 0;
    return static_cast<int>(
        (1000LL * static_cast<long long>(numerator)) /
        static_cast<long long>(denominator));
}

void classify_map_topology(
    const SharedEnvironment& env,
    SceneClassification& scene)
{
    const std::size_t expected_cells =
        static_cast<std::size_t>(std::max(0, env.rows)) *
        static_cast<std::size_t>(std::max(0, env.cols));
    if (env.rows <= 0 || env.cols <= 0 || env.map.empty() ||
        env.map.size() != expected_cells)
    {
        return;
    }

    auto traversable = [&](int location) -> bool {
        return location >= 0 &&
               location < static_cast<int>(env.map.size()) &&
               env.map[location] != 1;
    };

    for (int row = 0; row < env.rows; ++row)
    {
        for (int col = 0; col < env.cols; ++col)
        {
            const int location = row * env.cols + col;
            if (!traversable(location))
                continue;

            scene.traversable_cells += 1;
            std::vector<std::pair<int, int>> neighbors;
            neighbors.reserve(4);
            for (const auto [dr, dc] :
                 {std::pair<int, int>{-1, 0},
                  std::pair<int, int>{1, 0},
                  std::pair<int, int>{0, -1},
                  std::pair<int, int>{0, 1}})
            {
                const int next_row = row + dr;
                const int next_col = col + dc;
                if (next_row < 0 || next_row >= env.rows ||
                    next_col < 0 || next_col >= env.cols)
                {
                    continue;
                }
                const int next_location = next_row * env.cols + next_col;
                if (traversable(next_location))
                    neighbors.emplace_back(dr, dc);
            }

            const int degree = static_cast<int>(neighbors.size());
            if (degree <= 1)
            {
                scene.dead_end_cells += 1;
                continue;
            }
            if (degree == 2)
            {
                scene.corridor_cells += 1;
                const auto& lhs = neighbors[0];
                const auto& rhs = neighbors[1];
                const bool straight =
                    lhs.first == -rhs.first && lhs.second == -rhs.second;
                if (straight)
                    scene.straight_corridor_cells += 1;
                else
                    scene.turn_corridor_cells += 1;
                continue;
            }
            scene.junction_cells += 1;
        }
    }

    scene.dead_end_ratio_permille =
        ratio_permille(scene.dead_end_cells, scene.traversable_cells);
    scene.corridor_ratio_permille =
        ratio_permille(scene.corridor_cells, scene.traversable_cells);
    scene.straight_corridor_ratio_permille =
        ratio_permille(scene.straight_corridor_cells, scene.traversable_cells);
    scene.turn_corridor_ratio_permille =
        ratio_permille(scene.turn_corridor_cells, scene.traversable_cells);
    scene.junction_ratio_permille =
        ratio_permille(scene.junction_cells, scene.traversable_cells);

    scene.narrow_corridor_topology =
        scene.corridor_ratio_permille >= 350 &&
        scene.junction_ratio_permille <= 550;
    scene.junction_dense_topology =
        scene.junction_ratio_permille >= 700 &&
        scene.turn_corridor_ratio_permille >= 80;
}

bool default_component_enabled(
    const SharedEnvironment& env,
    const SceneClassification& scene,
    Component component)
{
    const std::string component_token =
        "COMBINED_" + uppercase_token(component_name(component)) + "_ENABLE";
    std::vector<std::string> prefixes;
    if (!scene.official_profile_instance_name.empty())
        prefixes.push_back(scene.official_profile_instance_name);
    if (!scene.official_instance_name.empty())
        prefixes.push_back(scene.official_instance_name);
    prefixes.push_back(scene.profile_instance_name);
    prefixes.push_back(scene.instance_name);
    prefixes.push_back(scene.profile_name + "_a" + std::to_string(env.num_of_agents));
    prefixes.push_back(scene.profile_name + "_" + scene.agent_scale_name);

    for (const std::string& prefix : prefixes)
    {
        const std::string key =
            "LORR_" + uppercase_token(identifier_token(prefix)) + "_" +
            component_token;
        bool override_value = false;
        if (env_flag(key.c_str(), override_value))
            return override_value;
    }

    if (scene.profile == SceneProfile::Room)
    {
        return scene.agent_scale != AgentScale::Huge &&
               (component == Component::Scheduler ||
                component == Component::Executor);
    }
    if (scene.profile == SceneProfile::City)
    {
        return scene.agent_scale != AgentScale::Tiny &&
               component == Component::Scheduler;
    }
    return scene.profile == SceneProfile::Random &&
           component == Component::Scheduler &&
           env.num_of_agents >= 400;
}

bool experimental_profile_allowlist_allows(
    const SceneClassification& scene,
    Component component)
{
    const char* raw = std::getenv(experimental_allowlist_env());
    if (raw == nullptr || raw[0] == '\0')
        return false;

    const std::string allowlist = lower_copy(raw);
    if (token_list_contains(allowlist, "all") ||
        token_list_contains(allowlist, "unsafe_all") ||
        token_list_contains_profile_alias(allowlist, scene.profile))
    {
        return true;
    }
    if ((!scene.official_instance_name.empty() &&
         token_list_contains(allowlist, scene.official_instance_name)) ||
        (!scene.official_profile_instance_name.empty() &&
         token_list_contains(allowlist, scene.official_profile_instance_name)))
    {
        return true;
    }

    const std::string component_token =
        scene.profile_name + "_" + component_name(component);
    if (token_list_contains(allowlist, component_token))
        return true;
    const std::string component_suffix =
        "_" + std::string(component_name(component));
    if (token_list_contains(allowlist, scene.profile_instance_name) ||
        token_list_contains(
            allowlist,
            scene.profile_instance_name + "_" + component_name(component)) ||
        token_list_contains(allowlist, scene.instance_name) ||
        token_list_contains(
            allowlist,
            scene.instance_name + "_" + component_name(component)) ||
        (!scene.official_instance_name.empty() &&
         token_list_contains(
             allowlist,
             scene.official_instance_name + component_suffix)) ||
        (!scene.official_profile_instance_name.empty() &&
         token_list_contains(
             allowlist,
             scene.official_profile_instance_name + component_suffix)))
    {
        return true;
    }

    if (scene.profile == SceneProfile::Warehouse)
    {
        return token_list_contains(allowlist, "fulfill" + component_suffix) ||
               token_list_contains(allowlist, "sortation" + component_suffix);
    }
    if (scene.profile == SceneProfile::IronHarvest)
    {
        return token_list_contains(allowlist, "iron" + component_suffix) ||
               token_list_contains(allowlist, "harvest" + component_suffix);
    }
    if (scene.profile == SceneProfile::Game)
        return token_list_contains(allowlist, "orz" + component_suffix);
    return false;
}

bool forced_profile_allows_component(
    const std::string& profile,
    Component component)
{
    if (profile == "all" || profile == "unsafe_all")
        return true;
    if (profile == "official" || profile == "default" || profile == "none")
        return false;
    if (profile == "warehouse" ||
        profile == "iron_harvest" ||
        profile == "city" ||
        profile == "game" ||
        profile == "orz" ||
        profile == "maze" ||
        profile == "random" ||
        profile == "room")
    {
        return true;
    }

    switch (component)
    {
    case Component::Scheduler:
        return profile == "combined_scheduler" ||
               profile == "scheduler" ||
               profile == "warehouse_scheduler" ||
               profile == "iron_harvest_scheduler" ||
               profile == "game_scheduler" ||
               profile == "orz_scheduler";
    case Component::Planner:
        return profile == "combined_planner" ||
               profile == "planner" ||
               profile == "external_facade" ||
               profile == "warehouse_planner" ||
               profile == "iron_harvest_planner" ||
               profile == "game_planner" ||
               profile == "orz_planner";
    case Component::Executor:
        return profile == "combined_executor" ||
               profile == "executor" ||
               profile == "warehouse_executor" ||
               profile == "iron_harvest_executor" ||
               profile == "game_executor" ||
               profile == "orz_executor";
    }
    return false;
}

bool profile_allowlist_allows(
    const ScenePolicy& policy,
    Component component)
{
    const char* raw = std::getenv("LORR_COMBINED_SCENE_PROFILE_ALLOWLIST");
    if (policy.experimental_profile_default_disabled)
    {
        if (raw != nullptr && raw[0] != '\0')
        {
            const std::string allowlist = lower_copy(raw);
            if (token_list_contains(allowlist, "unsafe_all"))
                return true;
        }
        return experimental_profile_allowlist_allows(policy.scene, component);
    }

    if (raw == nullptr || raw[0] == '\0')
        return false;

    const std::string allowlist = lower_copy(raw);
    if (token_list_contains(allowlist, "all") ||
        token_list_contains(allowlist, "unsafe_all") ||
        token_list_contains_profile_alias(allowlist, policy.scene.profile) ||
        (!policy.scene.official_profile_instance_name.empty() &&
         token_list_contains(
             allowlist,
             policy.scene.official_profile_instance_name)) ||
        (!policy.scene.official_instance_name.empty() &&
         token_list_contains(allowlist, policy.scene.official_instance_name)) ||
        token_list_contains(allowlist, policy.scene.profile_instance_name) ||
        token_list_contains(allowlist, policy.scene.instance_name))
    {
        return true;
    }

    switch (component)
    {
    case Component::Scheduler:
        return token_list_contains(allowlist, "scheduler");
    case Component::Planner:
        return token_list_contains(allowlist, "planner");
    case Component::Executor:
        return token_list_contains(allowlist, "executor");
    }
    return false;
}

} // namespace

SceneClassification classify_scene(const SharedEnvironment& env)
{
    const std::string forced_profile = lower_copy(env_string("LORR_COMBINED_SCENE_PROFILE"));
    const std::string forced_official_instance = forced_official_instance_name();

    {
        std::lock_guard<std::mutex> lock(scene_classification_cache_mutex);
        const auto cached = scene_classification_cache.find(&env);
        if (cached != scene_classification_cache.end())
        {
            const SceneClassificationCacheEntry& entry = cached->second;
            if (entry.map_name == env.map_name &&
                entry.num_agents == env.num_of_agents &&
                entry.rows == env.rows &&
                entry.cols == env.cols &&
                entry.map_size == env.map.size() &&
                entry.forced_profile == forced_profile &&
                entry.forced_official_instance == forced_official_instance)
            {
                return entry.scene;
            }
        }
    }

    SceneClassification scene;
    scene.map_name_lower = lower_copy(env.map_name);
    scene.map_token = identifier_token(scene.map_name_lower);
    scene.agent_scale = classify_agent_scale(env.num_of_agents);
    scene.agent_scale_name = agent_scale_token(scene.agent_scale);
    scene.huge_instance =
        env.num_of_agents >= 5000 && env.map.size() >= 1000000;

    if (!forced_profile.empty())
    {
        const SceneProfile forced_scene = forced_scene_profile(forced_profile);
        if (forced_scene != SceneProfile::Official)
            scene.profile = forced_scene;
        else
            scene.profile = detect_scene_profile(scene.map_name_lower);
    }
    else
    {
        scene.profile = detect_scene_profile(scene.map_name_lower);
    }

    scene.profile_name = scene_profile_token(scene.profile);
    if (!forced_official_instance.empty())
    {
        scene.official_instance_name = forced_official_instance;
    }
    else
    {
        scene.official_instance_name =
            detect_official_instance_name_from_map_token(scene.map_token);
        if (scene.official_instance_name.empty())
        {
            scene.official_instance_name =
                infer_official_instance_name(
                    scene.profile,
                    scene.map_token,
                    env.num_of_agents);
        }
    }
    if (!scene.official_instance_name.empty())
    {
        scene.official_profile_instance_name =
            scene.profile_name + "_" + scene.official_instance_name;
    }
    scene.instance_name =
        scene.map_token + "_a" + std::to_string(env.num_of_agents);
    scene.profile_instance_name =
        scene.profile_name + "_" + scene.instance_name;
    if (scene.profile == SceneProfile::Maze ||
        scene.profile == SceneProfile::Room ||
        map_name_matches_topology_like_family(scene.map_name_lower))
    {
        classify_map_topology(env, scene);
    }

    {
        std::lock_guard<std::mutex> lock(scene_classification_cache_mutex);
        SceneClassificationCacheEntry& entry = scene_classification_cache[&env];
        entry.map_name = env.map_name;
        entry.num_agents = env.num_of_agents;
        entry.rows = env.rows;
        entry.cols = env.cols;
        entry.map_size = env.map.size();
        entry.forced_profile = forced_profile;
        entry.forced_official_instance = forced_official_instance;
        entry.scene = scene;
    }
    return scene;
}

ScenePolicy scene_policy(const SharedEnvironment& env)
{
    ScenePolicy policy;
    policy.scene = classify_scene(env);
    policy.experimental_profile_default_disabled =
        experimental_profile_default_disabled(policy.scene.profile);
    policy.default_scheduler_enabled =
        default_component_enabled(env, policy.scene, Component::Scheduler);
    policy.default_planner_enabled =
        default_component_enabled(env, policy.scene, Component::Planner);
    policy.default_executor_enabled =
        default_component_enabled(env, policy.scene, Component::Executor);
    return policy;
}

std::string scene_profile_name(const SharedEnvironment& env)
{
    const char* forced = std::getenv("LORR_COMBINED_SCENE_PROFILE");
    if (forced != nullptr && forced[0] != '\0')
        return lower_copy(forced);
    return classify_scene(env).profile_name;
}

std::string scene_agent_scale_name(const SharedEnvironment& env)
{
    return classify_scene(env).agent_scale_name;
}

std::string scene_profile_agent_scale_name(const SharedEnvironment& env)
{
    const SceneClassification scene = classify_scene(env);
    return scene.profile_name + "_" + scene.agent_scale_name;
}

std::string scene_map_token(const SharedEnvironment& env)
{
    return classify_scene(env).map_token;
}

std::string scene_official_instance_name(const SharedEnvironment& env)
{
    return classify_scene(env).official_instance_name;
}

std::string scene_official_profile_instance_name(const SharedEnvironment& env)
{
    return classify_scene(env).official_profile_instance_name;
}

std::string scene_instance_name(const SharedEnvironment& env)
{
    return classify_scene(env).instance_name;
}

std::string scene_profile_instance_name(const SharedEnvironment& env)
{
    return classify_scene(env).profile_instance_name;
}

int scene_scoped_env_int_or_default(
    const SharedEnvironment& env,
    const std::string& suffix,
    int default_value)
{
    const SceneClassification scene = classify_scene(env);
    std::vector<std::string> prefixes;
    if (!scene.official_profile_instance_name.empty())
        prefixes.push_back(scene.official_profile_instance_name);
    if (!scene.official_instance_name.empty())
        prefixes.push_back(scene.official_instance_name);
    prefixes.push_back(scene.profile_instance_name);
    prefixes.push_back(scene.instance_name);
    prefixes.push_back(scene.map_token);
    prefixes.push_back(
        scene.profile_name + "_a" + std::to_string(env.num_of_agents));
    prefixes.push_back(scene.profile_name + "_" + scene.agent_scale_name);
    prefixes.push_back(scene.profile_name);
    prefixes.push_back(scene.agent_scale_name);

    const std::string normalized_suffix =
        uppercase_token(identifier_token(suffix));
    for (const std::string& prefix : prefixes)
    {
        if (prefix.empty())
            continue;
        const std::string key =
            "LORR_" + uppercase_token(identifier_token(prefix)) + "_" +
            normalized_suffix;
        if (std::getenv(key.c_str()) != nullptr)
            return env_int_or_default(key.c_str(), default_value);
    }
    return default_value;
}

bool scene_matches_profile(const SharedEnvironment& env, SceneProfile profile)
{
    return classify_scene(env).profile == profile;
}

bool scene_matches_agent_scale(const SharedEnvironment& env, AgentScale scale)
{
    return classify_scene(env).agent_scale == scale;
}

bool scene_matches_narrow_corridor_topology(const SharedEnvironment& env)
{
    return classify_scene(env).narrow_corridor_topology;
}

bool scene_matches_junction_dense_topology(const SharedEnvironment& env)
{
    return classify_scene(env).junction_dense_topology;
}

bool component_enabled(
    const SharedEnvironment& env,
    const char* component_env_name,
    Component component)
{
    const ScenePolicy policy = scene_policy(env);

    bool component_override = false;
    if (env_flag(component_env_name, component_override))
    {
        if (!component_override)
            return false;
        const char* forced = std::getenv("LORR_COMBINED_SCENE_PROFILE");
        if (forced != nullptr && forced[0] != '\0')
            return forced_profile_allows_component(lower_copy(forced), component);
        if (policy.experimental_profile_default_disabled)
            return experimental_profile_allowlist_allows(policy.scene, component);
        return true;
    }

    bool track_enabled = false;
    if (!env_flag("LORR_COMBINED_TRACK_ENABLE", track_enabled))
    {
        switch (component)
        {
        case Component::Scheduler:
            return policy.default_scheduler_enabled;
        case Component::Planner:
            return policy.default_planner_enabled;
        case Component::Executor:
            return policy.default_executor_enabled;
        }
        return false;
    }
    if (!track_enabled)
        return false;

    const char* forced = std::getenv("LORR_COMBINED_SCENE_PROFILE");
    if (forced != nullptr && forced[0] != '\0')
        return forced_profile_allows_component(lower_copy(forced), component);

    return profile_allowlist_allows(policy, component);
}

} // namespace CombinedTrackProfile
