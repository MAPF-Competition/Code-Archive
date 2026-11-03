#include "runtime.h"

#include <algorithm>
#include <cstdlib>
#include <sstream>

namespace DefaultPlanner
{
namespace
{

RuntimeConfig g_runtime_config;
RuntimeStats g_runtime_stats;
bool g_initialized = false;
std::string g_map_hash;

std::string strip_extension(const std::string& map_name)
{
    const size_t dot = map_name.find_last_of('.');
    if (dot == std::string::npos)
    {
        return map_name;
    }
    return map_name.substr(0, dot);
}

bool env_flag_enabled(const char* name)
{
    const char* value = std::getenv(name);
    if (value == nullptr)
    {
        return false;
    }
    return std::string(value) != "0";
}

int env_int_or(const char* name, int fallback)
{
    const char* value = std::getenv(name);
    if (value == nullptr || *value == '\0')
    {
        return fallback;
    }
    return std::atoi(value);
}

void apply_overrides(RuntimeConfig& cfg)
{
    cfg.use_assets = !env_flag_enabled("LORR_DISABLE_ASSETS");
    cfg.use_guidance = !env_flag_enabled("LORR_DISABLE_GUIDANCE");
    cfg.use_repair = !env_flag_enabled("LORR_DISABLE_REPAIR");

    cfg.scheduler_budget_percent = std::max(1, env_int_or("LORR_SCHEDULER_BUDGET_PERCENT", cfg.scheduler_budget_percent));
    cfg.planner_window = std::max(1, env_int_or("LORR_PLANNER_WINDOW", cfg.planner_window));
    cfg.commit_horizon = std::max(1, env_int_or("LORR_COMMIT_HORIZON", cfg.commit_horizon));
    cfg.executor_buffer = std::max(1, env_int_or("LORR_EXECUTOR_BUFFER", cfg.executor_buffer));
    cfg.scheduler_bucket_size = std::max(4, env_int_or("LORR_SCHEDULER_BUCKET_SIZE", cfg.scheduler_bucket_size));
    cfg.scheduler_candidate_limit = std::max(4, env_int_or("LORR_SCHEDULER_CANDIDATE_LIMIT", cfg.scheduler_candidate_limit));
    cfg.max_guide_updates = std::max(0, env_int_or("LORR_MAX_GUIDE_UPDATES", cfg.max_guide_updates));
    cfg.repair_agent_limit = std::max(0, env_int_or("LORR_REPAIR_AGENT_LIMIT", cfg.repair_agent_limit));
    cfg.repair_beam_width = std::max(4, env_int_or("LORR_REPAIR_BEAM_WIDTH", cfg.repair_beam_width));
    cfg.repair_wait_penalty = std::max(0, env_int_or("LORR_REPAIR_WAIT_PENALTY", cfg.repair_wait_penalty));
    cfg.repair_horizon = std::max(0, env_int_or("LORR_REPAIR_HORIZON", cfg.repair_horizon));

    cfg.astar_max_expansions = std::max(256, env_int_or("LORR_ASTAR_MAX_EXPANSIONS", cfg.astar_max_expansions));
    cfg.astar_allow_partial = !env_flag_enabled("LORR_DISABLE_ASTAR_PARTIAL");
}

void apply_profile(RuntimeConfig& cfg, const SharedEnvironment* env)
{
    const std::string map = strip_extension(env->map_name);

    // Main round instance profiles (scenario set evolves over time).
    // These are conservative defaults meant to keep the planner within time limits while
    // still enabling guidance + bounded repairs.
    if (map == "bos" || map.find("bos_") != std::string::npos)
    {
        cfg.profile_name = "bos";
        cfg.scheduler_budget_percent = 16;
        cfg.planner_window = 7;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 16;
        cfg.scheduler_candidate_limit = 32;
        cfg.max_guide_updates = 192;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 256;
        cfg.repair_agent_limit = 10;
        cfg.repair_beam_width = 40;
        cfg.repair_wait_penalty = 3;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 12000;
        return;
    }

    if (map.find("fulfill") != std::string::npos)
    {
        cfg.profile_name = "fulfill";
        cfg.scheduler_budget_percent = 16;
        cfg.planner_window = 7;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 18;
        cfg.scheduler_candidate_limit = 40;
        cfg.max_guide_updates = 256;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 320;
        cfg.repair_agent_limit = 12;
        cfg.repair_beam_width = 40;
        cfg.repair_wait_penalty = 3;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 14000;
        return;
    }

    if (map == "iron" || map.find("iron_") != std::string::npos)
    {
        cfg.profile_name = "iron";
        cfg.scheduler_budget_percent = 16;
        cfg.planner_window = 7;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 16;
        cfg.scheduler_candidate_limit = 32;
        cfg.max_guide_updates = 220;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 256;
        cfg.repair_agent_limit = 10;
        cfg.repair_beam_width = 40;
        cfg.repair_wait_penalty = 3;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 12000;
        return;
    }

    if (map.find("maze") != std::string::npos)
    {
        cfg.profile_name = "maze";
        cfg.scheduler_budget_percent = 18;
        cfg.planner_window = 6;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 12;
        cfg.scheduler_candidate_limit = 24;
        cfg.max_guide_updates = 128;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 192;
        cfg.repair_agent_limit = 10;
        cfg.repair_beam_width = 32;
        cfg.repair_wait_penalty = 3;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 8000;
        return;
    }

    if (map == "orz" || map.find("orz_") != std::string::npos)
    {
        cfg.profile_name = "orz";
        cfg.scheduler_budget_percent = 16;
        cfg.planner_window = 7;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 16;
        cfg.scheduler_candidate_limit = 32;
        cfg.max_guide_updates = 220;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 256;
        cfg.repair_agent_limit = 12;
        cfg.repair_beam_width = 40;
        cfg.repair_wait_penalty = 3;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 12000;
        return;
    }

    if (map.find("rand") != std::string::npos)
    {
        cfg.profile_name = "rand";
        cfg.scheduler_budget_percent = 15;
        cfg.planner_window = 7;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 10;
        cfg.scheduler_candidate_limit = 20;
        cfg.max_guide_updates = 128;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 192;
        cfg.use_repair = true;
        cfg.repair_agent_limit = 8;
        cfg.repair_beam_width = 24;
        cfg.repair_wait_penalty = 2;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 6000;
        return;
    }

    if (map.find("room") != std::string::npos)
    {
        cfg.profile_name = "room";
        cfg.scheduler_budget_percent = 16;
        cfg.planner_window = 7;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 16;
        cfg.scheduler_candidate_limit = 32;
        cfg.max_guide_updates = 192;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 256;
        cfg.repair_agent_limit = 10;
        cfg.repair_beam_width = 40;
        cfg.repair_wait_penalty = 3;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 12000;
        return;
    }

    if (map.find("warehouse_large") != std::string::npos)
    {
        cfg.profile_name = "warehouse_large";
        cfg.scheduler_budget_percent = 12;
        cfg.planner_window = 6;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 18;
        cfg.scheduler_candidate_limit = 64;
        cfg.max_guide_updates = 320;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 384;
        cfg.repair_agent_limit = 10;
        cfg.repair_beam_width = 32;
        cfg.repair_wait_penalty = 4;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 12000;
        return;
    }

    if (map.find("sortation_large") != std::string::npos)
    {
        cfg.profile_name = "sortation_large";
        cfg.scheduler_budget_percent = 14;
        cfg.planner_window = 6;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 16;
        cfg.scheduler_candidate_limit = 48;
        cfg.max_guide_updates = 256;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 320;
        cfg.repair_agent_limit = 10;
        cfg.repair_beam_width = 32;
        cfg.repair_wait_penalty = 4;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 14000;
        return;
    }

    if (map.find("warehouse_small") != std::string::npos)
    {
        cfg.profile_name = "warehouse_small";
        cfg.scheduler_budget_percent = 18;
        cfg.planner_window = 6;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 14;
        cfg.scheduler_candidate_limit = 36;
        cfg.max_guide_updates = 192;
        cfg.max_flow_replans = 16;
        cfg.hot_endpoint_limit = 256;
        cfg.repair_agent_limit = 8;
        cfg.repair_beam_width = 40;
        cfg.repair_wait_penalty = 3;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 12000;
        return;
    }

    if (map.find("paris") != std::string::npos)
    {
        cfg.profile_name = "paris";
        cfg.scheduler_budget_percent = 16;
        cfg.planner_window = 7;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 20;
        cfg.scheduler_candidate_limit = 24;
        cfg.max_guide_updates = 220;
        cfg.max_flow_replans = 12;
        cfg.hot_endpoint_limit = 192;
        cfg.repair_agent_limit = 12;
        cfg.repair_beam_width = 48;
        cfg.repair_wait_penalty = 2;
        cfg.repair_horizon = 7;
        cfg.astar_max_expansions = 12000;
        return;
    }

    if (map.find("brc") != std::string::npos)
    {
        cfg.profile_name = "game";
        cfg.scheduler_budget_percent = 18;
        cfg.planner_window = 8;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 16;
        cfg.scheduler_candidate_limit = 20;
        cfg.max_guide_updates = 220;
        cfg.max_flow_replans = 8;
        cfg.hot_endpoint_limit = 160;
        cfg.repair_agent_limit = 10;
        cfg.repair_beam_width = 48;
        cfg.repair_wait_penalty = 2;
        cfg.repair_horizon = 8;
        cfg.astar_max_expansions = 12000;
        return;
    }

    if (map.find("random") != std::string::npos)
    {
        cfg.profile_name = "random";
        cfg.scheduler_budget_percent = 15;
        cfg.planner_window = 8;
        cfg.commit_horizon = 3;
        cfg.executor_buffer = 3;
        cfg.scheduler_bucket_size = 8;
        cfg.scheduler_candidate_limit = 16;
        cfg.max_guide_updates = 96;
        cfg.max_flow_replans = 0;
        cfg.hot_endpoint_limit = 128;
        cfg.use_repair = true;
        cfg.repair_agent_limit = 6;
        cfg.repair_beam_width = 24;
        cfg.repair_wait_penalty = 2;
        cfg.repair_horizon = 6;
        cfg.astar_max_expansions = 6000;
        return;
    }

    cfg.profile_name = "default";
    cfg.repair_agent_limit = 8;
    cfg.repair_beam_width = 40;
    cfg.repair_wait_penalty = 3;
    cfg.repair_horizon = 6;
    cfg.astar_max_expansions = 12000;
}

} // namespace

std::string compute_map_hash(const SharedEnvironment* env)
{
    std::uint64_t hash = 1469598103934665603ull;
    auto mix = [&hash](std::uint64_t value) {
        hash ^= value;
        hash *= 1099511628211ull;
    };

    mix(static_cast<std::uint64_t>(env->rows));
    mix(static_cast<std::uint64_t>(env->cols));
    for (const int cell : env->map)
    {
        mix(static_cast<std::uint64_t>(cell + 1));
    }

    std::ostringstream out;
    out << std::hex << hash;
    return out.str();
}

void initialize_runtime(SharedEnvironment* env)
{
    if (env == nullptr || g_initialized)
    {
        return;
    }

    RuntimeConfig cfg;
    apply_profile(cfg, env);
    apply_overrides(cfg);
    cfg.profile = env_flag_enabled("LORR_PROFILE");
    cfg.initialized = true;

    g_runtime_config = cfg;
    g_map_hash = compute_map_hash(env);
    g_initialized = true;
}

const RuntimeConfig& get_runtime_config(SharedEnvironment* env)
{
    initialize_runtime(env);
    return g_runtime_config;
}

RuntimeStats& get_runtime_stats(SharedEnvironment* env)
{
    initialize_runtime(env);
    return g_runtime_stats;
}

const std::string& get_map_hash(const SharedEnvironment* env)
{
    return g_map_hash;
}

RuntimeProfile get_runtime_profile(const SharedEnvironment* env)
{
    const RuntimeConfig& cfg = g_runtime_config;
    RuntimeProfile profile;
    profile.enable_guidance = cfg.use_guidance;

    if (cfg.profile_name == "warehouse_large" || cfg.profile_name == "sortation_large" ||
        cfg.profile_name == "warehouse_small" || cfg.profile_name == "paris" ||
        cfg.profile_name == "bos" || cfg.profile_name == "fulfill" || cfg.profile_name == "iron" ||
        cfg.profile_name == "maze" || cfg.profile_name == "orz" || cfg.profile_name == "rand" ||
        cfg.profile_name == "room")
    {
        profile.guidance_weight = 2;
    }
    else if (cfg.profile_name == "game")
    {
        profile.guidance_weight = 3;
    }
    else
    {
        profile.guidance_weight = 1;
    }
    return profile;
}

int get_scheduler_budget_ms(int time_limit, SharedEnvironment* env)
{
    const RuntimeConfig& cfg = get_runtime_config(env);
    const int budget = (time_limit * cfg.scheduler_budget_percent) / 100;
    return std::max(1, budget);
}

bool profiling_enabled(const SharedEnvironment* env)
{
    return env != nullptr && g_initialized && g_runtime_config.profile;
}

} // namespace DefaultPlanner
