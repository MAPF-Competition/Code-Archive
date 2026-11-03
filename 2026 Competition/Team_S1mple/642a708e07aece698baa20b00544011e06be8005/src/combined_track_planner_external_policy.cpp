#include "combined_track_planner_external_policy.hpp"

#include <algorithm>
#include <utility>

#include "combined_track_profile.h"
#include "combined_track_planner_runtime_support.hpp"

namespace CombinedTrackPlanner {

ExternalPlannerPolicy choose_external_planner_policy(
    const SharedEnvironment& env,
    int initial_active_agents)
{
    auto make_policy = [](
                           std::string name,
                           bool enabled,
                           bool commit_facade,
                           int max_horizon,
                           double max_blocked_forward_ratio,
                           double min_actionful_ratio,
                           int min_active_agents) {
        ExternalPlannerPolicy policy;
        policy.name = std::move(name);
        policy.enabled = enabled;
        policy.commit_facade = commit_facade;
        policy.max_horizon = max_horizon;
        policy.max_blocked_forward_ratio = max_blocked_forward_ratio;
        policy.min_actionful_ratio = min_actionful_ratio;
        policy.min_active_agents = min_active_agents;
        return policy;
    };

    auto select_policy_by_name =
        [&](const std::string& name) -> ExternalPlannerPolicy {
        if (name == "warehouse_strict")
            return make_policy("warehouse_strict", false, false, 4, 0.22, 0.34, 24);
        if (name == "city_strict")
            return make_policy("city_strict", false, false, 4, 0.18, 0.34, 24);
        if (name == "open_relaxed")
            return make_policy("open_relaxed", true, true, 6, 0.35, 0.24, 12);
        if (name == "arena_balanced")
            return make_policy("arena_balanced", true, false, 4, 0.18, 0.42, 14);
        if (name == "dense_structured")
            return make_policy("dense_structured", true, false, 4, 0.22, 0.32, 20);
        if (name == "open_balanced")
            return make_policy("open_balanced", true, true, 5, 0.28, 0.22, 8);
        if (name == "sparse_open_balanced")
            return make_policy("sparse_open_balanced", true, true, 5, 0.28, 0.22, 8);
        return make_policy("balanced_default", true, false, 4, 0.24, 0.30, 16);
    };

    ExternalPlannerPolicy policy = select_policy_by_name("balanced_default");
    const std::string map_name = normalize_map_name(env);
    const int map_cells = std::max(1, env.rows * env.cols);
    const double obstacle_ratio = map_obstacle_ratio(env);
    const double active_agent_density =
        static_cast<double>(initial_active_agents) / map_cells;

    const std::string forced_profile = env_override_string("LORR_EXTERNAL_PLANNER_FORCE_PROFILE");
    if (!forced_profile.empty())
        policy = select_policy_by_name(forced_profile);
    else if (CombinedTrackProfile::scene_matches_profile(
                 env,
                 CombinedTrackProfile::SceneProfile::Warehouse))
    {
        policy = select_policy_by_name("warehouse_strict");
    }
    else if (CombinedTrackProfile::scene_matches_city_like_family(env))
    {
        policy = select_policy_by_name("city_strict");
    }
    else if (CombinedTrackProfile::scene_matches_profile(
                 env,
                 CombinedTrackProfile::SceneProfile::Random))
    {
        policy = select_policy_by_name("open_relaxed");
    }
    else if (CombinedTrackProfile::scene_matches_arena_like_family(env))
    {
        policy = select_policy_by_name("arena_balanced");
    }
    else if (obstacle_ratio >= 0.18 || active_agent_density >= 0.10)
    {
        policy = select_policy_by_name("dense_structured");
    }
    else if (is_sparse_open_candidate(
                 map_name, map_cells, initial_active_agents, obstacle_ratio, active_agent_density))
    {
        policy = select_policy_by_name("sparse_open_balanced");
    }
    else if (is_low_risk_open_candidate(
                 map_name, map_cells, initial_active_agents, obstacle_ratio, active_agent_density))
    {
        policy = select_policy_by_name("open_balanced");
    }

    if (!external_planner_enabled(env) &&
        !room_windowed_primary_subset_repair_enabled(env))
    {
        policy.enabled = false;
    }
    if (env_flag_enabled("LORR_EXTERNAL_PLANNER_ALLOW_ARENA_COMMIT", false) &&
        policy.name == "arena_balanced")
    {
        policy.commit_facade = true;
    }
    if (arena_cheap_mode_enabled() && policy.name == "arena_balanced")
    {
        policy.max_horizon = 1;
        policy.max_blocked_forward_ratio = std::min(policy.max_blocked_forward_ratio, 0.08);
        policy.min_actionful_ratio = std::max(policy.min_actionful_ratio, 0.65);
    }

    int int_override = 0;
    double double_override = 0.0;
    if (env_override_int("LORR_EXTERNAL_PLANNER_MAX_HORIZON", int_override))
        policy.max_horizon = std::max(1, int_override);
    if (env_scoped_override_int(env, "EXTERNAL_PLANNER_MAX_HORIZON", int_override))
        policy.max_horizon = std::max(1, int_override);
    if (env_override_double("LORR_EXTERNAL_PLANNER_MAX_BLOCKED_FORWARD_RATIO", double_override))
        policy.max_blocked_forward_ratio = std::max(0.0, double_override);
    if (env_override_double("LORR_EXTERNAL_PLANNER_MIN_ACTIONFUL_RATIO", double_override))
        policy.min_actionful_ratio = std::max(0.0, double_override);
    if (env_override_int("LORR_EXTERNAL_PLANNER_MIN_ACTIVE_AGENTS", int_override))
        policy.min_active_agents = std::max(1, int_override);
    if (env_scoped_override_int(env, "EXTERNAL_PLANNER_MIN_ACTIVE_AGENTS", int_override))
        policy.min_active_agents = std::max(1, int_override);

    return policy;
}

int external_planner_horizon_for_policy(
    const ExternalPlannerPolicy& policy,
    int min_plan_steps)
{
    return std::max(1, std::min(min_plan_steps, policy.max_horizon));
}

bool should_skip_arena_external_facade(
    SharedEnvironment& env,
    const ExternalPlannerPolicy& policy)
{
    if (!arena_episode_cooldown_enabled() || !arena_cheap_mode_enabled() ||
        policy.name != "arena_balanced")
    {
        return false;
    }
    if (arena_external_facade_cooldown_remaining <= 0)
        return false;

    arena_external_facade_cooldown_remaining -= 1;
    return true;
}

void update_arena_external_facade_cooldown(
    SharedEnvironment& env,
    const ExternalPlannerProposal& proposal)
{
    if (!arena_episode_cooldown_enabled() || !arena_cheap_mode_enabled() ||
        proposal.policy_name != "arena_balanced")
    {
        return;
    }
    if (proposal.rejection_reason == "arena_episode_cooldown")
        return;

    arena_external_facade_cooldown_remaining =
        proposal.rejection_reason == "low_actionful_ratio" ? 1 : 0;
}

}  // namespace CombinedTrackPlanner
