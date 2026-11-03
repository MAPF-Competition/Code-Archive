#include <cassert>
#include <chrono>
#include <cstdlib>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "combined_track_cuda.h"
#include "combined_track_guidance.h"
#include "combined_track_planner.h"

namespace {

class ScopedEnvVar
{
public:
    ScopedEnvVar(const char* key, const char* value) : key_(key)
    {
        const char* old = std::getenv(key_);
        if (old != nullptr)
        {
            had_old_ = true;
            old_value_ = old;
        }

        if (value != nullptr)
            setenv(key_, value, 1);
        else
            unsetenv(key_);
    }

    ~ScopedEnvVar()
    {
        if (had_old_)
            setenv(key_, old_value_.c_str(), 1);
        else
            unsetenv(key_);
    }

private:
    const char* key_;
    bool had_old_ = false;
    std::string old_value_;
};

void configure_success_case(MAPFPlanner& planner)
{
    SharedEnvironment& env = *planner.env;
    env.num_of_agents = 16;
    env.rows = 16;
    env.cols = 8;
    env.map_name = "external_facade_success.map";
    env.map.assign(env.rows * env.cols, 0);
    env.curr_timestep = 0;
    env.min_planner_communication_time = 400;
    env.action_time = 100;
    env.max_counter = 1;
    env.goal_locations.resize(env.num_of_agents);
    env.curr_states.resize(env.num_of_agents);

    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        const int start = agent_id * env.cols;
        const int goal = start + env.cols - 1;
        env.curr_states[agent_id] = State(start, 0, 0);
        env.goal_locations[agent_id].push_back({goal, 0});
    }

    env.plan_start_time = std::chrono::steady_clock::now();
    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackPlanner::initialize(planner, 1000);
    CombinedTrackPlanner::take_external_planner_diagnostics_delta();
}

void configure_fallback_case(MAPFPlanner& planner)
{
    SharedEnvironment& env = *planner.env;
    env.num_of_agents = 16;
    env.rows = 20;
    env.cols = 20;
    env.map_name = "external_facade_fallback.map";
    env.map.assign(env.rows * env.cols, 0);
    env.curr_timestep = 0;
    env.min_planner_communication_time = 400;
    env.action_time = 100;
    env.max_counter = 1;
    env.goal_locations.resize(env.num_of_agents);
    env.curr_states.resize(env.num_of_agents);

    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        env.curr_states[agent_id] = State(agent_id, 0, 0);
        env.goal_locations[agent_id].push_back({env.cols - 1, 0});
    }

    env.plan_start_time = std::chrono::steady_clock::now();
    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackPlanner::initialize(planner, 1000);
    CombinedTrackPlanner::take_external_planner_diagnostics_delta();
}

void configure_strict_local_cluster_case(MAPFPlanner& planner, const std::string& map_name)
{
    SharedEnvironment& env = *planner.env;
    env.num_of_agents = 4;
    env.rows = 4;
    env.cols = 4;
    env.map_name = map_name;
    env.map.assign(env.rows * env.cols, 0);
    env.curr_timestep = 0;
    env.min_planner_communication_time = 100;
    env.action_time = 100;
    env.max_counter = 1;
    env.goal_locations.resize(env.num_of_agents);
    env.curr_states.resize(env.num_of_agents);

    env.curr_states[0] = State(4, 0, 0);
    env.goal_locations[0].push_back({7, 0});

    env.curr_states[1] = State(6, 0, 2);
    env.goal_locations[1].push_back({4, 0});

    env.curr_states[2] = State(1, 0, 1);
    env.goal_locations[2].push_back({13, 0});

    env.curr_states[3] = State(9, 0, 3);
    env.goal_locations[3].push_back({1, 0});

    env.plan_start_time = std::chrono::steady_clock::now();
    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackPlanner::initialize(planner, 1000);
    CombinedTrackPlanner::take_external_planner_diagnostics_delta();
}

void configure_open_balanced_case(MAPFPlanner& planner)
{
    SharedEnvironment& env = *planner.env;
    env.num_of_agents = 12;
    env.rows = 16;
    env.cols = 8;
    env.map_name = "generic_open_balanced.map";
    env.map.assign(env.rows * env.cols, 0);
    env.curr_timestep = 0;
    env.min_planner_communication_time = 400;
    env.action_time = 100;
    env.max_counter = 1;
    env.goal_locations.resize(env.num_of_agents);
    env.curr_states.resize(env.num_of_agents);

    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        const int start = agent_id * env.cols;
        const int goal = start + env.cols - 1;
        env.curr_states[agent_id] = State(start, 0, 0);
        env.goal_locations[agent_id].push_back({goal, 0});
    }

    env.plan_start_time = std::chrono::steady_clock::now();
    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackPlanner::initialize(planner, 1000);
    CombinedTrackPlanner::take_external_planner_diagnostics_delta();
}

void configure_sparse_open_case(MAPFPlanner& planner)
{
    SharedEnvironment& env = *planner.env;
    env.num_of_agents = 6;
    env.rows = 16;
    env.cols = 8;
    env.map_name = "generic_open_sparse_policy.map";
    env.map.assign(env.rows * env.cols, 0);
    env.curr_timestep = 0;
    env.min_planner_communication_time = 400;
    env.action_time = 100;
    env.max_counter = 1;
    env.goal_locations.resize(env.num_of_agents);
    env.curr_states.resize(env.num_of_agents);

    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        const int row = agent_id * 2;
        const int start = row * env.cols;
        const int goal = start + env.cols - 1;
        env.curr_states[agent_id] = State(start, 0, 0);
        env.goal_locations[agent_id].push_back({goal, 0});
    }

    env.plan_start_time = std::chrono::steady_clock::now();
    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackPlanner::initialize(planner, 1000);
    CombinedTrackPlanner::take_external_planner_diagnostics_delta();
}

void configure_dense_shadow_commit_case(MAPFPlanner& planner)
{
    SharedEnvironment& env = *planner.env;
    env.num_of_agents = 16;
    env.rows = 16;
    env.cols = 8;
    env.map_name = "dense_shadow_commit.map";
    env.map.assign(env.rows * env.cols, 0);
    env.curr_timestep = 0;
    env.min_planner_communication_time = 400;
    env.action_time = 100;
    env.max_counter = 1;
    env.goal_locations.resize(env.num_of_agents);
    env.curr_states.resize(env.num_of_agents);

    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        const int start = agent_id * env.cols;
        const int goal = start + env.cols - 1;
        env.curr_states[agent_id] = State(start, 0, 0);
        env.goal_locations[agent_id].push_back({goal, 0});
    }

    env.plan_start_time = std::chrono::steady_clock::now();
    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackPlanner::initialize(planner, 1000);
    CombinedTrackPlanner::take_external_planner_diagnostics_delta();
}

void configure_arena_shadow_case(MAPFPlanner& planner)
{
    SharedEnvironment& env = *planner.env;
    env.num_of_agents = 14;
    env.rows = 8;
    env.cols = 8;
    env.map_name = "external_facade_arena_shadow.map";
    env.map.assign(env.rows * env.cols, 0);
    env.curr_timestep = 0;
    env.min_planner_communication_time = 400;
    env.action_time = 100;
    env.max_counter = 1;
    env.goal_locations.resize(env.num_of_agents);
    env.curr_states.resize(env.num_of_agents);

    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        env.curr_states[agent_id] = State(agent_id, 0, 0);
        env.goal_locations[agent_id].push_back({env.cols - 1, 0});
    }

    env.plan_start_time = std::chrono::steady_clock::now();
    CombinedTrackGuidance::reset_for_testing();
    CombinedTrackPlanner::initialize(planner, 1000);
    CombinedTrackPlanner::take_external_planner_diagnostics_delta();
}

void assert_all_fw(const Plan& plan)
{
    assert(!plan.actions.empty());
    for (const auto& agent_actions : plan.actions)
    {
        assert(agent_actions.size() == 5);
        for (Action action : agent_actions)
            assert(action == Action::FW);
    }
}

int count_non_wait_actions(const Plan& plan)
{
    int count = 0;
    for (const auto& agent_actions : plan.actions)
    {
        for (Action action : agent_actions)
        {
            if (action != Action::W)
                count += 1;
        }
    }
    return count;
}

} // namespace

int main()
{
    if (!CombinedTrackCuda::runtime_available())
    {
        std::cout << "combined_external_planner_facade_test skipped: no CUDA device"
                  << std::endl;
        return 0;
    }

    ScopedEnvVar enable_combined("LORR_COMBINED_PLANNER_ENABLE", "1");
    ScopedEnvVar enable_experimental_profiles(
        "LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST",
        "warehouse");
    ScopedEnvVar enable_external("LORR_EXTERNAL_PLANNER_ENABLE", "1");
    ScopedEnvVar force_diag("LORR_ENTRY_TIMING_STDOUT", "0");
    ScopedEnvVar max_horizon("LORR_EXTERNAL_PLANNER_MAX_HORIZON", "5");
    ScopedEnvVar min_active_agents("LORR_EXTERNAL_PLANNER_MIN_ACTIVE_AGENTS", "16");

    {
        ScopedEnvVar force_profile("LORR_EXTERNAL_PLANNER_FORCE_PROFILE", "open_relaxed");
        MAPFPlanner planner;
        configure_success_case(planner);
        Plan plan;
        planner.env->plan_start_time = std::chrono::steady_clock::now();
        CombinedTrackPlanner::plan(planner, 200, plan);
        const CombinedTrackPlanner::ExternalPlannerDiagnostics diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();

        assert(diagnostics.facade_successes == 1);
        assert(diagnostics.facade_fallbacks == 0);
        assert(diagnostics.last_used_facade == 1);
        assert(diagnostics.last_horizon == 5);
        assert(diagnostics.last_profile == "open_relaxed");
        assert(diagnostics.last_reason == "accepted");
        assert(diagnostics.primary_pipeline_invocations == 1);
        assert(diagnostics.primary_pipeline_base_window_builds == 1);
        assert(diagnostics.primary_pipeline_base_window_build_successes == 1);
        assert(diagnostics.last_primary_pipeline_lane == "base_window_commit");
        assert(diagnostics.active_slots == 16 * 5);
        assert(diagnostics.actionful_slots == 16 * 5);
        assert(diagnostics.requested_forward == 16 * 5);
        assert(diagnostics.accepted_forward == 16 * 5);
        assert(diagnostics.blocked_forward == 0);
        assert_all_fw(plan);
    }

    {
        ScopedEnvVar global_disable("LORR_EXTERNAL_PLANNER_ENABLE", nullptr);
        ScopedEnvVar scoped_enable("LORR_RAND_A_EXTERNAL_PLANNER_ENABLE", "1");
        ScopedEnvVar scoped_horizon(
            "LORR_RAND_A_EXTERNAL_PLANNER_MAX_HORIZON",
            "4");
        ScopedEnvVar scoped_min_active(
            "LORR_RAND_A_EXTERNAL_PLANNER_MIN_ACTIVE_AGENTS",
            "8");
        MAPFPlanner planner;
        configure_success_case(planner);
        planner.env->map_name = "random-example_400.map";
        Plan plan;
        planner.env->plan_start_time = std::chrono::steady_clock::now();
        CombinedTrackPlanner::plan(planner, 200, plan);
        const CombinedTrackPlanner::ExternalPlannerDiagnostics diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();

        assert(diagnostics.facade_successes == 1);
        assert(diagnostics.last_used_facade == 1);
        assert(diagnostics.last_horizon == 4);
        assert(diagnostics.last_profile == "open_relaxed");
        assert_all_fw(plan);
    }

    {
        ScopedEnvVar tuned_min_active_agents("LORR_EXTERNAL_PLANNER_MIN_ACTIVE_AGENTS", "8");
        MAPFPlanner planner;
        configure_open_balanced_case(planner);
        Plan plan;
        planner.env->plan_start_time = std::chrono::steady_clock::now();
        CombinedTrackPlanner::plan(planner, 200, plan);
        const CombinedTrackPlanner::ExternalPlannerDiagnostics diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();

        assert(diagnostics.facade_successes == 1);
        assert(diagnostics.facade_fallbacks == 0);
        assert(diagnostics.last_used_facade == 1);
        assert(diagnostics.last_horizon == 5);
        assert(diagnostics.last_profile == "open_balanced");
        assert(diagnostics.last_reason == "accepted");
        assert_all_fw(plan);
    }

    {
        ScopedEnvVar tuned_min_active_agents("LORR_EXTERNAL_PLANNER_MIN_ACTIVE_AGENTS", "6");
        MAPFPlanner planner;
        configure_sparse_open_case(planner);
        Plan plan;
        planner.env->plan_start_time = std::chrono::steady_clock::now();
        CombinedTrackPlanner::plan(planner, 200, plan);
        const CombinedTrackPlanner::ExternalPlannerDiagnostics diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();

        assert(diagnostics.facade_successes == 1);
        assert(diagnostics.facade_fallbacks == 0);
        assert(diagnostics.last_used_facade == 1);
        assert(diagnostics.last_horizon == 5);
        assert(diagnostics.last_profile == "sparse_open_balanced");
        assert(diagnostics.last_reason == "accepted");
        assert_all_fw(plan);
    }

    {
        ScopedEnvVar enable_dense_shadow_commit(
            "LORR_DENSE_STRUCTURED_SHADOW_COMMIT_ENABLE", "1");
        MAPFPlanner planner;
        configure_dense_shadow_commit_case(planner);
        Plan plan;
        planner.env->plan_start_time = std::chrono::steady_clock::now();
        CombinedTrackPlanner::plan(planner, 200, plan);
        const CombinedTrackPlanner::ExternalPlannerDiagnostics diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();

        assert(diagnostics.facade_successes == 1);
        assert(diagnostics.facade_fallbacks == 0);
        assert(diagnostics.last_used_facade == 1);
        assert(diagnostics.last_horizon == 5);
        assert(diagnostics.last_profile == "dense_structured_shadow_commit");
        assert(diagnostics.last_reason == "accepted");
        assert(diagnostics.primary_pipeline_base_window_builds == 1);
        assert(diagnostics.primary_pipeline_base_window_build_successes == 1);
        assert(diagnostics.last_primary_pipeline_lane == "dense_structured_shadow_commit");
        assert(diagnostics.active_slots == 16 * 5);
        assert(diagnostics.actionful_slots == 16 * 5);
        assert(diagnostics.requested_forward == 16 * 5);
        assert(diagnostics.accepted_forward == 16 * 5);
        assert(diagnostics.blocked_forward == 0);
        assert(plan.actions.size() == 16);
        for (const auto& agent_actions : plan.actions)
        {
            assert(agent_actions.size() == 5);
            for (Action action : agent_actions)
                assert(action == Action::FW);
        }
    }

    {
        ScopedEnvVar force_profile("LORR_EXTERNAL_PLANNER_FORCE_PROFILE", "warehouse_strict");
        MAPFPlanner planner;
        configure_fallback_case(planner);
        Plan plan;
        planner.env->plan_start_time = std::chrono::steady_clock::now();
        CombinedTrackPlanner::plan(planner, 200, plan);
        const CombinedTrackPlanner::ExternalPlannerDiagnostics diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();

        assert(diagnostics.facade_successes == 0);
        assert(diagnostics.facade_fallbacks == 1);
        assert(diagnostics.last_used_facade == 0);
        assert(diagnostics.last_horizon == 5);
        assert(diagnostics.last_profile == "warehouse_strict");
        assert(diagnostics.last_reason == "disabled");
        assert(diagnostics.primary_pipeline_invocations == 1);
        assert(diagnostics.primary_pipeline_base_window_builds == 0);
        assert(diagnostics.last_primary_pipeline_lane == "default_planner_fallback");
        assert(diagnostics.last_strict_short_horizon_gate_checked == 1);
        assert(diagnostics.last_strict_short_horizon_gate_admitted == 0);
        assert(diagnostics.requested_forward == 0);
        assert(diagnostics.blocked_forward == 0);
        assert(plan.actions.size() == 16);
        for (const auto& agent_actions : plan.actions)
            assert(agent_actions.size() == 5);
    }

    {
        ScopedEnvVar force_profile("LORR_EXTERNAL_PLANNER_FORCE_PROFILE", "warehouse_strict");
        MAPFPlanner planner;
        configure_strict_local_cluster_case(planner, "warehouse_strict_cluster.map");
        Plan plan;
        planner.env->plan_start_time = std::chrono::steady_clock::now();
        CombinedTrackPlanner::plan(planner, 200, plan);
        const CombinedTrackPlanner::ExternalPlannerDiagnostics diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();

        assert(diagnostics.facade_successes == 1);
        assert(diagnostics.facade_fallbacks == 0);
        assert(diagnostics.last_used_facade == 1);
        assert(diagnostics.last_horizon == 2);
        assert(diagnostics.last_profile == "warehouse_strict_short_horizon_local_cluster");
        assert(diagnostics.last_reason == "accepted");
        assert(diagnostics.last_primary_pipeline_lane == "local_cluster_terminal");
        assert(diagnostics.last_strict_short_horizon_gate_checked == 1);
        assert(diagnostics.last_strict_short_horizon_gate_admitted == 1);
        assert(diagnostics.last_strict_short_horizon_gate_focus_agents >= 2);
        assert(diagnostics.accepted_forward > 0);
        assert(count_non_wait_actions(plan) > 0);
    }

    {
        ScopedEnvVar force_profile("LORR_EXTERNAL_PLANNER_FORCE_PROFILE", "city_strict");
        MAPFPlanner planner;
        configure_strict_local_cluster_case(planner, "city_strict_cluster.map");
        Plan plan;
        planner.env->plan_start_time = std::chrono::steady_clock::now();
        CombinedTrackPlanner::plan(planner, 200, plan);
        const CombinedTrackPlanner::ExternalPlannerDiagnostics diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();

        assert(diagnostics.facade_successes == 1);
        assert(diagnostics.facade_fallbacks == 0);
        assert(diagnostics.last_used_facade == 1);
        assert(diagnostics.last_horizon == 2);
        assert(diagnostics.last_profile == "city_strict_short_horizon_subset_primary");
        assert(diagnostics.last_reason == "accepted");
        assert(diagnostics.primary_pipeline_base_window_builds == 1);
        assert(diagnostics.primary_pipeline_base_window_build_successes == 1);
        assert(diagnostics.last_primary_pipeline_lane == "city_strict_subset_primary");
        assert(diagnostics.short_horizon_subset_primary_attempts == 1);
        assert(diagnostics.short_horizon_subset_primary_commits == 1);
        assert(diagnostics.last_short_horizon_subset_primary_attempt == 1);
        assert(diagnostics.last_short_horizon_subset_primary_commit == 1);
        assert(diagnostics.last_short_horizon_subset_primary_profile ==
               "city_strict_short_horizon_subset_primary");
        assert(diagnostics.last_short_horizon_subset_primary_subset_size >= 2);
        assert(diagnostics.last_short_horizon_subset_primary_final_accepted_forward >=
               diagnostics.last_short_horizon_subset_primary_base_accepted_forward);
        assert(diagnostics.last_short_horizon_subset_primary_changed_slots > 0);
        assert(diagnostics.last_short_horizon_subset_primary_solved_clusters > 0);
        assert(diagnostics.accepted_forward > 0);
        assert(count_non_wait_actions(plan) > 0);
    }

    {
        ScopedEnvVar force_profile("LORR_EXTERNAL_PLANNER_FORCE_PROFILE", "arena_balanced");
        MAPFPlanner planner;
        configure_arena_shadow_case(planner);
        Plan plan;
        planner.env->plan_start_time = std::chrono::steady_clock::now();
        CombinedTrackPlanner::plan(planner, 200, plan);
        const CombinedTrackPlanner::ExternalPlannerDiagnostics diagnostics =
            CombinedTrackPlanner::take_external_planner_diagnostics_delta();

        assert(diagnostics.facade_successes == 0);
        assert(diagnostics.facade_fallbacks == 1);
        assert(diagnostics.last_used_facade == 0);
        assert(diagnostics.last_profile == "arena_balanced");
        assert(diagnostics.last_reason == "shadow_mode");
        assert(diagnostics.primary_pipeline_base_window_builds == 1);
        assert(diagnostics.last_primary_pipeline_lane == "default_planner_fallback");
        assert(diagnostics.requested_forward > 0);
        assert(diagnostics.accepted_forward > 0);
        assert(plan.actions.size() == 14);
    }

    std::cout << "combined_external_planner_facade_test passed" << std::endl;
    return 0;
}
