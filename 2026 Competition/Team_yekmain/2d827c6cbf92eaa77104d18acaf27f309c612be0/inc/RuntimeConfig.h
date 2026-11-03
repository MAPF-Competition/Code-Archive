#pragma once

#include <cstdint>
#include <string>

struct RuntimeConfig
{
    bool initialized = false;
    std::string profile_name = "default";
    std::string scheduler_policy = "bucket_greedy";
    int scheduler_budget_percent = 20;
    int planner_window = 6;
    int commit_horizon = 3;
    bool use_guidance = true;
    bool use_assets = true;
    int executor_buffer = 3;
    int scheduler_bucket_size = 16;
    int scheduler_candidate_limit = 24;
    int max_guide_updates = 256;
    int max_flow_replans = 0;
    int hot_endpoint_limit = 256;
    bool use_repair = true;
    int repair_agent_limit = 8;
    int repair_beam_width = 48;
    int repair_wait_penalty = 3;
    int repair_horizon = 0;
    int astar_max_expansions = 20000;
    bool astar_allow_partial = true;
    bool profile = false;
};

struct RuntimeStats
{
    int scheduler_calls = 0;
    int planner_calls = 0;
    int executor_ticks = 0;
    int deadlock_episodes = 0;
    int repeated_zero_assignment_episodes = 0;
    int last_assigned_tasks = 0;
    int last_waiting_agents = 0;
    int last_moving_agents = 0;
    int last_scheduler_ms = 0;
    int last_planner_ms = 0;
    std::int64_t total_scheduler_ms = 0;
    std::int64_t total_planner_ms = 0;
    std::int64_t total_wait_commands = 0;
    std::int64_t total_go_commands = 0;
    std::int64_t total_forward_actions = 0;
};
