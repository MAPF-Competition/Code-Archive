#pragma once

#include <cstdint>
#include <vector>

uint32_t &get_unique_id();

enum class MapType {
    RANDOM,
    GAME,
    CITY,
    ROOM,
    WAREHOUSE,
    SORTATION,

    NONE,
};

MapType &get_map_type();

enum class PlannerType {
    PIBT,      // pibt
    PIBT_TF,   // pibt + trafficflow
    EPIBT,     // epibt
    EPIBT_LNS, // epibt + lns
    PEPIBT_LNS,// parallel epibt + lns
    WPPL,      // windowed parallel pibt + lns
};

PlannerType &get_planner_type();

enum class GraphGuidanceType {
    ENABLE,
    DISABLE
};

GraphGuidanceType &get_graph_guidance_type();

enum class SchedulerType {
    GREEDY,
    HUNGARIAN,
};

SchedulerType &get_scheduler_type();

uint32_t& get_epibt_operation_depth();

uint32_t& get_disable_agents();

std::vector<uint32_t> &get_persistent_blocker_hits();

uint32_t& get_scheduler_lns_solve_time();
