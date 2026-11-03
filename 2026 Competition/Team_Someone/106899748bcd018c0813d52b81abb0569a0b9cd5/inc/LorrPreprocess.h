#pragma once

#include "SharedEnv.h"
#include "Tasks.h"
#include "States.h"

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

namespace LORR {

enum class MapKind {
    Generic,
    Maze,
    Room,
    Random,
    City,
    Warehouse,
    Game,
    Iron
};

struct SchedulerStats {
    int candidate_agents = 0;
    int candidate_tasks = 0;
    int generated_edges = 0;
    int assigned_agents = 0;
};

void initialize_preprocessing(SharedEnvironment* env, int time_limit_ms);
bool preprocessing_ready();
MapKind classify_map_kind(const std::string& map_name);
MapKind map_kind();
const char* map_kind_name(MapKind kind);

int map_distance(int source, int target);
int map_component(int location);
int map_region(int location);
int map_degree(int location);
int map_risk(int location);
int map_resource(int location);
int map_resource_size(int resource_id);
int remaining_task_cost(const Task& task);
int score_agent_task(const SharedEnvironment* env, int agent, const Task& task);

/**
 * Preprocessing-backed task assignment. Returns true if it produced a schedule.
 * The function is deterministic, bounded by time_limit_ms, and leaves opened
 * tasks fixed to their current agents as required by the simulator.
 */
bool smart_schedule_plan(int time_limit_ms,
                         std::vector<int>& proposed_schedule,
                         SharedEnvironment* env,
                         SchedulerStats* stats = nullptr);

/**
 * For small exact-distance maps, populate the default planner's lazy heuristic
 * tables for currently active goals. This keeps the protected planner unchanged
 * while moving repeated BFS work into our preprocessing/oracle layer.
 */
void warm_default_planner_heuristics(SharedEnvironment* env, int time_limit_ms);

} // namespace LORR
