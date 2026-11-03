#pragma once

#include "SharedEnv.h"
#include "Tasks.h"

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace SchedulerUtils {

constexpr int INF_COST = 1000000000;
constexpr uint16_t INF16 = 65535;
constexpr int MAX_REPRESENTATIVE_TASKS = 8;
constexpr int MAX_NEARBY_TILES = 48;

enum class MapKind
{
    Generic,
    Maze,
    Room,
    Random,
    Warehouse,
    City,
    Game,
    Iron
};

struct TileInfo
{
    int id = -1;
    int tile_row = 0;
    int tile_col = 0;
    int free_cells = 0;
    int corridor_cells = 0;
    int obstacle_cells = 0;
    int seed_loc = -1;
    double effective_capacity = 1.0;
    std::vector<int> neighbor_tiles;
};

struct SchedulerRuntimeConfig
{
    int candidate_task_limit = 16;
    int candidate_location_limit = 12;
    int exact_refine_top_k = 3;
    int exact_refine_agent_cap = 700;
    int representative_tasks_per_location = 3;

    double task_length_weight = 0.55;
    double next_leg_weight = 0.20;
    double turn_weight = 0.75;
    double pressure_weight = 1.8;
    double same_location_weight = 0.7;
    double corridor_goal_weight = 0.25;
    double corridor_delay_weight = 0.20;
    double task_supply_relief = 0.40;
    double goal_load_scale = 0.70;
    double age_bonus_weight = 0.12;

    double switch_penalty_base = 0.65;
    double switch_penalty_commitment_weight = 0.35;
    double switch_penalty_gap_weight = 0.16;
    double switch_penalty_delay = 0.55;
    double keep_task_bonus = 0.90;
    double same_first_switch_scale = 0.25;
    double same_tile_switch_scale = 0.60;
};

struct TaskPatternInfo
{
    int first_loc = -1;
    int first_tile = -1;
    int first_component = -1;
    int first_corridor_depth = 0;
    int second_loc = -1;
    int second_tile = -1;
    int end_tile = -1;
    int intrinsic_cost = 0;
    int next_leg_cost = 0;
};

struct CandidateTask
{
    int first_loc = -1;
    int goal_tile = -1;
    int approx_to_first = INF_COST;
    int turn_cost = 0;
    int min_intrinsic_cost = 0;
    double lower_bound_cost = 0.0;
};

struct LocationBucket
{
    int first_loc = -1;
    int goal_tile = -1;
    int free_task_count = 0;
    std::vector<int> task_ids;
    std::vector<int> task_costs;

    LocationBucket();
    void add_task(int task_id, int task_cost);
    void finalize();
    int size() const { return static_cast<int>(task_ids.size()); }
};

struct AgentAssignmentState
{
    int agent_id = -1;
    int predicted_loc = -1;
    int predicted_tile = -1;
    int predicted_orientation = 0;
    int actual_loc = -1;
    int actual_tile = -1;
    int actual_orientation = 0;
    int current_component = -1;
    int current_task_id = -1;
    int current_first_loc = -1;
    int current_first_tile = -1;
    int committed_actions = 0;
    int predicted_gap = 0;
    int actual_corridor_depth = 0;
    bool in_delay = false;
    bool has_unopened_task = false;
    bool is_unassigned = true;
};

struct OnlineTaskContext
{
    std::unordered_map<int, LocationBucket> location_buckets;
    std::unordered_map<int, int> active_goal_by_location;
    std::vector<std::vector<int>> tile_locations;
    std::vector<int> tile_agent_count;
    std::vector<int> tile_goal_count;
    std::vector<int> tile_free_task_count;
    std::vector<double> tile_agent_smoothed;
    std::vector<double> tile_goal_smoothed;
    std::vector<double> tile_task_smoothed;
    int num_free_tasks = 0;
    int num_free_agents = 0;
    int unique_first_locations = 0;
    double repeat_ratio = 1.0;
};

struct SchedulerMapAnalysis
{
    int rows = 0;
    int cols = 0;
    int map_cells = 0;
    int free_cells = 0;
    int tile_size = 8;
    int tile_rows = 0;
    int tile_cols = 0;
    bool has_landmarks = false;
    bool is_large_map = false;
    bool has_exact_distances = false;
    double corridor_ratio = 0.0;
    std::string map_name;
    MapKind map_kind = MapKind::Generic;

    std::vector<int> tile_of_loc;
    std::vector<int> component_id;
    std::vector<int> free_index_of_loc;
    std::vector<int> free_locations;
    std::vector<uint8_t> degree;
    std::vector<uint8_t> corridor_depth;
    std::vector<TileInfo> tiles;
    std::vector<std::vector<int>> nearby_tiles;
    std::vector<std::vector<uint16_t>> landmark_distances;
    std::vector<uint16_t> exact_distances;

    void initialize(const SharedEnvironment* env, int tile_size_hint = -1);

    int manhattan(int a, int b) const;
    int approx_distance(int a, int b) const;
    int tile_distance_lb(int tile_a, int tile_b) const;
    int tile_id_from_row_col(int row, int col) const;
    int tile_id_from_loc(int loc) const;
};

int select_tile_size(const SharedEnvironment* env);
void smooth_counts(const SchedulerMapAnalysis& analysis,
                   const std::vector<int>& input,
                   std::vector<double>& output);
int orientation_turns_heuristic(const SharedEnvironment* env,
                                int source,
                                int orientation,
                                int target);
uint64_t hash_task_locations(const std::vector<int>& locations);

} // namespace SchedulerUtils
