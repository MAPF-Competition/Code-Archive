#pragma once

#include "SharedEnv.h"
#include <algorithm>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <vector>

namespace SchedulerUtils
{

constexpr int INF_COST = std::numeric_limits<int>::max() / 8;

struct GridInfo
{
    int rows = 0;
    int cols = 0;
    std::vector<int> row_of;
    std::vector<int> col_of;
    std::vector<int> degree;
    std::vector<int> traversable_cells;
    std::vector<std::vector<int>> landmark_distances;
    std::vector<int> junction_distance;
    std::vector<int> local_open_area;
    std::vector<int> special_cell_type; // 0=ordinary, 1=S, 2=E
    bool initialized = false;

    void initialize(const SharedEnvironment* env);

    inline int manhattan(int loc_a, int loc_b) const
    {
        return std::abs(row_of[loc_a] - row_of[loc_b]) + std::abs(col_of[loc_a] - col_of[loc_b]);
    }

    inline int cell_degree(int loc) const
    {
        return degree.empty() ? 0 : degree[loc];
    }

    inline int cell_junction_distance(int loc) const
    {
        return junction_distance.empty() ? 0 : junction_distance[loc];
    }

    inline int cell_open_area(int loc) const
    {
        return local_open_area.empty() ? 0 : local_open_area[loc];
    }

    inline int cell_special_type(int loc) const
    {
        return special_cell_type.empty() ? 0 : special_cell_type[loc];
    }

    int turn_lower_bound(const State& state, int target_loc) const;
    int approx_distance(int loc_a, int loc_b) const;
};

struct TaskDescriptor
{
    int task_id = -1;
    int next_loc = -1;
    int terminal_loc = -1;
    int approx_tail_cost = 0;
    int age_actions = 0;
    int future_source_cost = 0;
    int source_popularity = 0;
    int source_region = -1;
    int terminal_region = -1;
    int source_region_popularity = 0;
    int terminal_region_popularity = 0;
    int source_region_pressure = 0;
    int terminal_region_value = 0;
    int source_special_pressure = 0;
    int terminal_special_value = 0;
    int active_next_load = 0;
    int active_terminal_load = 0;
    int active_next_region_load = 0;
    int active_terminal_region_load = 0;
    int free_source_frequency = 0;
    int free_terminal_frequency = 0;
    int free_source_region_frequency = 0;
    int free_terminal_region_frequency = 0;
    int next_junction_distance = 0;
    int terminal_junction_distance = 0;
    int next_open_area = 0;
    int terminal_open_area = 0;
    int next_special_type = 0;
    int terminal_special_type = 0;
};

struct CandidateEdge
{
    int agent_id = -1;
    int task_index = -1;
    int score = INF_COST;
    int travel_cost = INF_COST;
    int task_id = -1;
    int age_actions = 0;
};

class SpatialTaskIndex
{
public:
    SpatialTaskIndex() = default;

    void build(const GridInfo& grid, int desired_bin_size, const std::vector<TaskDescriptor>& tasks);

    std::vector<int> query_candidate_tasks(int location, int desired_count,
                                           const std::vector<uint8_t>* active = nullptr,
                                           int exclude_task_index = -1) const;

    int nearest_task_distance(int location,
                              const std::vector<TaskDescriptor>& tasks,
                              const std::vector<uint8_t>* active = nullptr,
                              int exclude_task_index = -1) const;

    int bin_size() const { return bin_size_; }

private:
    const GridInfo* grid_ = nullptr;
    int bin_size_ = 4;
    int bin_rows_ = 0;
    int bin_cols_ = 0;
    std::vector<std::vector<int>> bins_;

    int bin_id_from_loc(int location) const;
    int bin_id(int bin_row, int bin_col) const;
    void collect_ring(int origin_bin_row, int origin_bin_col, int ring,
                      std::vector<int>& output,
                      const std::vector<uint8_t>* active,
                      int exclude_task_index) const;
};

struct AssignmentSolution
{
    std::vector<int> column_for_row;
    long long total_cost = 0;
    bool solved = false;
};

AssignmentSolution solve_rectangular_assignment(const std::vector<std::vector<int>>& costs);
int estimate_remaining_tail_cost(const GridInfo& grid, const Task& task);

} // namespace SchedulerUtils
